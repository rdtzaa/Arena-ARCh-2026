#!/usr/bin/env python3
"""Generate, build and check the arena; exit code 0 only when every check passes.

Run it through ./verify.sh, which sets up ROS first. The checks:
  1  colcon build succeeds, `gz sdf -k` accepts every world
  2  sizes measured from the world and meshes agree with the rules
  3  a free corridor of at least 1.4 m leads from the start zone to the RAZ and to the BCZ
  4  in simulation the rover spawns stably, leaves the start zone and crosses the OZ untouched
  5  every AprilTag is read from simulated camera images; one is readable from the start pose
  6  checks 2 and 3 also hold for config/test_5x12.yaml
Limits that come from the rules are constants here, not values read from the config.
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

import generate_arena
from measure_arena import Arena, polygon_gap, rect_polygon

PKG = generate_arena.PKG
WORKSPACE = os.path.dirname(os.path.dirname(PKG))

ARENA_MIN = (10.0, 4.0)         # rule 8.4.1, 12.4.1
BCZ_SIZE = (2.0, 0.7)           # rule 12.10.2
ROCK_MAX = 0.40                 # rule 8.4.3.1
CRATER_MAX = 0.40               # rule 8.4.3.2, width and depth
CORRIDOR_MIN = 1.40             # required free width; the rover is 1.01 m wide
CAMERA_HEIGHTS = (0.5, 0.6)     # check 5
TOLERANCE = 0.02                # m, for sizes that must match
SURVEY_DISTANCE = 2.0           # m between a tag and the camera that has to read it


class Report:
    def __init__(self):
        self.lines = []

    def add(self, check, ok, text):
        self.lines.append((check, bool(ok), text))

    def show(self, check, title):
        print("\n[%d] %s" % (check, title))
        for c, ok, text in self.lines:
            if c == check:
                print("  %s  %s" % ("ok  " if ok else "GAGAL", text))
        sys.stdout.flush()


# ---------------------------------------------------------------- checks 1, 2, 3, 6
def check_build(report):
    r = subprocess.run(["colcon", "build", "--symlink-install"], cwd=WORKSPACE, capture_output=True, text=True)
    summary = [l for l in r.stdout.splitlines() if l.startswith("Summary")]
    report.add(1, r.returncode == 0, "colcon build --symlink-install: exit %d, %s" % (
        r.returncode, summary[0] if summary else (r.stdout + r.stderr)[-1500:]))
    return r.returncode == 0


def check_sdf(report, base, label):
    for name in sorted(os.listdir(os.path.join(base, "worlds"))):
        if name.endswith(".world"):
            r = subprocess.run(["gz", "sdf", "-k", os.path.join(base, "worlds", name)], capture_output=True, text=True,
                               env=dict(os.environ, SDF_PATH=os.path.join(base, "models")))
            text = (r.stdout + r.stderr).strip()
            report.add(1, r.returncode == 0 and text == "Valid.", "gz sdf -k %s%s: %s" % (label, name, text[:500]))


def check_geometry(report, check, arena, label, expected):
    """Check 2: everything is measured from the world, model.sdf and the meshes."""
    add = lambda ok, text: report.add(check, ok, "%s: %s" % (label, text))
    boxes, mesh = arena.inner_size()
    add(all(abs(a - e) <= TOLERANCE and abs(m - e) <= TOLERANCE and a >= r - 1e-6
            for a, m, e, r in zip(boxes, mesh, expected, ARENA_MIN)),
        "arena %.3f x %.3f m antar dinding collision, %.3f x %.3f m antar dinding visual (harus %g x %g; rule 8.4.1: minimal 10 x 4)" % (
            *boxes, *mesh, *expected))
    covered = arena.xs[0] <= arena.x0 and arena.xs[-1] >= arena.x1 and arena.ys[0] <= arena.y0 and arena.ys[-1] >= arena.y1
    flat = arena.z[arena.outside_craters]
    add(covered and 0.001 <= flat.std() <= 0.010,
        "terrain menutup seluruh lantai, kekasaran RMS %.1f mm (di luar kawah), selisih tertinggi-terendah %.0f mm" % (
            flat.std() * 1000, np.ptp(flat) * 1000))

    b = arena.bcz_rect()
    size = sorted((b[2] - b[0], b[3] - b[1]), reverse=True)
    add(all(abs(s - e) <= TOLERANCE for s, e in zip(size, BCZ_SIZE)),
        "BCZ %.3f x %.3f m antar tongkat (harus 2 x 0,7, rule 12.10.2)" % tuple(size))
    corners = sum(any(math.hypot(s["x"] - x, s["y"] - y) < 0.01 for s in arena.sticks)
                  for x, y in rect_polygon(b))
    striped = all("?" not in s["stripes"] and all(p != q for p, q in zip(s["stripes"], s["stripes"][1:])) and
                  len(s["stripes"]) >= 4 for s in arena.sticks)
    add(corners == 4 and striped and all(s["bottom"] < -0.05 and s["top"] > 0.1 and s["tilt"] < 1 for s in arena.sticks),
        "%d tongkat belang merah-putih, %d di sudut BCZ, tegak, %.2f m di atas dan %.2f m di dalam regolith" % (
            len(arena.sticks), corners, arena.sticks[0]["top"], -arena.sticks[0]["bottom"]))

    sizes, tops = [r["size"] for r in arena.rocks] or [0], [r["top"] for r in arena.rocks] or [0]
    floating = [r["name"] for r in arena.rocks if not r["bottom"] < 0 < r["top"]]
    add(max(sizes) <= ROCK_MAX + 1e-3 and not floating and len(arena.rocks) == len(arena.info["rocks"]),
        "%d batu, diameter %.3f-%.3f m (maks 0,40, rule 8.4.3.1), menonjol %.2f-%.2f m, melayang atau terkubur: %s" % (
            len(arena.rocks), min(sizes), max(sizes), min(tops), max(tops), ", ".join(floating) or "tidak ada"))
    w, d = (max([c[k] for c in arena.craters] or [0]) for k in ("width", "depth"))
    add(w <= CRATER_MAX and d <= CRATER_MAX and len(arena.craters) == len(arena.info["craters"]),
        "%d kawah ditemukan di mesh, lebar sampai %.3f m, dalam sampai %.3f m (maks 0,40, rule 8.4.3.2)" % (
            len(arena.craters), w, d))

    z = arena.zones
    home = {"start_raz": "raz", "start_bcz": "bcz_side"}.get(
        arena.info["layout"], "raz" if arena.spawn["x"] < z["oz"][0] else "bcz_side")
    inside = lambda a, q: q[0] <= a[0] and q[1] <= a[1] and a[2] <= q[2] and a[3] <= q[3]
    add(0 < z["raz"][2] == z["oz"][0] < z["oz"][2] == z["bcz_side"][0] and inside(b, z["bcz_side"]) and
        inside(arena.start_zone, z[home]),
        "RAZ x 0-%.2f, OZ %.2f-%.2f, sisi BCZ %.2f-%.2f; start zone di dalam %s, BCZ di sisi BCZ" % (
            z["raz"][2], *z["oz"][::2], *z["bcz_side"][::2], "RAZ" if home == "raz" else "sisi BCZ"))
    for what, rect, things in (("start zone", arena.start_zone, arena.obstacles()),
                               ("BCZ", b, arena.rocks + arena.craters)):
        gap, name = min([(polygon_gap(rect_polygon(rect), o["polygon"]), o["name"]) for o in things] or [(math.inf, "-")])
        add(gap > 0, "rintangan terdekat ke %s: %s, %.2f m" % (what, name, gap))


def check_corridor(report, check, arena, label):
    for target in ("raz", "bcz"):
        w = arena.corridor(target)
        report.add(check, w >= CORRIDOR_MIN, "%s: jalur bebas start zone -> %s selebar %.2f m (min 1,40)" % (
            label, target.upper(), w))


# ---------------------------------------------------------------- checks 4 and 5, one process per simulation
def footprints(track, footprint):
    c, s = np.cos(track[:, 6]), np.sin(track[:, 6])
    R = np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)
    return np.einsum("nij,kj->nki", R, footprint) + track[:, None, 1:3]


def wall_gap(arena, polygons):
    x, y = polygons[..., 0], polygons[..., 1]
    return np.minimum.reduce([x - arena.x0, arena.x1 - x, y - arena.y0, arena.y1 - y]).min(1)


def drive(report, sim, arena, footprint):
    """Check 4."""
    add = lambda ok, text: report.add(4, ok, "%s: %s" % (sim.layout, text))
    sim.run(2.0)                                    # let it drop and settle
    t0 = sim.track[-1][0]
    sim.run(3.0)
    rest = sim.array(t0)
    feet = footprints(rest[-1:], footprint)[0]
    zone, oz = arena.start_zone, arena.zones["oz"]
    drift = np.linalg.norm(rest[:, 1:3] - rest[0, 1:3], axis=1).max()
    tilt = math.degrees(np.abs(rest[:, 4:6]).max())
    inside = zone[0] <= feet[:, 0].min() and feet[:, 0].max() <= zone[2] and zone[1] <= feet[:, 1].min() and feet[:, 1].max() <= zone[3]
    add(inside and drift < 0.005 and tilt < 2 and abs(rest[-1, 3]) < 0.03,
        "spawn di (%.2f, %.2f), seluruh tapak di dalam start zone; dalam 3 s bergeser %.1f mm, miring %.2f derajat, z %.3f m" % (
            rest[-1, 1], rest[-1, 2], drift * 1000, tilt, rest[-1, 3]))

    waypoints = arena.route()
    if waypoints is None:
        return add(False, "tidak ada rute melintasi OZ")
    t0, before = sim.track[-1][0], len(sim.contacts)
    sim.node.follow(waypoints[1:])
    arrived = sim.wait(lambda: sim.node.done, 120)
    sim.run(1.0)
    run = sim.array(t0)
    poly = footprints(run, footprint)
    out = (poly[..., 0].min(1) > zone[2]) | (poly[..., 0].max(1) < zone[0]) | (poly[..., 1].min(1) > zone[3]) | (poly[..., 1].max(1) < zone[1])
    if arena.spawn["x"] > oz[2]:
        before_oz, after_oz = poly[0, :, 0].min() > oz[2], poly[..., 0].max(1) < oz[0]
    else:
        before_oz, after_oz = poly[0, :, 0].max() < oz[0], poly[..., 0].min(1) > oz[2]
    add(out.any(), "seluruh rover keluar dari start zone %s" % (
        "setelah %.1f s" % (run[out.argmax(), 0] - t0) if out.any() else "TIDAK terjadi"))
    add(arrived and before_oz and after_oz[-1],
        "melintasi OZ lewat %d waypoint %s; berhenti di (%.2f, %.2f) setelah %.1f s, seluruh rover %s OZ" % (
            len(waypoints) - 1, " ".join("(%.2f, %.2f)" % tuple(p) for p in waypoints[1:]), run[-1, 1], run[-1, 2],
            run[-1, 0] - t0, "sudah melewati" if after_oz[-1] else "BELUM melewati"))
    gaps = {kind: min([(polygon_gap(p, o["polygon"]), o["name"]) for p in poly[::4] for o in things] or [(math.inf, "-")])
            for kind, things in (("batu", arena.rocks), ("kawah", arena.craters), ("tongkat", arena.sticks))}
    walls = wall_gap(arena, poly).min()
    add(gaps["batu"][0] > 0 and walls > 0 and gaps["tongkat"][0] > 0,
        "jarak terkecil dari pose ground truth (%d pose): dinding %.2f m, %s" % (
            len(run), walls, ", ".join("%s %.2f m (%s)" % (k, *v) for k, v in gaps.items())))
    touched = sorted({n for c in sim.contacts[before:] for n in c[1]})
    add(not touched and sim.node.count_publishers("/arena/contacts") == 1,
        "data contact selama perjalanan: %d pesan%s" % (len(sim.contacts) - before, " " + ", ".join(touched) if touched else ""))

    # positive control: the contact topic must report the wall when the rover does drive into it
    n = len(sim.contacts)
    for _ in range(100):
        sim.node.send(0.3, 0.0)
        if not sim.run(0.2) or len(sim.contacts) > n:
            break
    sim.node.send()
    hit = sim.contacts[n] if len(sim.contacts) > n else None
    gap = wall_gap(arena, footprints(sim.array()[-1:], footprint))[0]
    add(hit and any(w.startswith("wall_") for w in hit[1]) and abs(gap) < 0.05,
        "kontrol positif, rover sengaja ditabrakkan ke dinding: contact %s, jarak dari pose %.3f m" % (
            "%s dengan %s" % ("+".join(sorted(hit[1])), "+".join(sorted(hit[2]))) if hit else "TIDAK terbaca", gap))


def describe(found):
    return ", ".join("ID %d (%.1f m, %.0f px)" % (i, d["distance"], d["side"]) if d["known"] else "ID %d SALAH" % i
                     for i, d in sorted(found.items()))


def correct(found):
    """Every detection is a tag of the table, upright, where the table says it is."""
    return all(d["known"] and d["upright"] and d["pixel_error"] < 6 for d in found.values())


def tags_from_start(report, sim, arena, tags, size):
    """Check 5, the camera on the rover at its start pose."""
    image, camera = sim.camera_image()
    if image is None:
        return report.add(5, False, "%s, kamera %.1f m: tidak ada gambar" % (sim.layout, sim.camera_height))
    found = detect(image, camera, tags, size)
    report.add(5, found and correct(found), "%s, kamera rover %.1f m di pose start: terbaca %s" % (
        sim.layout, sim.camera_height, describe(found) or "TIDAK ADA"))


def tag_survey(report, sim, arena, tags, size):
    """Check 5, every tag seen from the front by a camera with the settings of the rover's.

    The rover is taken out first: in its start pose it stands between the camera and a tag.
    """
    sim.remove_rover()
    hfov, width, height = sim.intrinsics
    cameras = {}
    for i, t in tags.items():
        for h in CAMERA_HEIGHTS:
            cameras["tag%d_%d" % (i, round(h * 100))] = Camera.at(
                t["x"] + SURVEY_DISTANCE * math.cos(t["yaw"]), t["y"] + SURVEY_DISTANCE * math.sin(t["yaw"]), h,
                0, 0, t["yaw"] + math.pi, hfov, width, height)
    images = sim.survey(cameras, sim.camera_xml)
    for h in CAMERA_HEIGHTS:
        good, pixel, position, wrong = [], [], [], []
        for i in tags:
            name = "tag%d_%d" % (i, round(h * 100))
            found = detect(images[name], cameras[name], tags, size) if name in images else {}
            if i in found and correct(found):
                good.append(i)
                pixel.append(found[i]["pixel_error"])
                position.append(found[i]["position_error"])
            else:
                wrong.append("%d (%s)" % (i, describe(found) or "tidak ada"))
        report.add(5, len(good) == len(tags) and max(position) < 0.05,
                   "%s, kamera sama di %.1f m, 2 m di depan tiap tag: %d/%d ID benar (%s)%s" % (
                       sim.layout, h, len(good), len(tags), " ".join(map(str, good)),
                       "; GAGAL: " + "; ".join(wrong) if wrong else
                       ", galat posisi maks %.1f px di gambar, %.0f mm dari solvePnP" % (max(pixel), max(position) * 1000)))


def simulate(layout, camera_height, result, log):
    report = Report()
    arena = Arena(os.path.join(PKG, "worlds", layout + ".world"), os.path.join(PKG, "models"))
    model = rover_sdf(camera_height)
    tags = {t["id"]: t for t in arena.info["tags"]["items"]}
    size = arena.info["tags"]["size"]
    with Session(layout, camera_height, log) as sim:
        sim.use_rover_model(model)
        if not sim.wait(lambda: sim.track, 60):
            report.add(4, False, "%s: rover tidak muncul, lihat %s" % (layout, log))
        else:
            sim.run(1.0)
            tags_from_start(report, sim, arena, tags, size)
            if camera_height == CAMERA_HEIGHTS[0]:
                drive(report, sim, arena, rover_footprint(model))
            else:
                tag_survey(report, sim, arena, tags, size)
    json.dump(report.lines, open(result, "w"))


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arena-size", default="10x4", metavar="LxW",
                    help="size that config/arena.yaml must produce (m); change it together with the config")
    ap.add_argument("--no-sim", action="store_true", help="only checks 1, 2, 3 and 6; the result then counts as failed")
    args = ap.parse_args()
    expected = tuple(float(v) for v in args.arena_size.lower().split("x"))
    report, tmp = Report(), tempfile.mkdtemp(prefix="arch_excavation_arena_")

    geo = generate_arena.generate(os.path.join(PKG, "config", "arena.yaml"), PKG)
    layouts = list(geo["starts"])
    test = os.path.join(tmp, "test_5x12")
    generate_arena.generate(os.path.join(PKG, "config", "test_5x12.yaml"), test)
    built = check_build(report)
    check_sdf(report, PKG, "")
    check_sdf(report, test, "5x12/")
    report.show(1, "colcon build dan gz sdf -k")

    # the simulations run at the same time, each in its own ROS domain and Gazebo partition
    jobs = []
    if built and not args.no_sim:
        for i, (layout, h) in enumerate((l, h) for l in layouts for h in CAMERA_HEIGHTS):
            name = os.path.join(tmp, "%s_%d" % (layout, round(h * 100)))
            jobs.append((layout, h, name, subprocess.Popen(
                [sys.executable, os.path.abspath(__file__), "--simulate", layout, str(h), name + ".json", name + ".log"],
                env=isolated_env(i), stdout=open(name + ".out", "w"), stderr=subprocess.STDOUT)))

    for layout in layouts:
        arena = Arena(os.path.join(PKG, "worlds", layout + ".world"), os.path.join(PKG, "models"))
        check_geometry(report, 2, arena, layout, expected)
        check_corridor(report, 3, arena, layout)
    report.show(2, "Ukuran, diukur dari world dan mesh")
    report.show(3, "Jalur bebas rintangan")
    for layout in layouts:
        arena = Arena(os.path.join(test, "worlds", layout + ".world"), os.path.join(test, "models"))
        check_geometry(report, 6, arena, "5x12 " + layout, (12.0, 5.0))
        check_corridor(report, 6, arena, "5x12 " + layout)

    for layout, h, name, process in jobs:
        try:
            process.wait(300)
        except subprocess.TimeoutExpired:
            process.terminate()
        if os.path.exists(name + ".json"):
            for line in json.load(open(name + ".json")):
                report.add(*line)
        else:
            report.add(4 if h == CAMERA_HEIGHTS[0] else 5, False, "%s, kamera %.1f m: simulasi berhenti: %s" % (
                layout, h, open(name + ".out").read()[-1500:]))
    if not jobs:
        report.add(4, False, "tidak dijalankan")
        report.add(5, False, "tidak dijalankan")
    report.show(4, "Rover di simulasi")
    report.show(5, "AprilTag dari gambar kamera simulasi")
    report.show(6, "Cek 2 dan 3 untuk config uji 5 x 12 m")

    failed = sorted({c for c, ok, _ in report.lines if not ok})
    print("\nHASIL: %s (%d dari %d butir terpenuhi)%s" % (
        "GAGAL di cek " + ", ".join(map(str, failed)) if failed else "LOLOS SEMUA",
        sum(ok for _, ok, _ in report.lines), len(report.lines), ". Log simulasi: " + tmp if failed else ""))
    if not failed:
        shutil.rmtree(tmp)
    return 1 if failed else 0


if __name__ == "__main__":
    from sim import Camera, Session, detect, isolated_env, rover_footprint, rover_sdf
    if len(sys.argv) == 6 and sys.argv[1] == "--simulate":
        simulate(sys.argv[2], float(sys.argv[3]), sys.argv[4], sys.argv[5])
    else:
        sys.exit(main())
