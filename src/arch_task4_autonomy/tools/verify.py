#!/usr/bin/env python3
"""Checks the whole package; exit code 0 only when everything passes. Run it through ./verify.sh.

  1  colcon build succeeds; in every run only the referee reads the ground truth and the contacts, and
     the autonomy gets a map without rocks and craters
  2  the mission succeeds 3 times in a row per layout with the Mid-360, and once with the VLP-16
  3  each run obeys the rules of the task, judged by scripts/referee_node.py from ground truth
  4  the localisation error stays within 0.20 m and 5 degrees in each run
  5  the mission succeeds with rocks in other places (HOLDOUT_SEED was not run while tuning)
  6  the mission succeeds on hilly ground (WAVES from the lowest to the highest point)
A control run that drives into the rocks must be failed by the referee.

There are no retries: one failed run fails the verification. The runs are spread over three
simulations at a time, which leaves this machine (22 threads) enough room for real time.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from run import PKG, WORKSPACE, run

sys.path[:0] = [os.path.join(PKG, "scripts"), os.path.join(os.path.dirname(PKG), "arch_excavation_arena", "tools")]
import task4_common  # noqa: E402

HOLDOUT_SEED = 2029             # a new one after every change to the autonomy: 2027 and 2028 are used up
HOLDOUT_LAYOUT = "start_raz"        # crosses the OZ twice after the rocks have been seen from one side only
WAVES = 0.12
failures = []


def say(ok, text):
    print("  %s %s" % ("ok  " if ok else "FAIL", text), flush=True)
    if not ok:
        failures.append(text)
    return ok


def sourced(command, **kw):
    return subprocess.run(["bash", "-c", "source '%s/install/setup.bash' && %s" % (WORKSPACE, command)],
                          capture_output=True, text=True, **kw)


def check_build():
    r = subprocess.run(["colcon", "build", "--symlink-install"], cwd=WORKSPACE, capture_output=True, text=True)
    summary = [l for l in r.stdout.splitlines() if l.startswith("Summary")]
    return say(r.returncode == 0, "colcon build --symlink-install: exit %d, %s" % (
        r.returncode, summary[0] if summary else (r.stdout + r.stderr)[-1500:]))


def check_footprint(tmp):
    """The rectangle used by the referee and Nav2 is the one of the rover's collision shapes."""
    from sim import rover_footprint
    urdf = os.path.join(tmp, "rover.urdf")
    sourced("xacro '%s/urdf/rover_autonomy.urdf.xacro' -o '%s'" % (PKG, urdf), check=True)
    out = subprocess.run(["gz", "sdf", "-p", urdf], check=True, capture_output=True, text=True).stdout
    c = rover_footprint(ET.fromstring(out[out.index("<sdf"):]).find("model"))
    own = task4_common.footprint(0, 0, 0)
    off = max(abs(c.min(0) - own.min(0)).max(), abs(c.max(0) - own.max(0)).max())
    say(off < 0.005, "footprint of the collision shapes: %.3f x %.3f m, %.1f mm off the one used" % (
        *np.ptp(c, axis=0), 1000 * off))


def map_seen_by_autonomy(env, out):
    """Reads the map file that the running nodes were given."""
    def probe():
        time.sleep(45)
        for node in ("mission_node", "obstacle_map_node"):
            for _ in range(5):          # finding a node can take the ros2 tool longer than it waits
                r = sourced("ros2 param get --no-daemon --spin-time 3 /%s arena_map" % node, env=env)
                m = re.search(r"(/\S+\.yaml)", r.stdout)
                out[node] = sorted(task4_common.load_map(m.group(1))) if m else "not read: " + r.stdout + r.stderr
                if m:
                    break
    threading.Thread(target=probe, daemon=True).start()


def main():
    began = time.monotonic()
    tmp = tempfile.mkdtemp(prefix="task4_verify_")
    print("[1] build", flush=True)
    if not check_build():
        return 1
    check_footprint(tmp)
    holdout = os.path.join(tmp, "holdout")
    r = subprocess.run([sys.executable, os.path.join(PKG, "tools", "random_rocks.py"), "--seed", str(HOLDOUT_SEED),
                        "--out", holdout], capture_output=True, text=True)
    say(r.returncode == 0, "other rock positions: " + (r.stdout.strip() or r.stderr[-800:]))

    hills = os.path.join(tmp, "hills")
    r = subprocess.run([sys.executable, os.path.join(PKG, "tools", "rough_terrain.py"), "--waves", str(WAVES), "--layout",
                        "start_bcz", "--seed", str(HOLDOUT_SEED), "--out", hills], capture_output=True, text=True)
    say(r.returncode == 0, "hilly ground: " + (r.stdout.strip() or r.stderr[-800:]))

    results, seen_map = {}, {}

    def crash(env):
        with open(os.path.join(tmp, "crash_driver.log"), "w") as log:
            subprocess.Popen(["bash", "-c", "source '%s/install/setup.bash' && exec python3 '%s/tools/crash.py'" % (
                WORKSPACE, PKG)], env=env, stdout=log, stderr=subprocess.STDOUT)

    mid = lambda layout, n: ("%s mid360 #%d" % (layout, n), dict(layout=layout, lidar="mid360"), None)
    vlp = lambda layout: ("%s vlp16" % layout, dict(layout=layout, lidar="vlp16"), None)
    lanes = [
        [mid("start_raz", n) for n in (1, 2, 3)],
        [mid("start_bcz", n) for n in (1, 2, 3)] +
        [("start_bcz mid360, 12 cm hills", dict(layout="start_bcz", lidar="mid360", arena_dir=hills), None)],
        [vlp("start_raz"), vlp("start_bcz"),
         ("%s mid360, other rocks" % HOLDOUT_LAYOUT, dict(layout=HOLDOUT_LAYOUT, lidar="mid360", arena_dir=holdout), None),
         ("control: driven into the rocks", dict(layout="start_bcz", autonomy="false"), crash)],
    ]
    lanes[0][0] = lanes[0][0][:2] + (lambda env: map_seen_by_autonomy(env, seen_map),)

    def drive(index, lane):
        for name, args, during in lane:
            key = re.sub(r"\W+", "_", name)
            results[name] = run(tmp, key, index, during=during, **args)
            r = results[name]
            print("  ... %s: %s" % (name, "no verdict" if r is None else "PASS" if r["passed"] else "FAIL"), flush=True)

    print("running %d simulations, about 8 minutes" % sum(map(len, lanes)), flush=True)
    threads = [threading.Thread(target=drive, args=(i, lane)) for i, lane in enumerate(lanes)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    print("[1] who may see the ground truth", flush=True)
    order = [name for lane in lanes for name, _, _ in lane]
    missions = order[:-1]
    readers = {}
    for name in missions:
        for topic, nodes in ((results[name] or {}).get("numbers", {}).get("readers") or {"?": ["no data"]}).items():
            readers.setdefault(topic, set()).update(nodes)
    say(set(readers) == {"/ground_truth/odom", "/arena/contacts"} and all(v == {"referee"} for v in readers.values()),
        "subscribers in all runs: " + "; ".join("%s: %s" % (t, ", ".join(sorted(v))) for t, v in sorted(readers.items())))
    expected = sorted(task4_common.public_map(dict.fromkeys(("layout", "arena", "start", "zones", "tags"))))
    say(seen_map == dict(mission_node=expected, obstacle_map_node=expected),
        "map given to the autonomy contains only: %s" % seen_map)

    print("[2] [3] [4] [5] [6] missions", flush=True)
    for name in missions:
        r = results[name]
        if not say(bool(r and r["passed"]), name):
            print("       log: %s" % os.path.join(tmp, re.sub(r"\W+", "_", name) + ".log"))
        for ok, text in (r or {}).get("checks", []):
            print("       %s %s" % ("ok  " if ok else "FAIL", text))
        n = (r or {}).get("numbers", {})
        if "crater_entries" in n:
            print("       info wheels into a crater: %d; closest to a rock %.2f m; drove %.1f m; real time factor %.2f" % (
                n["crater_entries"], n["rock_gap"], n["distance"], n["sim_time"] / max(1, n["wall_time"])))

    print("control", flush=True)
    r = results[order[-1]]
    n = (r or {}).get("numbers", {})
    say(bool(r) and not r["passed"] and n.get("contacts", 0) > 0,
        "driven into the rocks: referee counts %s contacts (%s) and fails the run" % (
            n.get("contacts"), ", ".join(n.get("touched", []))))

    write_table(missions, results)
    print("\nDigging and dumping are placeholders (10 s standing still): Activities 3 and 4 are NOT achieved.")
    print("RESULT: %s (%d simulations, %.0f minutes)" % (
        "ALL PASSED" if not failures else "FAILED: %d" % len(failures), len(order), (time.monotonic() - began) / 60))
    if not failures:
        shutil.rmtree(tmp)
    else:
        print("logs: " + tmp)
    return 1 if failures else 0


def write_table(missions, results):
    """Results per run, between the markers in the README."""
    rows = ["| Run | Hasil | Waktu simulasi | Muka ke BCZ | Galat posisi maks. | Galat arah maks. | Sentuhan | "
            "Batu terdekat | Dinding terdekat | Roda masuk kawah |", "|" + "---|" * 10]
    num = lambda v, f: "–" if v is None else (f % v).replace(".", ",")
    for name in missions:
        r = results[name] or dict(passed=False, numbers={})
        n = r["numbers"].get
        rows.append("| %s | %s | %s s | %s m | %s m | %s° | %s | %s m | %s m | %s |" % (
            name.replace("other rocks", "batu lain").replace("12 cm hills", "gelombang 12 cm"), "lolos" if r["passed"] else "**gagal**", num(n("sim_time"), "%.0f"),
            num(n("front_to_bcz"), "%.2f"), num(n("max_error"), "%.3f"), num(n("max_yaw_error"), "%.2f"),
            n("contacts", "–"), num(n("rock_gap"), "%.2f"), num(n("wall_gap"), "%.2f"), n("crater_entries", "–")))
    path, begin, end = os.path.join(PKG, "README.md"), "<!-- results:begin -->", "<!-- results:end -->"
    text = open(path).read() if os.path.exists(path) else ""
    if begin in text:
        head, rest = text.split(begin)
        open(path, "w").write(head + begin + "\n" + "\n".join(rows) + "\n" + end + rest.split(end)[1])


if __name__ == "__main__":
    sys.exit(main())
