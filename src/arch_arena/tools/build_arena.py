#!/usr/bin/env python3
"""Build a Gazebo Harmonic (gz-sim 8) arena from the ARCh 2025 LiDAR point cloud + prop STLs.

Usage:
    python3 -I build_arena.py <cloud.ply> <props_dir> <out_dir>

Pipeline
  1. Load the binary PLY point cloud (x, y, z, intensity).
  2. Load the prop STLs (millimetres, arbitrary origins) -> metres, recentred so the
     model origin is at the bottom-centre of its bounding box.
  3. Find each prop in the scan (known approximate centre) and estimate its yaw by
     matching the top-down footprint of the STL against the scan.
  4. Rasterise the cropped field to a 2.5D height grid (10 cm), with the scanned props
     removed (they are replaced by the full STL models), holes filled, floor smoothed.
  5. Write: textured OBJ (visual), binary STL at 20 cm (collision), model.sdf/config
     for the arena and each prop, and a .world that places everything.

Coordinates are kept identical to the scan (metres, z up), so a point in the PLY and
the same point in Gazebo have the same x, y, z.
"""
import os
import sys

import cv2
import numpy as np
from scipy import ndimage

# ---------------------------------------------------------------- configuration
RES = 0.10                      # visual grid resolution (m)
COLL_FACTOR = 2                 # collision grid = RES * COLL_FACTOR
TEX_RES = 0.05                  # texture resolution (m / px)
# Crop of the competition field incl. its boundary walls (scan coordinates, metres).
# Left wall x=-34.2, right wall x=33.9, bottom wall y=-15.2, top side open (y~13).
CROP = dict(x0=-34.8, x1=34.4, y0=-15.6, y1=14.0)
SCAN_CLIP_Z = 2.9               # scan was clipped at ~3 m; ignore above when matching

# Straight boundary walls, replaced by clean boxes: (name, axis of the line, nominal
# position across, range along). axis "x" = wall runs along y at x = nominal.
# outside = sign of the side that is outside the field (flattened to ground).
WALLS = [
    ("left",   "x", -34.2, (-15.6, 14.0), -1),
    ("right",  "x",  33.9, (-15.6, 14.0), +1),
    ("bottom", "y", -15.2, (-34.3, 34.0), -1),
]
WALL_THICKNESS = 0.10
# People standing at the field edge during the scan show up as 1.3-1.8 m tall, thin
# blobs. Remove blobs taller than PERSON_MIN_H with a footprint <= PERSON_MAX_CELLS.
REMOVE_PEOPLE = True
PERSON_MIN_H = 1.0
PERSON_MAX_CELLS = 60            # 10 cm cells, i.e. <= 0.6 m^2

# prop name -> (STL file, approximate centre in the scan found by objects.py)
PROPS = {
    "lander":           ("LANDER.stl",           (-6.4, -3.2)),
    "solar_array":      ("SOLAR ARRAY.stl",      (20.1, -3.7)),
    "processing_plant": ("PROCESSING PLANT.stl", (-22.6, 4.6)),
    "comms_tower":      ("COMMS TOWER.stl",      (-9.5, 5.2)),
}


# ---------------------------------------------------------------- io helpers
def load_ply(path):
    data = open(path, "rb").read()
    header_end = data.index(b"end_header\n") + len(b"end_header\n")
    header = data[:header_end].decode("ascii", "replace")
    assert "binary_little_endian" in header and "property float intensity" in header, header
    return np.frombuffer(data[header_end:], dtype="<f4").reshape(-1, 4).astype(np.float64)


STL_DTYPE = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])


def load_stl(path):
    data = open(path, "rb").read()
    n = int(np.frombuffer(data[80:84], "<u4")[0])
    assert len(data) == 84 + 50 * n, "only binary STL supported: " + path
    return np.frombuffer(data[84:84 + 50 * n], dtype=STL_DTYPE)["v"].astype(np.float64)


def write_stl(path, tris):
    tris = np.asarray(tris, np.float64)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    out = np.zeros(len(tris), STL_DTYPE)
    out["n"], out["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"ARCh arena".ljust(80, b" "))
        f.write(np.uint32(len(tris)).tobytes())
        f.write(out.tobytes())


def sample_surface(tris, per_tri=6, seed=0):
    rng = np.random.default_rng(seed)
    pts = []
    for _ in range(per_tri):
        w = rng.random((len(tris), 2))
        flip = w.sum(1) > 1
        w[flip] = 1 - w[flip]
        pts.append(tris[:, 0] + w[:, :1] * (tris[:, 1] - tris[:, 0]) + w[:, 1:] * (tris[:, 2] - tris[:, 0]))
    return np.vstack(pts)


# ---------------------------------------------------------------- grid helpers
class Grid:
    def __init__(self, x0, x1, y0, y1, res):
        self.x0, self.y0, self.res = x0, y0, res
        self.W = int(round((x1 - x0) / res)) + 1
        self.H = int(round((y1 - y0) / res)) + 1

    def index(self, x, y):
        c = np.round((x - self.x0) / self.res).astype(int)
        r = np.round((y - self.y0) / self.res).astype(int)
        ok = (c >= 0) & (c < self.W) & (r >= 0) & (r < self.H)
        return r, c, ok

    def xs(self):
        return self.x0 + np.arange(self.W) * self.res

    def ys(self):
        return self.y0 + np.arange(self.H) * self.res


def nan_fill_nearest(a):
    bad = np.isnan(a)
    if not bad.any():
        return a
    idx = ndimage.distance_transform_edt(bad, return_distances=False, return_indices=True)
    return a[tuple(idx)]


def masked_gaussian(a, mask, sigma):
    w = ndimage.gaussian_filter(mask.astype(np.float64), sigma)
    v = ndimage.gaussian_filter(np.where(mask, a, 0.0), sigma)
    return np.where(w > 1e-6, v / np.maximum(w, 1e-6), np.nan)


# ---------------------------------------------------------------- step 2: props
def load_props(props_dir):
    props = {}
    for name, (fname, centre) in PROPS.items():
        tris = load_stl(os.path.join(props_dir, fname)) * 0.001            # mm -> m
        v = tris.reshape(-1, 3)
        mn, mx = v.min(0), v.max(0)
        offset = np.array([(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, mn[2]])
        tris = tris - offset                                                # bottom-centre origin
        props[name] = dict(tris=tris, approx=centre, size=mx - mn,
                           pts=sample_surface(tris))
    return props


def raster(xy, res, half, blur=True):
    n = int(round(2 * half / res))
    img = np.zeros((n, n), np.float32)
    c = ((xy[:, 0] + half) / res).astype(int)
    r = ((half - xy[:, 1]) / res).astype(int)              # row 0 = +y
    ok = (c >= 0) & (c < n) & (r >= 0) & (r < n)
    img[r[ok], c[ok]] = 1.0
    if blur:
        img = cv2.GaussianBlur(cv2.dilate(img, np.ones((3, 3), np.uint8)), (0, 0), 1.5)
    return img


def rot(xy, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return xy @ np.array([[c, s], [-s, c]])


def match_prop(cloud, ground_at, prop, res=0.05):
    """Return (x, y, yaw, score) of the prop in scan coordinates."""
    cx, cy = prop["approx"]
    win_half, tpl_half = 4.5, 2.75
    m = (np.abs(cloud[:, 0] - cx) < win_half) & (np.abs(cloud[:, 1] - cy) < win_half)
    p = cloud[m]
    hag = p[:, 2] - ground_at(p[:, 0], p[:, 1])
    p = p[(hag > 0.15) & (hag < SCAN_CLIP_Z)]
    scene = raster(p[:, :2] - [cx, cy], res, win_half)

    sp = prop["pts"]
    sp = sp[(sp[:, 2] > 0.15) & (sp[:, 2] < SCAN_CLIP_Z)][:, :2]

    def score(yaw):
        tpl = raster(rot(sp, yaw), res, tpl_half)
        r = cv2.matchTemplate(scene, tpl, cv2.TM_CCORR_NORMED)
        _, best, _, loc = cv2.minMaxLoc(r)
        return best, loc

    coarse = [(score(np.radians(d))[0], d) for d in range(0, 360, 2)]
    best_deg = max(coarse)[1]
    fine = [(score(np.radians(d))[0], d) for d in np.arange(best_deg - 2, best_deg + 2.01, 0.25)]
    sc, deg = max(fine)
    _, (lc, lr) = score(np.radians(deg))
    n_tpl = int(round(2 * tpl_half / res))
    # template centre in scene pixels -> metres
    px = lc + n_tpl / 2
    py = lr + n_tpl / 2
    x = cx - win_half + px * res
    y = cy + win_half - py * res
    return x, y, np.radians(deg) % (2 * np.pi), sc


# ---------------------------------------------------------------- main
def main(ply_path, props_dir, out_dir):
    cloud = load_ply(ply_path)
    print("points:", len(cloud))
    props = load_props(props_dir)

    # Working grid (slightly larger than the crop so filters behave at the edges)
    g = Grid(CROP["x0"], CROP["x1"], CROP["y0"], CROP["y1"], RES)
    inside = ((cloud[:, 0] > g.x0 - 1) & (cloud[:, 0] < CROP["x1"] + 1) &
              (cloud[:, 1] > g.y0 - 1) & (cloud[:, 1] < CROP["y1"] + 1))
    pts = cloud[inside]

    # ---- ground estimate (used for prop matching and hole filling)
    r, c, ok = g.index(pts[:, 0], pts[:, 1])
    zmin = np.full((g.H, g.W), np.inf)
    np.minimum.at(zmin, (r[ok], c[ok]), pts[ok, 2])
    zmin[np.isinf(zmin)] = np.nan
    ground = ndimage.median_filter(nan_fill_nearest(zmin), size=21)       # ~2 m window
    ground_interp = lambda x, y: ndimage.map_coordinates(
        ground, [(y - g.y0) / RES, (x - g.x0) / RES], order=1, mode="nearest")

    # ---- step 3: prop poses
    poses = {}
    prop_mask = np.zeros((g.H, g.W), bool)
    for name, prop in props.items():
        x, y, yaw, sc = match_prop(pts, ground_interp, prop)
        # ground height under the footprint (median), so legs sit on the terrain
        fp = rot(prop["pts"][:, :2], yaw) + [x, y]
        z = float(np.median(ground_interp(fp[:, 0], fp[:, 1])))
        poses[name] = (x, y, z, yaw)
        print("prop %-17s x=%7.2f y=%7.2f z=%6.2f yaw=%6.1f deg  match=%.2f"
              % (name, x, y, z, np.degrees(yaw), sc))
        rr, cc, ok2 = g.index(fp[:, 0], fp[:, 1])
        prop_mask[rr[ok2], cc[ok2]] = True
    prop_mask = ndimage.binary_dilation(ndimage.binary_closing(prop_mask, iterations=3), iterations=3)

    # ---- boundary walls -> boxes
    walls = []
    for wall in WALLS:
        segs, cells = fit_wall(pts, ground_interp, g, *wall)
        walls += segs
        prop_mask |= cells

    # drop scanned prop/wall points (they are replaced by STL models / boxes)
    r, c, ok = g.index(pts[:, 0], pts[:, 1])
    keep = ok.copy()
    keep[ok] = ~prop_mask[r[ok], c[ok]]
    # sparse "mixed pixel" noise: elevated points with almost no elevated neighbours
    elev = keep & (pts[:, 2] - ground_interp(pts[:, 0], pts[:, 1]) > 0.25)
    ecnt = np.zeros((g.H, g.W))
    np.add.at(ecnt, (r[elev], c[elev]), 1)
    support = ndimage.uniform_filter(ecnt, 3, mode="constant") * 9      # 30 x 30 cm
    lonely = elev.copy()
    lonely[elev] = support[r[elev], c[elev]] < 5
    keep &= ~lonely
    print("noise points removed:", int(lonely.sum()))
    if REMOVE_PEOPLE:
        hag_pt = pts[:, 2] - ground_interp(pts[:, 0], pts[:, 1])
        hmax = np.zeros((g.H, g.W))
        np.maximum.at(hmax, (r[keep], c[keep]), hag_pt[keep])
        lab, n = ndimage.label(ndimage.binary_dilation(hmax > 0.3, iterations=3))
        cells = ndimage.sum((hmax > 0.3), lab, np.arange(1, n + 1))
        tall = ndimage.maximum(hmax, lab, np.arange(1, n + 1))
        bad = np.zeros(n + 1, bool)
        bad[1:] = (tall > PERSON_MIN_H) & (cells <= PERSON_MAX_CELLS)
        person = ndimage.binary_dilation(bad[lab], iterations=2)
        drop = keep.copy()
        drop[keep] = person[r[keep], c[keep]]
        keep &= ~drop
        print("people/poles removed: %d blobs, %d points" % (bad.sum(), int(drop.sum())))
    p = pts[keep]
    r, c = r[keep], c[keep]

    # ---- step 4: height grid
    cnt = np.zeros((g.H, g.W))
    zsum = np.zeros((g.H, g.W))
    zmax = np.full((g.H, g.W), -np.inf)
    zlo = np.full((g.H, g.W), np.inf)
    np.add.at(cnt, (r, c), 1)
    np.add.at(zsum, (r, c), p[:, 2])
    np.maximum.at(zmax, (r, c), p[:, 2])
    np.minimum.at(zlo, (r, c), p[:, 2])
    has = cnt > 0
    z = np.full((g.H, g.W), np.nan)
    flat_cell = has & ((zmax - zlo) < 0.08)
    z[flat_cell] = zsum[flat_cell] / cnt[flat_cell]          # floor: mean (less noise)
    z[has & ~flat_cell] = zmax[has & ~flat_cell]              # structure: top surface

    # spike removal: a cell may not stick out > 15 cm above all of its 8 neighbours
    zn = np.where(has, z, -np.inf)
    fp8 = np.ones((3, 3), bool)
    fp8[1, 1] = False
    neigh_max = ndimage.maximum_filter(zn, footprint=fp8, mode="nearest")
    spike = has & (z > neigh_max + 0.15)
    z[spike] = np.where(np.isfinite(neigh_max[spike]), neigh_max[spike], np.nan)
    print("cells: %d  empty: %.1f%%  spikes removed: %d" % (z.size, 100 * np.isnan(z).mean(), spike.sum()))

    # hole filling: ground estimate, then close 1-2 cell gaps in walls
    holes = np.isnan(z)
    z[holes] = ground[holes]
    closed = ndimage.grey_closing(z, size=(3, 3))
    z[holes] = closed[holes]

    # smooth floor only (cells whose 3x3 neighbourhood is nearly flat)
    rng3 = ndimage.maximum_filter(z, 3) - ndimage.minimum_filter(z, 3)
    flat = rng3 < 0.10
    sm = masked_gaussian(z, flat, 1.0)
    z = np.where(flat & np.isfinite(sm), sm, z)

    # ---- texture from intensity
    tg = Grid(CROP["x0"], CROP["x1"], CROP["y0"], CROP["y1"], TEX_RES)
    tr, tc, tok = tg.index(p[:, 0], p[:, 1])
    isum = np.zeros((tg.H, tg.W))
    icnt = np.zeros((tg.H, tg.W))
    np.add.at(isum, (tr[tok], tc[tok]), p[tok, 3])
    np.add.at(icnt, (tr[tok], tc[tok]), 1)
    inten = masked_gaussian(np.where(icnt > 0, isum / np.maximum(icnt, 1), 0), icnt > 0, 1.2)
    lo, hi = np.nanpercentile(inten, [2, 99.5])
    t = np.clip((inten - lo) / (hi - lo), 0, 1) ** 0.6
    # fill unobserved patches (removed props, shadows) by inpainting, not nearest copy:
    # a texel is a hole when no point lies within ~15 cm (scan has ~0.5 pts per texel)
    coverage = ndimage.gaussian_filter((icnt > 0).astype(np.float64), 3.0)
    tex_holes = ~np.isfinite(t) | (coverage < 0.04)
    t8 = np.where(np.isfinite(t), t * 255, 0).astype(np.uint8)
    t = cv2.inpaint(t8, tex_holes.astype(np.uint8), 6, cv2.INPAINT_TELEA) / 255.0
    base = np.array([150, 170, 185], np.float64)              # BGR, warm grey regolith
    tex = (base * (0.55 + 0.6 * t[..., None])).clip(0, 255).astype(np.uint8)
    tex = cv2.flip(tex, 0)                                     # image row 0 = max y

    # ---- step 5: write files
    models = os.path.join(out_dir, "models")
    arena_dir = os.path.join(models, "arch_arena")
    mesh_dir = os.path.join(arena_dir, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)
    cv2.imwrite(os.path.join(mesh_dir, "arena_texture.png"), tex)
    write_obj(os.path.join(mesh_dir, "arena_visual.obj"), g, z)
    coll = ndimage.maximum_filter(z, size=COLL_FACTOR)[::COLL_FACTOR, ::COLL_FACTOR]
    cg = Grid(g.x0, g.x0 + (coll.shape[1] - 1) * RES * COLL_FACTOR,
              g.y0, g.y0 + (coll.shape[0] - 1) * RES * COLL_FACTOR, RES * COLL_FACTOR)
    write_stl(os.path.join(mesh_dir, "arena_collision.stl"), grid_tris(cg, coll))
    np.save(os.path.join(mesh_dir, "heightgrid_10cm.npy"), z.astype(np.float32))
    write_arena_model(arena_dir, walls)

    for name, prop in props.items():
        d = os.path.join(models, "arch_" + name)
        os.makedirs(os.path.join(d, "meshes"), exist_ok=True)
        write_stl(os.path.join(d, "meshes", name + ".stl"), prop["tris"])
        write_prop_model(d, name, prop["size"])

    os.makedirs(os.path.join(out_dir, "worlds"), exist_ok=True)
    write_world(os.path.join(out_dir, "worlds", "arch_arena.world"), poses, float(np.nanmin(z)))
    print("terrain z range %.2f .. %.2f, visual tris %d, collision tris %d"
          % (np.nanmin(z), np.nanmax(z), 2 * (g.W - 1) * (g.H - 1), 2 * (cg.W - 1) * (cg.H - 1)))


def fit_wall(pts, ground_at, g, name, axis, nominal, rng, outside):
    """Fit a straight wall to the scan; return (box segments, grid mask of cells to drop:
    the wall itself and everything on its outside).

    Each segment: dict(name, cx, cy, z0, z1, length, yaw).
    """
    perp_i, along_i = (0, 1) if axis == "x" else (1, 0)
    hag = pts[:, 2] - ground_at(pts[:, 0], pts[:, 1])
    along, perp = pts[:, along_i], pts[:, perp_i]
    m = (hag > 0.35) & (np.abs(perp - nominal) < 0.4) & (along > rng[0]) & (along < rng[1])
    a, p = along[m], perp[m]
    keep = np.ones(len(a), bool)
    for _ in range(3):                                         # robust line fit
        coef = np.polyfit(a[keep], p[keep], 1)
        keep = np.abs(p - np.polyval(coef, a)) < 0.15
    a, z = a[keep], pts[m][keep, 2]
    # occupancy along the wall at 10 cm, close gaps < 0.5 m, keep runs >= 0.3 m
    bins = np.arange(rng[0], rng[1] + 0.1, 0.1)
    occ = np.histogram(a, bins)[0] > 0
    occ = ndimage.binary_closing(np.pad(occ, 5), np.ones(5, bool))[5:-5]
    lab, n = ndimage.label(occ)
    segs = []
    mask = np.zeros((g.H, g.W), bool)
    for k, sl in enumerate(ndimage.find_objects(lab)):
        s0, s1 = bins[sl[0].start], bins[sl[0].stop]
        if s1 - s0 < 0.3:
            continue
        top = float(np.percentile(z[(a >= s0) & (a < s1)], 95))
        line_a = np.linspace(s0, s1, int((s1 - s0) / 0.05) + 2)
        line_p = np.polyval(coef, line_a)
        lx, ly = (line_p, line_a) if axis == "x" else (line_a, line_p)
        z0 = float(ground_at(lx, ly).min()) - 0.10                # embed slightly in ground
        mid_a = (s0 + s1) / 2
        mid_p = float(np.polyval(coef, mid_a))
        cx, cy = (mid_p, mid_a) if axis == "x" else (mid_a, mid_p)
        ang = np.arctan(coef[0])
        yaw = (np.pi / 2 - ang) if axis == "x" else ang          # box x-axis along the wall
        segs.append(dict(name="%s_%d" % (name, k), cx=cx, cy=cy, z0=z0, z1=top,
                         length=(s1 - s0) / np.cos(ang), yaw=yaw))
        # mark terrain cells within 0.3 m of the segment for removal
        for off in np.arange(-0.3, 0.31, RES / 2):
            px, py = (lx + off, ly) if axis == "x" else (lx, ly + off)
            rr, cc, ok = g.index(px, py)
            mask[rr[ok], cc[ok]] = True
    # everything beyond the wall line (outside the field) is flattened as well
    GX, GY = np.meshgrid(g.xs(), g.ys())
    A, P = (GY, GX) if axis == "x" else (GX, GY)
    mask |= outside * (P - np.polyval(coef, A)) > 0.3
    for s in segs:
        print("wall %-9s centre (%6.2f, %6.2f) length %5.2f m  top z %.2f  height %.2f m"
              % (s["name"], s["cx"], s["cy"], s["length"], s["z1"], s["z1"] - s["z0"] - 0.10))
    return segs, mask


def grid_tris(g, z):
    X, Y = np.meshgrid(g.xs()[: z.shape[1]], g.ys()[: z.shape[0]])
    V = np.stack([X, Y, z], -1)
    a, b = V[:-1, :-1], V[:-1, 1:]
    c, d = V[1:, 1:], V[1:, :-1]
    t1 = np.stack([a, b, c], -2).reshape(-1, 3, 3)
    t2 = np.stack([a, c, d], -2).reshape(-1, 3, 3)
    return np.concatenate([t1, t2])


def write_obj(path, g, z):
    H, W = z.shape
    X, Y = np.meshgrid(g.xs(), g.ys())
    u = (X - g.x0) / (X.max() - g.x0)
    v = (Y - g.y0) / (Y.max() - g.y0)
    dzdy, dzdx = np.gradient(z, RES)
    n = np.stack([-dzdx, -dzdy, np.ones_like(z)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    idx = np.arange(H * W).reshape(H, W) + 1
    a, b, c, d = idx[:-1, :-1], idx[:-1, 1:], idx[1:, 1:], idx[1:, :-1]
    f = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
    mtl = os.path.splitext(os.path.basename(path))[0] + ".mtl"
    with open(path, "w") as fh:
        fh.write("# ARCh 2025 arena terrain, generated from LiDAR scan\nmtllib %s\no arena\n" % mtl)
        np.savetxt(fh, np.stack([X.ravel(), Y.ravel(), z.ravel()], 1), fmt="v %.3f %.3f %.3f")
        np.savetxt(fh, np.stack([u.ravel(), v.ravel()], 1), fmt="vt %.5f %.5f")
        np.savetxt(fh, n.reshape(-1, 3), fmt="vn %.4f %.4f %.4f")
        fh.write("usemtl regolith\n")
        np.savetxt(fh, np.repeat(f, 3, axis=1), fmt="f %d/%d/%d %d/%d/%d %d/%d/%d")
    with open(os.path.join(os.path.dirname(path), mtl), "w") as fh:
        fh.write("newmtl regolith\nKa 0.3 0.3 0.3\nKd 1.0 1.0 1.0\nKs 0.02 0.02 0.02\nNs 5\nd 1.0\nillum 2\n"
                 "map_Kd arena_texture.png\n")


def write_arena_model(d, walls):
    open(os.path.join(d, "model.config"), "w").write(MODEL_CONFIG.format(
        name="arch_arena", desc="ARCh 2025 field reconstructed from the LiDAR scan (2.5D, 10 cm grid)."))
    wall_links = "".join("""
    <link name="wall_{name}">
      <pose>{cx:.3f} {cy:.3f} {zc:.3f} 0 0 {yaw:.5f}</pose>
      <collision name="collision"><geometry><box><size>{L:.3f} {T:.3f} {h:.3f}</size></box></geometry></collision>
      <visual name="visual">
        <geometry><box><size>{L:.3f} {T:.3f} {h:.3f}</size></box></geometry>
        <material><ambient>0.45 0.38 0.30 1</ambient><diffuse>0.72 0.62 0.48 1</diffuse></material>
      </visual>
    </link>""".format(name=w["name"], cx=w["cx"], cy=w["cy"], zc=(w["z0"] + w["z1"]) / 2, yaw=w["yaw"],
                      L=w["length"], T=WALL_THICKNESS, h=w["z1"] - w["z0"]) for w in walls)
    open(os.path.join(d, "model.sdf"), "w").write("""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="arch_arena">
    <static>true</static>
    <link name="terrain">
      <collision name="collision">
        <geometry><mesh><uri>model://arch_arena/meshes/arena_collision.stl</uri></mesh></geometry>
        <surface>
          <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
        </surface>
      </collision>
      <visual name="visual">
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>model://arch_arena/meshes/arena_visual.obj</uri></mesh></geometry>
      </visual>
    </link>
    <!-- boundary walls fitted to the scan (gaps = entrances found in the scan) -->{walls}
  </model>
</sdf>
""".replace("{walls}", wall_links))


def write_prop_model(d, name, size):
    title = name.replace("_", " ").title()
    open(os.path.join(d, "model.config"), "w").write(MODEL_CONFIG.format(
        name="arch_" + name,
        desc="ARCh 2025 prop: %s (%.2f x %.2f x %.2f m). Origin at bottom-centre." % ((title,) + tuple(size))))
    open(os.path.join(d, "model.sdf"), "w").write("""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="arch_{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><mesh><uri>model://arch_{name}/meshes/{name}.stl</uri></mesh></geometry>
      </collision>
      <visual name="visual">
        <geometry><mesh><uri>model://arch_{name}/meshes/{name}.stl</uri></mesh></geometry>
        <material>
          <ambient>0.55 0.55 0.58 1</ambient>
          <diffuse>0.75 0.75 0.78 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""".format(name=name))


MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author><name>generated by tools/build_arena.py</name></author>
  <description>{desc}</description>
</model>
"""


def _floating(filename, x=0, y=0, w=5, h=5):
    return """      <plugin filename="{0}" name="{0}">
        <gz-gui>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
          <property key="resizable" type="bool">false</property>
          <property key="x" type="double">{1}</property>
          <property key="y" type="double">{2}</property>
          <property key="width" type="double">{3}</property>
          <property key="height" type="double">{4}</property>
        </gz-gui>
      </plugin>
""".format(filename, x, y, w, h)


# gz-sim has no <gui><camera>: the start view is a property of the 3D view plugin, and a
# world that lists one GUI plugin has to list all of them.
GUI = """    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property key="showTitleBar" type="bool">false</property>
          <property key="state" type="string">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.45 0.45 0.45</ambient_light>
        <background_color>0.62 0.72 0.85</background_color>
        <camera_pose>-45 -35 30 0 0.55 0.65</camera_pose>
      </plugin>
""" + "".join(_floating(p) for p in (
    "GzSceneManager", "InteractiveViewControl", "CameraTracking", "EntityContextMenuPlugin",
    "SelectEntities", "MarkerManager", "VisualizationCapabilities", "Spawn")) + "".join((
    _floating("Shapes", 0, 0, 300, 50), _floating("Lights", 300, 0, 150, 50),
    _floating("TransformControl", 0, 50, 250, 50), _floating("Screenshot", 250, 50, 50, 50),
    _floating("CopyPaste", 300, 50, 100, 50))) + """      <plugin filename="WorldControl" name="World control">
        <gz-gui>
          <title>World control</title>
          <property key="showTitleBar" type="bool">false</property>
          <property key="resizable" type="bool">false</property>
          <property key="height" type="double">72</property>
          <property key="z" type="double">1</property>
          <property key="state" type="string">floating</property>
          <anchors target="3D View">
            <line own="left" target="left"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <play_pause>true</play_pause>
        <step>true</step>
        <start_paused>true</start_paused>
        <use_event>true</use_event>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <gz-gui>
          <title>World stats</title>
          <property key="showTitleBar" type="bool">false</property>
          <property key="resizable" type="bool">false</property>
          <property key="height" type="double">110</property>
          <property key="width" type="double">290</property>
          <property key="z" type="double">1</property>
          <property key="state" type="string">floating</property>
          <anchors target="3D View">
            <line own="right" target="right"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <sim_time>true</sim_time>
        <real_time>true</real_time>
        <real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
      <plugin filename="ComponentInspector" name="Component inspector">
        <gz-gui>
          <property key="state" type="string">docked</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="EntityTree" name="Entity tree">
        <gz-gui>
          <property key="state" type="string">docked</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
    </gui>
"""


def write_world(path, poses, zmin):
    includes = "\n".join(
        """    <include>
      <name>{n}</name>
      <uri>model://arch_{n}</uri>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
    </include>""".format(n=n, x=x, y=y, z=z, yaw=yaw) for n, (x, y, z, yaw) in poses.items())
    open(path, "w").write("""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="arch_arena">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <!-- needed as soon as a robot carries cameras/lidars, an IMU or contact sensors -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.62 0.72 0.85 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- safety floor outside the scanned area (the field's top side is open) -->
    <model name="outer_ground">
      <static>true</static>
      <pose>0 0 {gz:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
        <visual name="v">
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.35 0.35 0.33 1</ambient><diffuse>0.45 0.45 0.42 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- field terrain from the LiDAR scan; scan coordinates are kept (pose 0) -->
    <include>
      <uri>model://arch_arena</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <!-- props: positions/yaw estimated from the scan by tools/build_arena.py -->
{includes}

{gui}  </world>
</sdf>
""".format(gz=zmin - 0.05, includes=includes, gui=GUI))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
