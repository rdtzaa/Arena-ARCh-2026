"""Measure a generated arena from its world, model.sdf and mesh files (never from the config).

Everything here works on the geometry that Gazebo loads: wall boxes, stick cylinders, rock
meshes and the terrain mesh. Zone limits have no geometry; they come from worlds/<layout>.yaml.
"""
import heapq
import math
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml
from scipy import ndimage
from scipy.interpolate import RegularGridInterpolator
from scipy.spatial import ConvexHull
from scipy.spatial.distance import pdist

EDGE_LEVELS = (0.010, 0.020)    # depths used to extrapolate where a crater wall reaches the surface
CRATER_MIN_DEPTH = 0.025        # deeper than any roughness of the terrain


# ---------------------------------------------------------------- files
def pose_matrix(element):
    text = element.findtext("pose") if element is not None else None
    x, y, z, r, p, w = map(float, (text or "0 0 0 0 0 0").split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
                     [-sp, cp * sr, cp * cr, z], [0, 0, 0, 1]])


def transform(T, v):
    return v @ T[:3, :3].T + T[:3, 3]


def load_mesh(path):
    """Vertices and triangles of an OBJ or binary STL file."""
    if path.lower().endswith(".stl"):
        data = open(path, "rb").read()
        n = int(np.frombuffer(data[80:84], "<u4")[0])
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        return rec["v"].reshape(-1, 3).astype(float), np.arange(3 * n).reshape(-1, 3)
    v, f = [], []
    for line in open(path):
        if line.startswith("v "):
            v.append(line[2:].split())
        elif line.startswith("f "):
            f.append([c.split("/")[0] for c in line[2:].split()])
    return np.array(v, float), np.array(f, int) - 1


# ---------------------------------------------------------------- plane geometry
def rect_polygon(r):
    return np.array([(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])], float)


def polygon_gap(P, Q):
    """Distance between two convex polygons; 0 when they touch or overlap."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    separated = False
    for B in (P, Q):
        d = np.roll(B, -1, axis=0) - B
        for n in np.stack([d[:, 1], -d[:, 0]], 1):
            if (P @ n).max() < (Q @ n).min() or (Q @ n).max() < (P @ n).min():
                separated = True
    if not separated:
        return 0.0
    best = math.inf
    for A, B in ((P, Q), (Q, P)):
        d = np.roll(B, -1, axis=0) - B
        t = np.clip(((A[:, None] - B) * d).sum(-1) / np.maximum((d * d).sum(-1), 1e-12), 0, 1)
        best = min(best, np.linalg.norm(A[:, None] - (B + t[..., None] * d), axis=-1).min())
    return float(best)


# ---------------------------------------------------------------- the arena
class Arena:
    def __init__(self, world_file, models_dir):
        self.info = yaml.safe_load(open(os.path.splitext(world_file)[0] + ".yaml"))
        self.zones, self.start = self.info["zones"], self.info["start"]
        self.start_zone, self.spawn = self.start["zone"], self.start["spawn"]
        collisions, visuals = {}, {}
        for include in ET.parse(world_file).getroot().iter("include"):
            uri = include.findtext("uri")
            model = ET.parse(os.path.join(models_dir, uri[len("model://"):], "model.sdf")).getroot().find("model")
            for link in model.findall("link"):
                T = pose_matrix(include) @ pose_matrix(model) @ pose_matrix(link)
                for kind, found in (("collision", collisions), ("visual", visuals)):
                    for e in link.findall(kind):
                        found[e.get("name")] = (T @ pose_matrix(e), e)
        self.visuals = visuals

        def mesh_of(item):
            T, e = item
            v, f = load_mesh(os.path.join(models_dir, e.findtext("geometry/mesh/uri")[len("model://"):]))
            return transform(T, v), f

        # walls: axis-aligned boxes; the visual mesh is checked against them
        self.walls = {}
        for name, (T, e) in collisions.items():
            if name.startswith("wall_"):
                half = np.array(e.findtext("geometry/box/size").split(), float) / 2
                corners = transform(T, np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * half)
                self.walls[name] = (corners.min(0), corners.max(0))
        self.wall_mesh = mesh_of(visuals["walls_visual"])

        v, _ = mesh_of(collisions["terrain"])
        assert collisions["terrain"][1].findtext("geometry/mesh/uri") == \
            visuals["terrain_visual"][1].findtext("geometry/mesh/uri"), "terrain is not driven on as shown"
        self.xs, self.ys = np.unique(v[:, 0]), np.unique(v[:, 1])
        assert len(v) == len(self.xs) * len(self.ys), "terrain mesh is not a regular grid"
        order = np.lexsort((v[:, 0], v[:, 1]))
        self.z = v[order, 2].reshape(len(self.ys), len(self.xs))
        self.height = RegularGridInterpolator((self.ys, self.xs), self.z)

        self.rocks = []
        for name, item in sorted(collisions.items()):
            if name.startswith("rock_"):
                p, _ = mesh_of(item)
                hull = p[ConvexHull(p).vertices]
                ground = float(self.height((p[:, 1].mean(), p[:, 0].mean())))
                self.rocks.append(dict(name=name, size=float(pdist(hull).max()), top=float(p[:, 2].max()) - ground,
                                       bottom=float(p[:, 2].min()) - ground,
                                       polygon=p[ConvexHull(p[:, :2]).vertices][:, :2]))
        self.sticks = []
        for name, (T, e) in sorted(collisions.items()):
            if name.startswith("stick_"):
                r, h = float(e.findtext("geometry/cylinder/radius")), float(e.findtext("geometry/cylinder/length"))
                red = []
                for k in sorted(n for n in visuals if n.startswith(name + "_stripe_")):
                    rgb = [float(c) for c in visuals[k][1].findtext("material/diffuse").split()[:3]]
                    red.append("red" if rgb[0] > 3 * rgb[1] else "white" if min(rgb) > 0.8 else "?")
                a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
                self.sticks.append(dict(name=name, x=T[0, 3], y=T[1, 3], top=T[2, 3] + h / 2, bottom=T[2, 3] - h / 2,
                                        tilt=math.degrees(math.acos(min(1.0, abs(T[2, 2])))), stripes=red,
                                        polygon=np.stack([T[0, 3] + r * np.cos(a), T[1, 3] + r * np.sin(a)], 1)))
        self.craters = self._find_craters()
        # inner faces of the walls
        self.x0, self.x1 = self.walls["wall_raz_end"][1][0], self.walls["wall_bcz_end"][0][0]
        self.y0, self.y1 = self.walls["wall_right"][1][1], self.walls["wall_left"][0][1]
        self._rasterise()

    # -------------------------------------------------- walls
    def inner_size(self):
        """Smallest (length, width) between opposite walls: (collision boxes, visual mesh)."""
        boxes = []
        for (lo, hi) in self.walls.values():
            q = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]])
            for a, b in zip(q, np.roll(q, -1, axis=0)):
                boxes.append((a, b))
        v, f = self.wall_mesh
        faces = []
        for t in v[f]:                       # vertical triangles seen from above are segments
            if np.ptp(t[:, 2]) > 0.1:
                i, j = max(((0, 1), (1, 2), (0, 2)), key=lambda e: np.linalg.norm(t[e[0], :2] - t[e[1], :2]))
                faces.append((t[i, :2], t[j, :2]))
        out = []
        c = np.array([(self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2])
        for segments in (boxes, faces):
            size = []
            for axis in (0, 1):
                gaps = []
                reach = 0.98 * (self.y1 - self.y0 if axis == 0 else self.x1 - self.x0) / 2
                for offset in np.linspace(-reach, reach, 41):
                    p = c.copy()
                    p[1 - axis] += offset
                    hits = [s[0][axis] for s in segments if abs(s[0][axis] - s[1][axis]) < 1e-6 and
                            min(s[0][1 - axis], s[1][1 - axis]) <= p[1 - axis] <= max(s[0][1 - axis], s[1][1 - axis])]
                    after, before = [h for h in hits if h > p[axis]], [h for h in hits if h < p[axis]]
                    gaps.append(min(after) - max(before) if after and before else math.inf)
                size.append(max(gaps) if max(gaps) == math.inf else min(gaps))
            out.append(tuple(size))
        return out

    # -------------------------------------------------- terrain
    def _find_craters(self):
        background = ndimage.median_filter(self.z, size=int(round(1.0 / (self.xs[1] - self.xs[0]))), mode="nearest")
        labels, n = ndimage.label(background - self.z > CRATER_MIN_DEPTH)
        self.outside_craters = np.ones_like(self.z, bool)
        X, Y = np.meshgrid(self.xs, self.ys)
        craters = []
        for i in range(1, n + 1):
            iy, ix = np.nonzero(labels == i)
            cx, cy = self.xs[ix].mean(), self.ys[iy].mean()
            r_seed = np.hypot(self.xs[ix] - cx, self.ys[iy] - cy).max()
            ring = np.hypot(X - cx, Y - cy)
            r = np.arange(0, 2 * r_seed + 0.3, 0.001)
            radii, levels = [], []
            for a in np.arange(0, 2 * np.pi, np.pi / 36):
                px = np.clip(cx + r * np.cos(a), self.xs[0], self.xs[-1])
                py = np.clip(cy + r * np.sin(a), self.ys[0], self.ys[-1])
                h = self.height(np.stack([py, px], 1))
                # the surface undulates by a few mm: compare with the ground just outside, per direction
                r_wall = r[np.argmax(h > background[iy, ix].mean() - EDGE_LEVELS[1])]
                level = h[(r > r_wall + 0.05) & (r < r_wall + 0.15)].mean()
                near, far = (r[np.argmax(h > level - d)] for d in EDGE_LEVELS)
                # extending the wall in a straight line overestimates a bowl slightly, never the reverse
                radii.append(near + (near - far) * EDGE_LEVELS[0] / (EDGE_LEVELS[1] - EDGE_LEVELS[0]))
                levels.append(level)
            level = np.mean(levels)
            radii = np.array(radii)
            a = np.arange(0, 2 * np.pi, np.pi / 36)
            widths = radii[:36] + radii[36:]
            craters.append(dict(name="crater_%d" % (len(craters) + 1), x=cx, y=cy, width=float(widths.max()),
                                mean_width=float(widths.mean()), depth=float(level - self.z[iy, ix].min()),
                                polygon=np.stack([cx + radii * np.cos(a), cy + radii * np.sin(a)], 1)))
            self.outside_craters &= ring > radii.max() + 0.03
        return craters

    def bcz_rect(self):
        """[x_min, y_min, x_max, y_max] through the stick centres."""
        p = np.array([(s["x"], s["y"]) for s in self.sticks])
        return [*p.min(0), *p.max(0)]

    def obstacles(self):
        return self.rocks + self.craters + self.sticks

    # -------------------------------------------------- free space
    def _rasterise(self, res=0.01):
        """Distance from every 1 cm cell to the nearest wall, rock, crater or stick."""
        self.res = res
        nx, ny = int(round((self.x1 - self.x0) / res)), int(round((self.y1 - self.y0) / res))
        occupied = np.ones((ny + 2, nx + 2), np.uint8)      # the border cells are the walls
        occupied[1:-1, 1:-1] = 0
        for o in self.obstacles():
            c = np.round((o["polygon"] - [self.x0, self.y0]) / res + 0.5).astype(np.int32)
            cv2.fillPoly(occupied, [c], 1)
        # one cell less, so that rounding can only make the free space smaller
        self.clear = np.clip(ndimage.distance_transform_edt(occupied == 0)[1:-1, 1:-1] * res - res, 0, None)
        self.cx = self.x0 + (np.arange(nx) + 0.5) * res
        self.cy = self.y0 + (np.arange(ny) + 0.5) * res
        self.CX, self.CY = np.meshgrid(self.cx, self.cy)

    def cell(self, x, y):
        return (int(np.clip((y - self.y0) / self.res, 0, len(self.cy) - 1)),
                int(np.clip((x - self.x0) / self.res, 0, len(self.cx) - 1)))

    def _distance_to_rect(self, r):
        return np.hypot(np.maximum(np.maximum(r[0] - self.CX, self.CX - r[2]), 0),
                        np.maximum(np.maximum(r[1] - self.CY, self.CY - r[3]), 0))

    def corridor(self, target):
        """Widest corridor (m) from the middle of the start zone to "raz" or "bcz".

        A corridor of width w exists when a disc of diameter w can move there without touching
        an obstacle or wall. It has arrived when it lies completely inside the RAZ and outside the
        start zone, or when it touches the edge of the BCZ.
        """
        if target == "raz":
            z = self.zones["raz"]
            goal = lambda r: ((self.CX - r >= z[0]) & (self.CX + r <= z[2]) &
                              (self._distance_to_rect(self.start_zone) >= r))
        else:
            near = self._distance_to_rect(self.bcz_rect())
            goal = lambda r: near <= r
        start = self.cell(self.spawn["x"], self.spawn["y"])

        def exists(w):
            labels, _ = ndimage.label(self.clear >= w / 2)
            return labels[start] > 0 and bool((goal(w / 2) & (labels == labels[start])).any())

        widths = np.arange(0.05, min(self.x1 - self.x0, self.y1 - self.y0), 0.01)
        passing = [w for w in widths if exists(w)]
        return float(max(passing)) if passing else 0.0

    def route(self, margin=0.85, step=5):
        """Waypoints from the spawn point to the far side of the OZ, staying away from obstacles."""
        oz = self.zones["oz"]
        forward = self.spawn["x"] < oz[0]
        clear, cx, cy = self.clear[::step, ::step], self.cx[::step], self.cy[::step]
        s = (self.cell(self.spawn["x"], self.spawn["y"])[0] // step, self.cell(self.spawn["x"], self.spawn["y"])[1] // step)
        dist, prev, queue, goal = {s: 0.0}, {}, [(0.0, s)], None
        while queue:
            d, n = heapq.heappop(queue)
            if d > dist[n]:
                continue
            beyond = cx[n[1]] - oz[2] if forward else oz[0] - cx[n[1]]
            if beyond >= margin and clear[n] >= margin:
                goal = n
                break
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    m = (n[0] + di, n[1] + dj)
                    if (di or dj) and 0 <= m[0] < clear.shape[0] and 0 <= m[1] < clear.shape[1] and clear[m] >= 0.6:
                        c = d + math.hypot(di, dj) * (1 + (0.8 / clear[m]) ** 4)
                        if c < dist.get(m, math.inf):
                            dist[m], prev[m] = c, n
                            heapq.heappush(queue, (c, m))
        if goal is None:
            return None
        path = [goal]
        while path[-1] in prev:
            path.append(prev[path[-1]])
        p = np.array([(cx[j], cy[i]) for i, j in reversed(path)])
        narrowest = min(self.clear[self.cell(*q)] for q in p)
        out, i = [p[0]], 0                       # drop points that a straight line can skip
        while i < len(p) - 1:
            for j in range(len(p) - 1, i, -1):
                line = p[i] + (p[j] - p[i]) * np.linspace(0, 1, 100)[:, None]
                if j == i + 1 or min(self.clear[self.cell(*q)] for q in line) >= min(0.8, narrowest - 0.03):
                    break
            out.append(p[j])
            i = j
        return np.array(out)
