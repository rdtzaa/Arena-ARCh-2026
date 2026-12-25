#!/usr/bin/env python3
"""Geometry shared by the nodes of this package. Rectangles are (x_min, y_min, x_max, y_max)."""
import math

import numpy as np
import yaml

# Rectangle around all collision shapes of the rover in base_footprint (m): 1.13 x 1.01 m.
# tools/verify.py compares it with the rover's SDF.
FRONT, REAR, HALF_WIDTH = 0.566, -0.566, 0.505


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def footprint(x, y, yaw):
    """Corners of the rover, front left first, then clockwise."""
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.array([(FRONT, HALF_WIDTH), (FRONT, -HALF_WIDTH), (REAR, -HALF_WIDTH), (REAR, HALF_WIDTH)])
    return p @ np.array([[c, s], [-s, c]]) + (x, y)


def rect_corners(r):
    return np.array([(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])], float)


def convex_gap(P, Q):
    """Distance between two convex polygons or segments; 0 when they touch or overlap."""
    def axes(A):
        e = np.roll(A, -1, 0) - A
        return np.stack([-e[:, 1], e[:, 0]], 1)
    separated = False
    for n in np.vstack([axes(P), axes(Q)]):
        if np.linalg.norm(n) < 1e-12:
            continue
        a, b = P @ n, Q @ n
        separated |= bool(a.max() < b.min() or b.max() < a.min())
    if not separated:
        return 0.0

    def corner_to_edges(A, B):
        a, d = B, np.roll(B, -1, 0) - B
        rel = A[:, None] - a[None]
        t = np.clip((rel * d).sum(2) / np.maximum((d * d).sum(1), 1e-12), 0, 1)
        return np.linalg.norm(rel - t[..., None] * d, axis=2).min()
    return float(min(corner_to_edges(P, Q), corner_to_edges(Q, P)))


def load_map(path):
    return yaml.safe_load(open(path))


def public_map(data):
    """What the team knows before the run (rule 12.4.3): everything except rocks and craters."""
    return {k: data[k] for k in ("layout", "arena", "start", "zones", "tags")}
