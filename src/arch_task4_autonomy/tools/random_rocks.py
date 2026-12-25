#!/usr/bin/env python3
"""The arena with its rocks thrown to new random places in the Obstacle Zone.

    python3 tools/random_rocks.py --seed 7 --out /tmp/arena7
    ros2 launch arch_task4_autonomy task4.launch.py arena_dir:=/tmp/arena7

Same config, sizes and generator as arch_excavation_arena. A layout is only accepted if it keeps what
that arena guarantees: a free corridor of at least 1.4 m from the start zone to the RAZ and the BCZ,
measured on the generated meshes by arch_excavation_arena/tools/measure_arena.py.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARENA = os.path.join(os.path.dirname(PKG), "arch_excavation_arena")
sys.path.insert(0, os.path.join(ARENA, "tools"))
from generate_arena import generate, load_config, resolve  # noqa: E402
from measure_arena import Arena  # noqa: E402

CORRIDOR = 1.40


def crossable(geo, rocks, width):
    """Quick test on a 2 cm grid: can a disc of this width get from one side of the OZ to the other?"""
    res, (L, W) = 0.02, (geo["L"], geo["W"])
    free = np.zeros((int(W / res) + 2, int(L / res) + 2), np.uint8)
    free[1:-1, 1:-1] = 1
    for x, y, s in rocks + [(c["x"], c["y"], c["width"]) for c in geo["craters"]]:
        cv2.circle(free, (int(x / res) + 1, int(y / res) + 1), int(np.ceil(s / 2 / res)), 0, -1)
    room = cv2.distanceTransform(free, cv2.DIST_L2, 5) * res >= width / 2
    _, labels = cv2.connectedComponents(room.astype(np.uint8))
    row = lambda x: set(labels[:, int(x / res)]) - {0}
    return bool(row(geo["oz"][0] - 0.8) & row(geo["oz"][2] + 0.8))


def make(seed, out):
    rng = np.random.default_rng(seed)
    cfg = load_config(os.path.join(ARENA, "config", "arena.yaml"))
    geo = resolve(cfg)
    x0, _, x1, W = geo["oz"]
    os.makedirs(out, exist_ok=True)
    for attempt in range(1, 2000):
        rocks = []
        for r in sorted((r["size"] for r in cfg["rocks"]), reverse=True):
            for _ in range(200):
                x, y = rng.uniform(x0 + r / 2, x1 - r / 2), rng.uniform(r / 2 + 0.02, W - r / 2 - 0.02)
                if all(np.hypot(x - a, y - b) > (r + s) / 2 + 0.05 for a, b, s in
                       rocks + [(c["x"], c["y"], c["width"]) for c in geo["craters"]]):
                    rocks.append((x, y, r))
                    break
        if len(rocks) < len(cfg["rocks"]) or not crossable(geo, rocks, CORRIDOR + 0.04):
            continue
        cfg["rocks"] = [dict(x=round(float(x), 3), y=round(float(y), 3), size=float(s)) for x, y, s in rocks]
        config = os.path.join(out, "arena.yaml")
        yaml.safe_dump(cfg, open(config, "w"))
        generate(config, out)
        widths = [Arena(os.path.join(out, "worlds", layout + ".world"), os.path.join(out, "models")).corridor(target)
                  for layout in geo["starts"] for target in ("raz", "bcz")]
        if min(widths) >= CORRIDOR:
            return cfg["rocks"], min(widths), attempt
    raise SystemExit("no layout found for seed %d" % seed)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rocks, width, attempt = make(args.seed, args.out)
    print("seed %d (draw %d): narrowest corridor %.2f m; rocks %s" % (
        args.seed, attempt, width, ", ".join("(%.2f, %.2f)" % (r["x"], r["y"]) for r in rocks)))
