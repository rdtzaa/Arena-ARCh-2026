#!/usr/bin/env python3
"""The arena with an undulating surface and another ground friction, to find where the autonomy fails.

    python3 tools/rough_terrain.py --waves 0.03 --friction 0.5 --layout start_raz --out /tmp/rough
    ros2 launch arch_task4_autonomy task4.launch.py layout:=start_raz arena_dir:=/tmp/rough

--waves is the height from the lowest to the highest point of the added undulation (m); hills are
roughly 1 m apart. The ground is still rigid: wheels neither sink in nor push sand around.
"""
import argparse
import os
import sys

import numpy as np
import yaml
from scipy import ndimage

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARENA = os.path.join(os.path.dirname(PKG), "arch_excavation_arena")
sys.path.insert(0, os.path.join(ARENA, "tools"))
import generate_arena  # noqa: E402

HILL = 0.22         # sigma of the smoothing (m)

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--waves", type=float, default=0.0)
    ap.add_argument("--friction", type=float, default=0.8, help="0.8 is the value of the normal arena")
    ap.add_argument("--layout", default="start_raz")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    cfg = generate_arena.load_config(os.path.join(ARENA, "config", "arena.yaml"))
    cfg["terrain"]["friction"] = args.friction
    spawn = generate_arena.resolve(cfg)["starts"][args.layout]["spawn"]
    plain = generate_arena.terrain_grid

    def wavy(geo, cfg, rng):
        xs, ys, z = plain(geo, cfg, rng)
        w = ndimage.gaussian_filter(np.random.default_rng(args.seed).standard_normal(z.shape), HILL / cfg["terrain"]["grid"])
        w *= args.waves / np.ptp(w)
        X, Y = np.meshgrid(xs, ys)
        # the rover is spawned at a fixed height, so the ground there stays at z = 0 on average
        w -= w[(abs(X - spawn["x"]) < 0.57) & (abs(Y - spawn["y"]) < 0.51)].mean()
        return xs, ys, z + w

    generate_arena.terrain_grid = wavy
    os.makedirs(args.out, exist_ok=True)
    config = os.path.join(args.out, "arena.yaml")
    yaml.safe_dump(cfg, open(config, "w"))
    generate_arena.generate(config, args.out)
    print("waves %.3f m, friction %.2f -> %s" % (args.waves, args.friction, args.out))
