#!/usr/bin/env python3
"""Render every layout from above, in perspective and through the rover's camera.

    ./render.sh            # -> docs/<layout>_{top,perspective,camera}.jpg

The perspective view is taken from behind the RAZ end, like Figure 8.1 of the rules. Zone limits
and labels are drawn on the image afterwards; they do not exist in the simulated world.
"""
import math
import os
import subprocess
import sys

import cv2
import numpy as np

from measure_arena import Arena
from sim import PKG, Camera, Session, isolated_env, rover_sdf


def line(image, camera, p, q, color, thickness=2):
    points = np.linspace(p, q, 60)
    pixels, depth = camera.project(points)
    for i in range(len(points) - 1):
        if depth[i] > 0.1 and depth[i + 1] > 0.1:
            cv2.line(image, *(tuple(int(round(v)) for v in pixels[k]) for k in (i, i + 1)), color, thickness, cv2.LINE_AA)


def label(image, camera, p, text, color, scale):
    (x, y), = camera.project(p)[0]
    (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    o = (int(x - w / 2), int(y + h / 2))
    cv2.putText(image, text, o, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(image, text, o, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def annotate(image, camera, arena, scale):
    image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    orange, yellow, white = (30, 110, 240), (0, 210, 255), (255, 255, 255)

    def rect(r, color):
        c = [(r[0], r[1], 0.02), (r[2], r[1], 0.02), (r[2], r[3], 0.02), (r[0], r[3], 0.02)]
        for a, b in zip(c, c[1:] + c[:1]):
            line(image, camera, a, b, color)

    oz = arena.zones["oz"]
    for x in (oz[0], oz[2]):
        line(image, camera, (x, oz[1], 0.02), (x, oz[3], 0.02), orange)
    rect(arena.start_zone, orange)
    rect(arena.bcz_rect(), yellow)
    W = arena.y1 - arena.y0
    b, s = arena.bcz_rect(), arena.start_zone
    for key, text in (("raz", "RAZ"), ("oz", "OZ"), ("bcz_side", "sisi BCZ")):
        z = arena.zones[key]
        x = z[0] + 0.2 * (z[2] - z[0]) if key == "bcz_side" else (z[0] + z[2]) / 2     # clear of the BCZ label
        label(image, camera, (x, 0.55 * W, 0), "%s %.2f m" % (text, z[2] - z[0]), yellow, scale)
    label(image, camera, ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0), "BCZ %.1f x %.1f m" % (b[2] - b[0], b[3] - b[1]), white, scale)
    label(image, camera, ((s[0] + s[2]) / 2, s[1] + 0.12, 0), "start %.1f x %.1f m" % (s[2] - s[0], s[3] - s[1]), white, scale)
    if scale < 0.7:
        for t in arena.info["tags"]["items"]:
            label(image, camera, (t["x"] - 0.18 * math.cos(t["yaw"]), t["y"] - 0.15 * math.sin(t["yaw"]), t["z"]),
                  str(t["id"]), white, 0.6)
    return image


def render(layout, out):
    arena = Arena(os.path.join(PKG, "worlds", layout + ".world"), os.path.join(PKG, "models"))
    L, W = arena.x1 - arena.x0, arena.y1 - arena.y0
    cameras = {
        "top": Camera.at(L / 2, W / 2, 1.4 * L, 0, math.pi / 2 - 1e-4, math.pi / 2, 2 * math.atan(0.56 / 1.4), 1600, 760),
        "perspective": Camera.at(-0.17 * L, W / 2, 0.52 * L, 0, 0.77, 0, math.radians(68), 1280, 960)}
    with Session(layout, 0.5, os.path.join(out, layout + ".log")) as sim:
        sim.use_rover_model(rover_sdf(0.5))
        if not sim.wait(lambda: sim.track, 60):
            raise SystemExit("the rover did not appear")
        sim.run(2.0)
        images = sim.survey(cameras)
        images["camera"], _ = sim.camera_image()
    for name, image in images.items():
        view = annotate(image, cameras[name], arena, 0.6 if name == "top" else 0.75) if name in cameras \
            else cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        cv2.imwrite(os.path.join(out, "%s_%s.jpg" % (layout, name)), view, [cv2.IMWRITE_JPEG_QUALITY, 90])


if __name__ == "__main__":
    out = os.path.join(PKG, "docs")
    if len(sys.argv) == 3 and sys.argv[1] == "--layout":
        render(sys.argv[2], out)
        sys.exit()
    os.makedirs(out, exist_ok=True)
    names = sorted(f[:-6] for f in os.listdir(os.path.join(PKG, "worlds")) if f.endswith(".world"))
    jobs = [subprocess.Popen([sys.executable, os.path.abspath(__file__), "--layout", n], env=isolated_env(i))
            for i, n in enumerate(names)]
    failed = [n for n, j in zip(names, jobs) if j.wait(180)]
    for n in names:
        log = os.path.join(out, n + ".log")
        if os.path.exists(log) and n not in failed:
            os.remove(log)
    sys.exit("failed: %s, see docs/*.log" % failed if failed else 0)
