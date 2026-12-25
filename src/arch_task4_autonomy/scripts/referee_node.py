#!/usr/bin/env python3
"""Referee: judges a run from ground truth and contacts. The only node that may see them.

Uses /ground_truth/odom (true pose), /arena/contacts, the full arena file with rocks and craters,
/mission/state and the pose estimate (TF map -> base_footprint). Prints a verdict, writes it as
JSON to result_file and exits when the mission has ended.
"""
import json
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from task4_common import convex_gap, footprint, load_map, rect_corners, wrap, yaw_of

# limits of the task, not parameters
MAX_FRONT_TO_BCZ = 0.50         # m
MAX_TIME = 35 * 60              # s, rule 12.2
MAX_POSITION_ERROR = 0.20       # m
MAX_YAW_ERROR = 5.0             # deg
STOP_TIME = 10.0                # s standing still for digging and dumping
STILL = 0.02                    # m and rad of movement that still count as standing
WHEELS = [(sx * 0.425, sy * 0.4225) for sx in (1, -1) for sy in (1, -1)]


def up_of(q):
    """The rover's upward axis in the map."""
    return np.array([2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x ** 2 + q.y ** 2)])


class Referee(Node):
    def __init__(self):
        super().__init__("referee")
        self.world = load_map(self.declare_parameter("arena_file", "").value)
        self.result_file = self.declare_parameter("result_file", "").value
        self.label = self.declare_parameter("label", "").value
        self.track, self.contacts, self.events, self.errors = [], [], [], []
        self.pending = []
        self.lift = self.tilt = 0.0         # largest height and tilt error of the estimate, for information
        self.topics = {}
        self.buffer = Buffer(cache_time=Duration(seconds=30))
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, 100)
        self.create_subscription(Contacts, "/arena/contacts", self.on_contacts, 100)
        self.create_subscription(String, "/mission/state", self.on_state,
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.wall_start = time.monotonic()
        self.create_timer(5.0, self.look_at_graph)

    def on_truth(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        p = m.pose.pose.position
        self.track.append((t, p.x, p.y, yaw_of(m.pose.pose.orientation)))
        self.pending.append((*self.track[-1], p.z, up_of(m.pose.pose.orientation)))
        while self.pending and self.pending[0][0] < t - 0.5:    # the estimate comes a little later
            g = self.pending.pop(0)
            try:
                e = self.buffer.lookup_transform("map", "base_footprint", Time(nanoseconds=int(g[0] * 1e9))).transform
            except TransformException:
                self.errors.append((g[0], None, None))
                continue
            self.errors.append((g[0], math.hypot(e.translation.x - g[1], e.translation.y - g[2]),
                                abs(math.degrees(wrap(yaw_of(e.rotation) - g[3])))))
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(up_of(e.rotation), g[5]))))))
            self.lift = max(self.lift, abs(e.translation.z - g[4]))
            self.tilt = max(self.tilt, tilt)

    def on_contacts(self, m):
        for c in m.contacts:
            names = [c.collision1.name, c.collision2.name]
            hit = [n.split("::")[-1] for n in names if "::obstacles::" in n]
            if hit and any("rover" in n for n in names):
                self.contacts.append((self.now(), hit[0]))

    def on_state(self, m):
        self.events.append((self.now(), m.data))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def look_at_graph(self):
        """Who reads the ground truth and the contacts, and who writes TF."""
        if not rclpy.ok():
            return
        for topic in ("/ground_truth/odom", "/arena/contacts"):
            self.topics.setdefault(topic, set()).update(
                i.node_name for i in self.get_subscriptions_info_by_topic(topic))
        for topic in ("/tf", "/ground_truth/odom", "/arena/contacts", "/odom"):
            self.topics.setdefault("publishers of " + topic, set()).update(
                i.node_name for i in self.get_publishers_info_by_topic(topic))

    # ---- verdict
    def time_of(self, state):
        return next((t for t, s in self.events if s == state), None)

    def ended(self):
        if self.events and (self.events[-1][1] == "DONE" or self.events[-1][1].startswith("FAILED")):
            return self.now() > self.events[-1][0] + 1.0
        start = self.time_of("START")
        return start is not None and self.now() > start + MAX_TIME + 5

    def verdict(self):
        self.look_at_graph()
        z, checks, numbers = self.world["zones"], [], {}
        L, W = self.world["arena"]["length"], self.world["arena"]["width"]
        track = np.array(self.track)
        check = lambda ok, text: checks.append((bool(ok), text))
        start, end = self.time_of("START"), self.events[-1][0] if self.events else self.now()
        state = self.events[-1][1] if self.events else "nothing"
        check(state == "DONE", "mission ended with: %s" % state)
        if start is None or not len(track):
            check(False, "the mission never started")
            return checks, numbers
        run = track[track[:, 0] >= start]
        shapes = [footprint(*p[1:]) for p in run]
        to_zone = lambda s, name: convex_gap(s, rect_corners(z[name] if name in z else self.world["start"]["zone"]))

        # Activity 1: the whole rover out of the start zone
        gaps = np.array([to_zone(s, "start") for s in shapes])
        first = np.argmax(gaps > 0) if (gaps > 0).any() else None
        check(first is not None, "whole footprint out of the start zone" +
              (" after %.1f s" % (run[first, 0] - start) if first is not None else ": never"))

        def stop(name, zone):
            """The rover stands still long enough during a job, entirely in its zone."""
            t0, t1 = self.time_of(name), self.time_of(name + "_DONE")
            if t0 is None or t1 is None:
                check(False, "%s: not reached" % name)
                return None
            k = (run[:, 0] >= t0) & (run[:, 0] <= t1)
            here = [s for s, inside in zip(shapes, k) if inside]
            p = run[k]
            moved = max(np.ptp(p[:, 1]), np.ptp(p[:, 2]), np.ptp(np.unwrap(p[:, 3])))
            check(p[-1, 0] - p[0, 0] >= STOP_TIME - 0.1 and moved < STILL,
                  "%s (placeholder): stood still for %.1f s, moved %.3f" % (name, p[-1, 0] - p[0, 0], moved))
            in_zone(name, zone, here)
            return p, here

        def in_zone(name, zone, here):
            oz = min(to_zone(s, "oz") for s in here)
            c = np.concatenate(here)
            r = z[zone]
            inside = c[:, 0].min() >= r[0] and c[:, 0].max() <= r[2]
            numbers[name + "_oz_gap"] = oz
            check(oz > 0 and inside, "%s: whole footprint in %s, %.2f m clear of the OZ" % (name, zone, oz))

        stop("DIG", "raz")
        r = stop("DUMP", "bcz_side")
        if r is not None:
            p, here = r
            b = rect_corners(z["bcz"])
            front = max(convex_gap(s[:2], b) for s in here)
            # a ray from the middle of the front must hit the BCZ
            s, yaw = here[-1], p[-1, 3]
            ray = np.array([s[:2].mean(0), s[:2].mean(0) + np.array([math.cos(yaw), math.sin(yaw)])])
            facing = convex_gap(ray, b) == 0
            numbers["front_to_bcz"] = front
            check(front <= MAX_FRONT_TO_BCZ and facing, "DUMP: front %.2f m from the BCZ (max %.2f), %s, heading %.1f deg"
                  % (front, MAX_FRONT_TO_BCZ, "facing it" if facing else "NOT facing it", math.degrees(yaw)))
        if self.world["layout"] == "start_raz":
            in_zone("END", "raz", shapes[-25:])
        order = [s for _, s in self.events if s in ("DIG", "DUMP", "DONE")]
        # each leg must really have crossed the OZ, seen from the true track
        side = []
        for s, p in zip(shapes, run):
            if to_zone(s, "oz") > 0:
                here = "raz" if p[1] < z["oz"][0] else "bcz"
                if not side or side[-1] != here:
                    side.append(here)
        want = ["raz", "bcz", "raz"] if self.world["layout"] == "start_raz" else ["bcz", "raz", "bcz"]
        check(side == want and order == ["DIG", "DUMP", "DONE"], "zones visited: %s; jobs: %s" % (
            " > ".join(side), ", ".join(order)))

        corners = np.concatenate(shapes)
        wall = min(corners[:, 0].min(), corners[:, 1].min(), L - corners[:, 0].max(), W - corners[:, 1].max())
        check(wall > 0, "stayed inside the arena, closest to a wall %.2f m" % wall)
        names = sorted({n for _, n in self.contacts})
        listening = bool(self.topics["publishers of /arena/contacts"])
        check(not self.contacts and listening, "%d contacts%s%s" % (
            len(self.contacts), ": " + ", ".join(names) if names else "", "" if listening else ", but nobody publishes them"))
        took = end - start
        check(took < MAX_TIME, "simulated time %.0f s (max %d)" % (took, MAX_TIME))

        rocks = self.world.get("rocks", [])
        gap = [min(convex_gap(s, np.array([(r["x"], r["y"])] * 2)) - r["size"] / 2 for r in rocks)
               for s in shapes[::5]] if rocks else [float("nan")]
        e = [x for x in self.errors if x[0] >= start and x[0] <= end]
        good = np.array([x[1:] for x in e if x[1] is not None])
        missing = 1 - len(good) / max(1, len(e))
        check(len(good) and good[:, 0].max() <= MAX_POSITION_ERROR and good[:, 1].max() <= MAX_YAW_ERROR and missing < 0.02,
              "localisation error: max %.3f m and %.2f deg, mean %.3f m and %.2f deg (max %.2f m, %.0f deg); no estimate %.1f %%"
              % (*(good.max(0) if len(good) else (9, 9)), *(good.mean(0) if len(good) else (9, 9)),
                 MAX_POSITION_ERROR, MAX_YAW_ERROR, 100 * missing))

        # wheels that drove into a crater: reported, never a failure
        entries = 0
        for w in WHEELS:
            c, s = np.cos(run[:, 3]), np.sin(run[:, 3])
            x, y = run[:, 1] + c * w[0] - s * w[1], run[:, 2] + s * w[0] + c * w[1]
            for k in self.world.get("craters", []):
                inside = np.hypot(x - k["x"], y - k["y"]) < k["width"] / 2
                entries += int((np.diff(inside.astype(int)) == 1).sum())
        readers = {t: sorted(self.topics[t]) for t in ("/ground_truth/odom", "/arena/contacts")}
        check(all(v == ["referee"] for v in readers.values()) and not self.topics["publishers of /odom"],
              "readers of ground truth: %s; publishers of /tf: %s" % (
                  "; ".join("%s: %s" % (t, ", ".join(v)) for t, v in readers.items()),
                  ", ".join(sorted(self.topics["publishers of /tf"]))))
        wall_time = time.monotonic() - self.wall_start
        numbers.update(sim_time=took, contacts=len(self.contacts), touched=names, wall_gap=wall, rock_gap=min(gap),
                       max_error=float(good[:, 0].max()) if len(good) else None,
                       max_yaw_error=float(good[:, 1].max()) if len(good) else None,
                       crater_entries=entries, max_height_error=self.lift, max_tilt_error=self.tilt, wall_time=wall_time, readers=readers,
                       distance=float(np.hypot(*np.diff(run[:, 1:3], axis=0).T).sum()))
        return checks, numbers


def main():
    rclpy.init()
    node = Referee()
    try:
        while rclpy.ok() and not node.ended():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    checks, numbers = node.verdict()
    passed = all(ok for ok, _ in checks)
    print("REFEREE %s" % node.label, flush=True)
    for ok, text in checks:
        print("  %s %s" % ("ok  " if ok else "FAIL", text), flush=True)
    if "crater_entries" in numbers:
        print("  info wheels into a crater: %d; closest to a rock %.2f m; drove %.1f m; estimate off by "
              "%.3f m in height and %.2f deg in tilt" % (numbers["crater_entries"], numbers["rock_gap"], numbers["distance"],
                                                         numbers["max_height_error"], numbers["max_tilt_error"]), flush=True)
    print("REFEREE VERDICT: %s" % ("PASS" if passed else "FAIL"), flush=True)
    if node.result_file:
        step = max(1, len(node.track) // 2000)
        json.dump(dict(passed=passed, checks=checks, numbers=numbers, events=node.events, contacts=node.contacts[:50],
                       errors=node.errors[::step], track=node.track[::step]), open(node.result_file, "w"))


if __name__ == "__main__":
    main()
