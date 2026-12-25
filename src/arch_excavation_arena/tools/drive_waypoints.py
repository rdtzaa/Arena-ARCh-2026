#!/usr/bin/env python3
"""Drive the rover along waypoints, correcting its position from /odom (ground truth).

    ros2 run arch_excavation_arena drive_waypoints.py 3.0,2.0 5.0,1.9 7.6,1.4

Pure pursuit on the line start -> waypoint 1 -> waypoint 2 ... in world coordinates (m). It
knows nothing about obstacles; it is a test driver, not a navigation stack.
"""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class WaypointDriver(Node):
    def __init__(self, speed=0.35, max_turn=0.6, lookahead=0.6, tolerance=0.10):
        super().__init__("waypoint_driver")
        self.speed, self.max_turn, self.lookahead, self.tolerance = speed, max_turn, lookahead, tolerance
        self.path, self.progress, self.done = None, 0.0, True
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def follow(self, waypoints):
        self.waypoints, self.path, self.progress, self.done = np.asarray(waypoints, float), None, 0.0, False

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd.publish(msg)

    def on_odom(self, msg):
        if self.done:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        here = np.array([p.x, p.y])
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        if self.path is None:
            points = np.vstack([here, self.waypoints])
            self.lengths = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
            self.path = points
        # closest point ahead on the path, then a target a bit further along it
        s = np.arange(self.progress, min(self.progress + 1.0, self.lengths[-1]) + 0.01, 0.01)
        on_path = np.stack([np.interp(s, self.lengths, self.path[:, k]) for k in (0, 1)], 1)
        self.progress = float(s[np.linalg.norm(on_path - here, axis=1).argmin()])
        remaining = self.lengths[-1] - self.progress
        if remaining < self.tolerance:
            self.done = True
            self.send()
            return
        target = [np.interp(self.progress + self.lookahead, self.lengths, self.path[:, k]) for k in (0, 1)]
        error = wrap(math.atan2(target[1] - here[1], target[0] - here[0]) - yaw)
        # far off course: turn in place; the drift this causes is corrected on the next steps
        v = 0.0 if abs(error) > 1.0 else self.speed * math.cos(error) * min(1.0, 0.3 + remaining)
        self.send(v, max(-self.max_turn, min(self.max_turn, 1.5 * error)))


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if not args:
        raise SystemExit(__doc__)
    rclpy.init()
    node = WaypointDriver()
    node.follow([[float(c) for c in a.split(",")] for a in args])
    try:
        while not node.done:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    node.send()
    rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
