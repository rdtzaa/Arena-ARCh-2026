#!/usr/bin/env python3
"""The autonomous phase as a list of steps. Starts by itself and needs no operator.

start_bcz:  RAZ (through the OZ) - dig - BCZ (through the OZ) - dump
start_raz:  dig spot in the RAZ  - dig - BCZ (through the OZ) - dump - RAZ (through the OZ)

All goals are derived from the zones in the map given to the teams; where the rocks are comes only
from /obstacle_map. The pose comes from TF (FAST-LIO). Driving is done by Nav2 actions.
The current step is published on /mission/state.
"""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from arch_task4_autonomy.action import ToolTask
from task4_common import FRONT, footprint, load_map, wrap, yaw_of

LATCHED = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionFailed(Exception):
    pass


class Mission(Node):
    def __init__(self):
        super().__init__("mission_node")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.map = load_map(p("arena_map", ""))
        self.gap = p("bcz_gap", 0.25)               # front of the rover to the BCZ while dumping (m)
        self.approach = p("bcz_approach", 0.60)     # straight part of the approach, also backed up after (m)
        self.attempts = p("attempts", 4)
        self.grid = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(OccupancyGrid, "/obstacle_map", lambda m: setattr(self, "grid", m), LATCHED)
        self.state_pub = self.create_publisher(String, "/mission/state", LATCHED)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.drive = ActionClient(self, DriveOnHeading, "drive_on_heading")
        self.back = ActionClient(self, BackUp, "backup")
        self.spin = ActionClient(self, Spin, "spin")
        self.tool = {job: ActionClient(self, ToolTask, "/excavator/" + job) for job in ("dig", "dump")}

    # ---- helpers
    def state(self, name):
        self.get_logger().info("mission: " + name)
        self.state_pub.publish(String(data=name))

    def wait(self, condition, timeout, what):
        end = self.get_clock().now() + Duration(seconds=timeout)
        while not condition():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now() > end:
                raise MissionFailed("timeout: " + what)

    def pause(self, seconds):
        end = self.get_clock().now() + Duration(seconds=seconds)
        while self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def pose(self):
        t = self.buffer.lookup_transform("map", "base_footprint", Time()).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def localised(self):
        try:
            t = self.buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return False
        return (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds < 0.5e9

    def call(self, client, goal, timeout, what):
        """Run an action to its end; the result, or None if it did not succeed."""
        sent = client.send_goal_async(goal)
        self.wait(sent.done, 10, what + " accepted")
        handle = sent.result()
        if not handle.accepted:
            return None
        done = handle.get_result_async()
        try:
            self.wait(done.done, timeout, what)
        except MissionFailed:
            cancel = handle.cancel_goal_async()
            self.wait(cancel.done, 10, "cancel")
            self.wait(done.done, 10, "cancelled " + what)
        r = done.result()
        return r.result if r.status == GoalStatus.STATUS_SUCCEEDED else None

    def answer(self, client, request):
        f = client.call_async(request)
        self.wait(f.done, 10, client.srv_name)
        return f.result()

    # ---- steps
    def turn(self, yaw):
        """Turn on the spot to a heading in the map."""
        for _ in range(self.attempts):
            error = wrap(yaw - self.pose()[2])
            if abs(error) < math.radians(4):
                return True
            goal = Spin.Goal(target_yaw=error, time_allowance=Duration(seconds=40).to_msg())
            if self.call(self.spin, goal, 60, "spin") is None:
                return False
            self.pause(0.7)
        return abs(wrap(yaw - self.pose()[2])) < math.radians(8)

    def go(self, x, y, yaw, acceptable):
        """Drive to a point, then turn. The point is only met roughly, because turning shifts the rover;
        acceptable() tells whether the place will still do."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.w = 1.0              # ignored, see config/nav2_params.yaml
        for n in range(self.attempts):
            self.get_logger().info("goal (%.2f, %.2f, %.0f deg), attempt %d" % (x, y, math.degrees(yaw), n + 1))
            if self.call(self.nav, goal, 240, "navigate_to_pose") and self.turn(yaw) and acceptable():
                self.get_logger().info("arrived at (%.2f, %.2f, %.2f rad)" % self.pose())
                return
            self.pause(2)
        raise MissionFailed("could not reach (%.2f, %.2f)" % (x, y))

    def straight(self, distance, speed=0.1):
        """Along the current heading; negative = backwards. Nav2 stops it before a collision."""
        client, kind = (self.drive, DriveOnHeading) if distance > 0 else (self.back, BackUp)
        goal = kind.Goal()
        goal.target.x = abs(distance) if distance > 0 else -abs(distance)
        goal.speed = speed
        goal.time_allowance = Duration(seconds=abs(distance) / speed * 2 + 5).to_msg()
        return self.call(client, goal, abs(distance) / speed * 2 + 15, "straight") is not None

    def leave_start(self, x, y):
        """Straight out of the start zone if the first goal lies ahead. Following a path that bends
        right away would turn the rover on the spot next to the wall."""
        px, py, yaw = self.pose()
        if abs(wrap(math.atan2(y - py, x - px) - yaw)) > math.radians(45):
            return
        z = self.map["start"]["zone"]
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        self.straight(c * (z[2] - z[0]) / 2 + s * (z[3] - z[1]) / 2 + FRONT + 0.1, speed=0.2)
        self.pause(0.5)

    def use_tool(self, job):
        self.pause(0.5)
        self.state(job.upper())
        r = self.call(self.tool[job], ToolTask.Goal(), 600, job)
        if not (r and r.success):
            raise MissionFailed(job + " failed")
        self.get_logger().info("%s: %s" % (job, r.message))
        self.state(job.upper() + "_DONE")

    # ---- goals
    def dig_spot(self):
        """Middle of the largest free circle inside the RAZ and outside the start zone."""
        raz, start = self.map["zones"]["raz"], self.map["start"]["zone"]
        X, Y = np.meshgrid(np.arange(raz[0], raz[2], 0.05), np.arange(raz[1], raz[3], 0.05))
        free = np.minimum.reduce([X - raz[0], raz[2] - X, Y - raz[1], raz[3] - Y])
        free = np.minimum(free, np.hypot(np.maximum.reduce([start[0] - X, X - start[2], 0 * X]),
                                         np.maximum.reduce([start[1] - Y, Y - start[3], 0 * Y])))
        g = self.grid
        cells = np.array(g.data).reshape(g.info.height, g.info.width)
        rows, cols = np.nonzero(cells > 50)
        ox = (cols + 0.5) * g.info.resolution + g.info.origin.position.x
        oy = (rows + 0.5) * g.info.resolution + g.info.origin.position.y
        inside = (ox > raz[0]) & (ox < raz[2]) & (oy > raz[1]) & (oy < raz[3])
        for x, y in zip(ox[inside], oy[inside]):
            free = np.minimum(free, np.hypot(X - x, Y - y))
        k = np.unravel_index(np.argmax(free), free.shape)
        self.get_logger().info("dig spot (%.2f, %.2f), free radius %.2f m" % (X[k], Y[k], free[k]))
        return float(X[k]), float(Y[k])

    def in_raz(self):
        """The whole rover is in the RAZ, at least 10 cm away from the OZ."""
        return footprint(*self.pose())[:, 0].max() < self.map["zones"]["raz"][2] - 0.10

    def bcz_side(self):
        """Edge of the BCZ to dump over: (heading towards it, centre of the edge, half its length)."""
        b, z = self.map["zones"]["bcz"], self.map["zones"]["bcz_side"]
        cx, cy = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
        hx, hy = (b[2] - b[0]) / 2, (b[3] - b[1]) / 2
        sides = [(b[0] - z[0], 0.0, (b[0], cy), hy), (z[2] - b[2], math.pi, (b[2], cy), hy),
                 (b[1] - z[1], math.pi / 2, (cx, b[1]), hx), (z[3] - b[3], -math.pi / 2, (cx, b[3]), hx)]
        return max(sides)[1:]

    def dump(self):
        yaw, (ex, ey), half = self.bcz_side()
        ux, uy = math.cos(yaw), math.sin(yaw)
        stand = FRONT + self.gap + self.approach
        front_gap = lambda: (lambda p: (ex - p[0]) * ux + (ey - p[1]) * uy - FRONT)(self.pose())
        sideways = lambda: (lambda p: abs((p[1] - ey) * ux - (p[0] - ex) * uy))(self.pose())
        for _ in range(self.attempts):
            self.state("TO_BCZ")
            self.go(ex - stand * ux, ey - stand * uy, yaw, lambda: sideways() < half - 0.15)
            self.pause(1)
            self.straight(front_gap() - self.gap)
            self.pause(1)
            gap = front_gap()
            self.get_logger().info("front of the rover %.2f m from the BCZ" % gap)
            if gap < self.gap + 0.12:
                self.use_tool("dump")
                return
            self.straight(-self.approach)
        raise MissionFailed("could not get close to the BCZ")

    def run(self):
        self.state("WAITING")
        self.wait(lambda: self.localised() and self.grid is not None, 120, "localisation and obstacle map")
        for c in (self.nav, self.drive, self.back, self.spin, *self.tool.values()):
            self.wait(c.server_is_ready, 120, "action servers")
        nav2 = self.create_client(GetState, "bt_navigator/get_state")     # the last one to become active
        self.wait(nav2.service_is_ready, 120, "bt_navigator")
        active = lambda: self.answer(nav2, GetState.Request()).current_state.label == "active"
        self.wait(active, 120, "Nav2 active")
        self.pause(3)
        zones = self.map["zones"]
        s = self.map["start"]["zone"]
        starts_in_raz = (s[0] + s[2]) / 2 < zones["raz"][2]
        away = math.pi                                  # heading in the RAZ when coming from the OZ
        self.state("START")
        self.state("TO_RAZ")
        self.leave_start(*self.dig_spot())
        self.go(*self.dig_spot(), 0.0 if starts_in_raz else away, self.in_raz)
        self.use_tool("dig")
        self.dump()
        if starts_in_raz:
            self.state("BACK_TO_RAZ")
            self.straight(-self.approach)               # room to turn next to the sticks
            self.go(*self.dig_spot(), away, self.in_raz)
            self.pause(1)
        self.state("DONE")


def main():
    rclpy.init()
    node = Mission()
    try:
        try:
            node.run()
        except MissionFailed as e:
            node.state("FAILED: %s" % e)
        rclpy.spin(node)                                # keep the last state available
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:     # Ctrl-C while waiting
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
