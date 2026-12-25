#!/usr/bin/env python3
"""Velocity of the rover from the TF odom -> base_footprint, as nav_msgs/Odometry on /odom_nav.

Taken from robot_nav (rover_base): the twist in FAST-LIO's /Odometry is always zero, but the
Nav2 controller needs the velocity.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from task4_common import wrap, yaw_of


class OdomTwistNode(Node):
    def __init__(self):
        super().__init__("odom_twist_node")
        self.alpha = self.declare_parameter("alpha", 0.5).value     # 0..1, smaller is smoother
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(Odometry, "/odom_nav", 10)
        self.last = None            # (stamp in ns, x, y, yaw)
        self.last_new = None
        self.vx = self.wz = 0.0
        self.create_timer(1.0 / 30.0, self.tick)

    def tick(self):
        try:
            t = self.buffer.lookup_transform("odom", "base_footprint", Time())
        except TransformException:
            return
        now = self.get_clock().now()
        stamp = Time.from_msg(t.header.stamp).nanoseconds
        p, yaw = t.transform.translation, yaw_of(t.transform.rotation)
        if self.last is None:
            self.last, self.last_new = (stamp, p.x, p.y, yaw), now.nanoseconds
            return
        dt = (stamp - self.last[0]) * 1e-9
        if dt > 1e-3:
            dx, dy = p.x - self.last[1], p.y - self.last[2]
            vx = (math.cos(yaw) * dx + math.sin(yaw) * dy) / dt
            wz = wrap(yaw - self.last[3]) / dt
            if dt > 0.5:            # data came late: start again
                vx = wz = 0.0
            self.vx += self.alpha * (vx - self.vx)
            self.wz += self.alpha * (wz - self.wz)
            self.last, self.last_new = (stamp, p.x, p.y, yaw), now.nanoseconds
        elif (now.nanoseconds - self.last_new) * 1e-9 > 0.3:
            self.vx = self.wz = 0.0

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_footprint"
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = p.x, p.y, p.z
        msg.pose.pose.orientation = t.transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.vx, self.wz
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(OdomTwistNode())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:     # Ctrl-C while waiting
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
