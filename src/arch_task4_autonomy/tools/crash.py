#!/usr/bin/env python3
"""Control for the referee: without the autonomy, drive straight ahead from the start zone of
start_bcz until the rover hits the rocks. The referee must report contacts and fail the run."""
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("crash_test")
cmd = node.create_publisher(Twist, "/cmd_vel", 5)
state = node.create_publisher(String, "/mission/state", QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
ready = []
node.create_subscription(Odometry, "/Odometry", ready.append, 5)     # FAST-LIO runs, so the rover stands
while not ready:
    rclpy.spin_once(node, timeout_sec=0.5)
state.publish(String(data="START"))
end = time.monotonic() + 15
while time.monotonic() < end:
    m = Twist()
    m.linear.x = 0.5
    cmd.publish(m)
    time.sleep(0.05)
cmd.publish(Twist())
state.publish(String(data="DONE"))
time.sleep(5)
