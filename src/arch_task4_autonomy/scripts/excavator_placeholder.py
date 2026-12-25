#!/usr/bin/env python3
"""Stand-in for the excavation tool: /excavator/dig and /excavator/dump only wait.

The rover has no tool yet and the simulated regolith is rigid. A real tool driver replaces this
node by serving the same two arch_task4_autonomy/action/ToolTask actions; the mission stays as it is.
"""
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from arch_task4_autonomy.action import ToolTask


class Placeholder(Node):
    def __init__(self):
        super().__init__("excavator_placeholder")
        self.duration = self.declare_parameter("duration", 10.0).value     # s, simulated
        group = ReentrantCallbackGroup()
        self.servers = [ActionServer(self, ToolTask, "/excavator/" + job, self.run, callback_group=group)
                        for job in ("dig", "dump")]

    def run(self, goal):
        clock, start = self.get_clock(), self.get_clock().now()
        done = 0.0
        while done < self.duration:
            clock.sleep_until(clock.now() + rclpy.duration.Duration(seconds=0.5))
            done = (clock.now() - start).nanoseconds * 1e-9
            goal.publish_feedback(ToolTask.Feedback(progress=min(1.0, done / self.duration)))
        goal.succeed()
        return ToolTask.Result(success=True, placeholder=True,
                               message="PLACEHOLDER: waited %.0f s, no regolith was moved" % self.duration)


def main():
    rclpy.init()
    try:
        rclpy.spin(Placeholder(), MultiThreadedExecutor())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:     # Ctrl-C while waiting
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
