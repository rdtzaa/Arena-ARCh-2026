#!/usr/bin/env python3
"""Configures and activates the Nav2 servers, in order, and exits.

Replaces nav2_lifecycle_manager, which sends each request once and waits for the answer forever.
While many nodes start at the same time the answer can get lost ("failed to send response to
/behavior_server/change_state"), and then Nav2 never becomes active. Here every request has a
timeout, and the state of the server decides what to do next.
"""
import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

NEXT = {"unconfigured": Transition.TRANSITION_CONFIGURE, "inactive": Transition.TRANSITION_ACTIVATE}


class Startup(Node):
    def __init__(self):
        super().__init__("nav2_startup")
        self.servers = self.declare_parameter("node_names", [""]).value

    def call(self, client, request, timeout):
        """The answer, or None. Times are wall-clock: they are about the network, not the simulation."""
        if not client.wait_for_service(timeout_sec=2.0):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
        return future.result() if future.done() else None

    def bring_up(self, name, target):
        get = self.create_client(GetState, name + "/get_state")
        change = self.create_client(ChangeState, name + "/change_state")
        lost = 0
        while rclpy.ok():
            answer = self.call(get, GetState.Request(), 2.0)
            state = answer.current_state.label if answer else None
            if state == target or state == "active":
                return
            if state in NEXT:
                request = ChangeState.Request()
                request.transition.id = NEXT[state]
                # activating a costmap waits for the first pose, which can take a while
                if self.call(change, request, 5.0) is None:
                    lost += 1
                    self.get_logger().info("%s: no answer yet in state %s (%d), checking its state again" % (name, state, lost))


def main():
    rclpy.init()
    node = Startup()
    try:
        for target in ("inactive", "active"):
            for name in node.servers:
                node.bring_up(name, target)
        node.get_logger().info("Nav2 is active")
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
