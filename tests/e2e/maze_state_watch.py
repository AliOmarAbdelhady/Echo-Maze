#!/usr/bin/env python3
"""Stream brain `/maze/state` JSON events for transition assertions."""
import rclpy
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("echomaze_e2e_maze_state_watch")
    node.create_subscription(String, "/maze/state", lambda msg: print(msg.data, flush=True), 10)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
