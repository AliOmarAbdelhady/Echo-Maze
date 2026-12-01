#!/usr/bin/env python3
"""Stream Gazebo ground-truth forward velocity as monotonic-time JSON lines."""
import json
import time

import rclpy
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    node = rclpy.create_node("echomaze_e2e_odom_watch")
    node.create_subscription(Odometry, "/odom", lambda msg: print(json.dumps({
        "t": time.monotonic(), "vx": msg.twist.twist.linear.x,
    }), flush=True), 10)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
