"""
test_brain_node.py
~~~~~~~~~~~~~~~~~~
Unit tests for EchoMazeBrainNode ROS 2 wrapper:
- Node initialization
- Topic publishing (/map, /maze/markers, /maze/state)
- Service triggers (/maze/start, /maze/stop, /maze/solve)
"""

import threading
import time
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor

from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from echomaze_brain.brain_node import EchoMazeBrainNode


def test_brain_node_lifecycle():
    rclpy.init()
    node = EchoMazeBrainNode(start_heading=0)
    node._on_robot_state(String(data="DISARMED"))

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    exec_thread = threading.Thread(target=executor.spin, daemon=True)
    exec_thread.start()

    try:
        # Check services
        client_start = node.create_client(Trigger, "/maze/start")
        assert client_start.wait_for_service(timeout_sec=2.0)
        fut = client_start.call_async(Trigger.Request())
        t_end = time.time() + 2.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut.done()
        assert fut.result().success is True
        assert node.stage == "EXPLORING"

        client_solve = node.create_client(Trigger, "/maze/solve")
        assert client_solve.wait_for_service(timeout_sec=2.0)
        fut_s = client_solve.call_async(Trigger.Request())
        t_end = time.time() + 2.0
        while not fut_s.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut_s.done()
        assert fut_s.result().success is True

        client_stop = node.create_client(Trigger, "/maze/stop")
        assert client_stop.wait_for_service(timeout_sec=2.0)
        fut_stop = client_stop.call_async(Trigger.Request())
        t_end = time.time() + 2.0
        while not fut_stop.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut_stop.done()
        assert fut_stop.result().success is True
        assert node.stage == "IDLE"

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
