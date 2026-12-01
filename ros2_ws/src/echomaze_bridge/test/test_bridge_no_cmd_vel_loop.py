"""Regression: the bridge must not turn /cmd_vel (the sim adapter's Gazebo output) back into CMD_WHEELS."""
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
import threading

from echomaze_proto.constants import RobotState
from echomaze_proto.messages import TelemetryMsg
from echomaze_bridge.bridge_node import EchoMazeBridgeNode
from test_bridge_ros_node import MockRobotServer


@pytest.mark.parametrize("armed", [False, True])
def test_cmd_vel_never_becomes_cmd_wheels(armed):
    server = MockRobotServer(port=5794)
    rclpy.init()
    node = EchoMazeBridgeNode(host="127.0.0.1", port=5794)
    pub_node = rclpy.create_node("fake_adapter")
    pub = pub_node.create_publisher(Twist, "/cmd_vel", 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(pub_node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        for _ in range(50):
            if node.client.is_connected:
                break
            time.sleep(0.1)
        assert node.client.is_connected
        if armed:
            server.send(TelemetryMsg(t_ms=1, battery_mv=7400, state=RobotState.ARMED))
        time.sleep(0.5)
        for _ in range(20):
            t = Twist()
            t.linear.x = 0.3
            pub.publish(t)
            time.sleep(0.02)
        time.sleep(0.5)
        wheels = [m for m in server.received_msgs if type(m).__name__ == "CmdWheelsMsg"]
        assert wheels == [], f"/cmd_vel leaked into {len(wheels)} CMD_WHEELS frames"
        assert not hasattr(node, "_handle_cmd_vel")
    finally:
        ex.shutdown()
        node.destroy_node()
        pub_node.destroy_node()
        rclpy.shutdown()
        server.running = False
        server.server_sock.close()
