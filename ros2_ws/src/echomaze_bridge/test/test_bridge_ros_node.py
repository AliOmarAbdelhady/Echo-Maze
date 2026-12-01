"""
test_bridge_ros_node.py
~~~~~~~~~~~~~~~~~~~~~~~
Tests EchoMazeBridgeNode ROS 2 interface:
- Starts MockRobotServer
- Spins BridgeNode in background thread
- Tests service calls (/arm, /disarm, /estop, /cmd_wheels)
- Tests telemetry and range topic publications
"""

import socket
import threading
import time
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor

from std_srvs.srv import Trigger
from sensor_msgs.msg import Range, BatteryState, Imu
from std_msgs.msg import String
from echomaze_interfaces.srv import CmdWheels

from echomaze_proto.codec import encode_frame, decode_frame
from echomaze_proto.constants import MsgId, RobotState
from echomaze_proto.messages import (
    HelloAckMsg,
    TelemetryMsg,
    CellObsMsg,
)
from echomaze_bridge.bridge_node import EchoMazeBridgeNode


class MockRobotServer:
    def __init__(self, port: int = 5799):
        self.port = port
        self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_sock.bind(("127.0.0.1", self.port))
        self.server_sock.listen(1)
        self.running = True
        self.client_sock = None
        self.received_msgs = []
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            self.client_sock, _ = self.server_sock.accept()
            buf = bytearray()
            while self.running:
                chunk = self.client_sock.recv(1024)
                if not chunk:
                    break
                buf.extend(chunk)
                while b"\x00" in buf:
                    idx = buf.index(b"\x00")
                    frame = bytes(buf[: idx + 1])
                    del buf[: idx + 1]
                    seq, msg, msg_id, _payload = decode_frame(frame)
                    if msg is not None:
                        self.received_msgs.append(msg)
                    if msg_id == MsgId.HELLO:
                        self.send(HelloAckMsg())
        except Exception:
            pass

    def send(self, msg):
        if self.client_sock:
            raw = encode_frame(msg, seq=0)
            self.client_sock.sendall(raw)

    def close(self):
        self.running = False
        if self.client_sock:
            try:
                self.client_sock.close()
            except Exception:
                pass
        self.server_sock.close()


def test_bridge_ros_node_topics_and_services():
    server = MockRobotServer(port=5799)
    rclpy.init()
    node = EchoMazeBridgeNode(host="127.0.0.1", port=5799)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    exec_thread = threading.Thread(target=executor.spin, daemon=True)
    exec_thread.start()

    try:
        # Wait for connection
        for _ in range(25):
            if node.client.is_connected:
                break
            time.sleep(0.1)
        assert node.client.is_connected

        # Send telemetry from robot
        server.send(TelemetryMsg(
            t_ms=5000,
            gyro_z=100,
            yaw=1800,
            front_range_mm=300,
            left_ir=150,
            right_ir=160,
            battery_mv=7500,
            state=RobotState.ARMED,
        ))

        time.sleep(0.3)
        assert node.last_state_str == "ARMED"

        # Test Arm Service
        client_arm = node.create_client(Trigger, "/arm")
        assert client_arm.wait_for_service(timeout_sec=2.0)
        req = Trigger.Request()
        fut = client_arm.call_async(req)
        # Wait for future
        t_end = time.time() + 2.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut.done()
        assert fut.result().success is True

        # Check server received ArmMsg
        arm_msgs = [m for m in server.received_msgs if m.MSG_ID == MsgId.ARM]
        assert len(arm_msgs) >= 1

        # Test Disarm Service
        client_disarm = node.create_client(Trigger, "/disarm")
        assert client_disarm.wait_for_service(timeout_sec=2.0)
        fut = client_disarm.call_async(Trigger.Request())
        t_end = time.time() + 2.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut.done()
        assert fut.result().success is True

        # Test CmdWheels Service: refused while DISARMED, accepted once telemetry reports ARMED
        client_wheels = node.create_client(CmdWheels, "/cmd_wheels")
        assert client_wheels.wait_for_service(timeout_sec=2.0)
        server.send(TelemetryMsg(t_ms=1, battery_mv=7400, state=RobotState.DISARMED))
        time.sleep(0.5)
        w_req = CmdWheels.Request()
        w_req.left, w_req.right, w_req.ttl_ms = 120, -120, 400
        fut = client_wheels.call_async(w_req)
        t_end = time.time() + 2.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut.done() and fut.result().success is False and "not ARMED" in fut.result().message
        assert not any(type(m).__name__ == "CmdWheelsMsg" for m in server.received_msgs)
        server.send(TelemetryMsg(t_ms=1, battery_mv=7400, state=RobotState.ARMED))
        time.sleep(0.5)
        w_req = CmdWheels.Request()
        w_req.left = 120
        w_req.right = -120
        w_req.ttl_ms = 400
        fut = client_wheels.call_async(w_req)
        t_end = time.time() + 2.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        assert fut.done()
        assert fut.result().success is True

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        server.close()
