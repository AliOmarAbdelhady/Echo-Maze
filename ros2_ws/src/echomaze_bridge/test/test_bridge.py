"""
test_bridge.py
~~~~~~~~~~~~~~
Unit tests for EchoMaze TCP bridge:
- Handshake & Heartbeat
- Telemetry & Range/IMU decoding
- Primitive execution request & response
"""

import socket
import threading
import time
import pytest

from echomaze_proto.codec import encode_frame, decode_frame
from echomaze_proto.constants import MsgId, PrimitiveType, RobotState
from echomaze_proto.messages import (
    HelloMsg,
    HelloAckMsg,
    HeartbeatMsg,
    TelemetryMsg,
    CellObsMsg,
    PrimitiveDoneMsg,
)
from echomaze_bridge.tcp_client import EchoMazeTcpClient


class MockRobotServer:
    def __init__(self, port: int = 5999, hello_ack: HelloAckMsg | None = None):
        self.port = port
        self.hello_ack = hello_ack or HelloAckMsg()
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
                        # Send HELLO_ACK
                        self.send(self.hello_ack)
                    elif msg_id == MsgId.CMD_PRIMITIVE:
                        # Send PRIMITIVE_DONE
                        done = PrimitiveDoneMsg(request_id=msg.request_id, primitive_type=msg.primitive_type, ticks_traveled=100)
                        self.send(done)
        except Exception:
            pass

    def send(self, msg):
        if self.client_sock:
            raw = encode_frame(msg, seq=0)
            self.client_sock.sendall(raw)

    def close(self):
        self.running = False
        if self.client_sock:
            self.client_sock.close()
        self.server_sock.close()


def test_tcp_client_lifecycle_and_primitives():
    server = MockRobotServer(port=5899)
    try:
        telemetry_received = []
        cell_obs_received = []

        client = EchoMazeTcpClient(
            host="127.0.0.1",
            port=5899,
            min_backoff_s=0.2,
            max_backoff_s=0.5,
            heartbeat_hz=20.0,
            on_telemetry=lambda t: telemetry_received.append(t),
            on_cell_obs=lambda c: cell_obs_received.append(c),
        )
        client.start()

        # Wait for connection
        for _ in range(20):
            if client.is_connected:
                break
            time.sleep(0.1)
        assert client.is_connected
        hello = next(msg for msg in server.received_msgs if isinstance(msg, HelloMsg))
        assert (hello.client_version_major, hello.client_version_minor) == (2, 2)

        # Send a telemetry frame from server
        telem = TelemetryMsg(
            t_ms=1000,
            gyro_z=150,
            yaw=4500,
            accel_x=10,
            accel_y=20,
            front_range_mm=350,
            left_ir=200,
            right_ir=180,
            state=RobotState.ARMED,
            battery_mv=7600,
        )
        server.send(telem)

        # Send cell observation from server
        obs = CellObsMsg(cell_x=0, cell_y=1, heading=1, walls=0b101)
        server.send(obs)

        time.sleep(0.2)
        assert len(telemetry_received) >= 1
        assert telemetry_received[-1].front_range_mm == 350
        assert len(cell_obs_received) >= 1
        assert cell_obs_received[-1].walls == 0b101
        assert cell_obs_received[-1].heading == 1  # ARM-relative CCW index passes through unchanged

        # Test execute primitive sync
        res = client.execute_primitive_sync(request_id=42, primitive_type=PrimitiveType.FWD_CELL, param=1, timeout=2.0)
        assert res["success"] is True
        assert res["ticks_traveled"] == 100

        client.stop()
    finally:
        server.close()


@pytest.mark.parametrize(("fw_major", "fw_minor", "port"), [(2, 1, 5897), (1, 2, 5898)])
def test_tcp_client_rejects_firmware_without_v22_heading_contract(fw_major, fw_minor, port):
    server = MockRobotServer(
        port=port,
        hello_ack=HelloAckMsg(fw_version_major=fw_major, fw_version_minor=fw_minor),
    )
    client = EchoMazeTcpClient(host="127.0.0.1", port=port, min_backoff_s=0.5, max_backoff_s=0.5)
    client.start()
    try:
        deadline = time.time() + 3
        while client.protocol_error is None and time.time() < deadline:
            time.sleep(0.05)
        assert client.is_connected is False
        assert client.protocol_error is not None
        assert "CELL_OBS ARM-relative heading requires protocol 2.2 or newer" in client.protocol_error
        assert client.send_arm() is False
        hello = next(msg for msg in server.received_msgs if isinstance(msg, HelloMsg))
        assert (hello.client_version_major, hello.client_version_minor) == (2, 2)
    finally:
        client.stop()
        server.close()
