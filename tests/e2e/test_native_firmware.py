"""Gazebo-independent E2E tests for the real native_sim firmware and SIM_HAL."""
from __future__ import annotations

import socket
import shutil
import struct
import subprocess
import sys
import threading
import time
import queue
from collections import deque
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "protocol"))
from echomaze_proto import (  # noqa: E402
    ArmMsg, CmdWheelsMsg, EstopMsg, FaultFlag, HeartbeatMsg, HelloMsg,
    MsgId, RobotState, StreamParser, TelemetryMsg, decode_frame, encode_frame,
)

from conftest import scenario_timeout  # noqa: E402


def free_port(kind: int) -> int:
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class NativeRig:
    def __init__(self):
        self.tcp_port, self.udp_port = free_port(socket.SOCK_STREAM), free_port(socket.SOCK_DGRAM)
        self.firmware = ROOT / "firmware_esp32/.pio/build/native_sim/program"
        if not self.firmware.exists():
            pio = shutil.which("pio")
            if not pio:
                raise RuntimeError(f"native_sim binary missing at {self.firmware}; run `pio run -e native_sim` from firmware_esp32")
            built = subprocess.run([pio, "run", "-e", "native_sim"], cwd=ROOT / "firmware_esp32", text=True,
                                   capture_output=True, timeout=180)
            assert built.returncode == 0, built.stdout + built.stderr
        self.proc = subprocess.Popen([str(self.firmware), str(self.tcp_port), str(self.udp_port)], cwd=ROOT,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        self.sensor = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sensor.bind(("127.0.0.1", 0))
        self.sensor.setblocking(False)
        self.battery_mv = 7400
        self.front_mm = 350
        self.left_mm = 400
        self.right_mm = 400
        self.sensor_stop = threading.Event()
        self.sensor_thread = threading.Thread(target=self._send_sensors, daemon=True)
        self.sensor_thread.start()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(0.1)
        deadline = time.monotonic() + 5
        while True:
            try:
                self.sock.connect(("127.0.0.1", self.tcp_port))
                break
            except OSError:
                if time.monotonic() >= deadline:
                    self.close()
                    raise AssertionError("native_sim TCP server did not become ready")
                time.sleep(0.05)
        self.parser = StreamParser()
        self.frames = deque()
        self.heartbeat_enabled = True
        self.heartbeat_stop = threading.Event()
        self.send_lock = threading.Lock()
        self.seq = 0
        self.last_heartbeat_at = 0.0
        self.output_stop = threading.Event()
        self.outputs = queue.Queue(maxsize=128)
        self.output_thread = threading.Thread(target=self._capture_outputs, daemon=True)
        self.output_thread.start()
        self.heartbeat_thread = threading.Thread(target=self._send_heartbeats, daemon=True)
        self.heartbeat_thread.start()
        self.send(HelloMsg())
        self.wait_message(MsgId.HELLO_ACK)

    def _send_sensors(self):
        while not self.sensor_stop.is_set():
            packet = struct.pack("<hhhhhHii", self.front_mm, self.left_mm, self.right_mm, 0, 0,
                                 self.battery_mv, 0, 0)
            try:
                self.sensor.sendto(packet, ("127.0.0.1", self.udp_port))
            except OSError:
                break
            self.sensor_stop.wait(0.01)

    def _send_heartbeats(self):
        while not self.heartbeat_stop.is_set():
            if self.heartbeat_enabled:
                try:
                    self.send(HeartbeatMsg(t_ms=int(time.monotonic() * 1000)))
                except OSError:
                    return
            self.heartbeat_stop.wait(0.08)

    def _capture_outputs(self):
        while not self.output_stop.is_set():
            try:
                data, _ = self.sensor.recvfrom(16)
            except BlockingIOError:
                self.output_stop.wait(0.002)
                continue
            if len(data) in (4, 5):
                output = (time.monotonic(), struct.unpack("<hh", data[:4]))
                try:
                    self.outputs.put_nowait(output)
                except queue.Full:
                    try:
                        self.outputs.get_nowait()
                    except queue.Empty:
                        pass
                    self.outputs.put_nowait(output)

    def send(self, msg):
        with self.send_lock:
            self.seq = (self.seq + 1) & 0xFFFF
            self.sock.sendall(encode_frame(msg, self.seq))
            if isinstance(msg, HeartbeatMsg):
                self.last_heartbeat_at = time.monotonic()

    def stop_heartbeats(self) -> float:
        self.heartbeat_enabled = False
        self.heartbeat_stop.set()
        self.heartbeat_thread.join(timeout=1)
        assert not self.heartbeat_thread.is_alive(), "heartbeat sender failed to stop"
        return self.last_heartbeat_at

    def wait_message(self, msg_id, predicate=lambda _m: True, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            while self.frames:
                mid, message = self.frames.popleft()
                if mid == msg_id and predicate(message):
                    return message
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                continue
            if not data:
                raise AssertionError("native_sim TCP connection closed unexpectedly")
            for raw in self.parser.feed(data):
                _, message, mid, _ = decode_frame(raw)
                self.frames.append((mid, message))
        raise AssertionError(f"timed out waiting for firmware message 0x{int(msg_id):02X}")

    def telemetry(self, predicate, timeout=3):
        return self.wait_message(MsgId.TELEMETRY, predicate, timeout)

    def close(self):
        self.heartbeat_stop.set()
        self.sensor_stop.set()
        self.output_stop.set()
        if hasattr(self, "heartbeat_thread"):
            self.heartbeat_thread.join(timeout=0.5)
        if hasattr(self, "sensor_thread"):
            self.sensor_thread.join(timeout=0.5)
        if hasattr(self, "output_thread"):
            self.output_thread.join(timeout=0.5)
        for sock_name in ("sock", "sensor"):
            sock = getattr(self, sock_name, None)
            if sock:
                sock.close()
        if getattr(self, "proc", None) and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()


@pytest.fixture
def native():
    rig = NativeRig()
    try:
        yield rig
    finally:
        rig.close()


@scenario_timeout(20)
def test_native_sim_handshake_motion_and_350ms_watchdog(native):
    native.send(ArmMsg(session_id=0xE2E1))
    native.telemetry(lambda t: t.state == RobotState.ARMED)
    native.send(CmdWheelsMsg(left=180, right=180, ttl_ms=1000))

    # Motor output datagrams are the firmware-to-plant boundary signal.
    output = None
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        try:
            _, output = native.outputs.get(timeout=0.05)
        except queue.Empty:
            time.sleep(0.01)
            continue
        if output != (0, 0):
            break
    assert output is not None and output[0] > 0 and output[1] > 0, f"firmware emitted no forward PWM: {output}"

    last_heartbeat = native.stop_heartbeats()
    deadline = last_heartbeat + 0.35
    stopped_at = None
    while time.monotonic() <= deadline:
        try:
            timestamp, output = native.outputs.get(timeout=0.03)
        except queue.Empty:
            continue
        if output == (0, 0) and timestamp >= last_heartbeat:
            stopped_at = timestamp
            break
    assert stopped_at is not None, "motor PWM datagrams did not become zero within 350 ms of the last heartbeat"
    assert stopped_at - last_heartbeat <= 0.35
    fault = native.telemetry(lambda t: t.state == RobotState.FAULT_LINK, timeout=0.8)
    assert fault.fault_flags & FaultFlag.LINK_TIMEOUT


@scenario_timeout(20)
def test_native_sim_battery_sag_disarms_and_estop_latches(native):
    native.send(ArmMsg(session_id=0xB477))
    native.telemetry(lambda t: t.state == RobotState.ARMED)
    native.battery_mv = 6900
    sag = native.telemetry(lambda t: bool(t.fault_flags & FaultFlag.LOW_BATTERY), timeout=2)
    assert sag.state == RobotState.FAULT_SENSOR and sag.battery_mv == 6900

    # A fresh process is not required: disarm, restore voltage, re-arm, then exercise ESTOP.
    native.battery_mv = 7400
    native.telemetry(lambda t: t.battery_mv == 7400, timeout=2)
    native.send(ArmMsg(session_id=0xB478))
    native.telemetry(lambda t: t.state == RobotState.ARMED, timeout=2)
    native.send(EstopMsg(source=0))
    estop = native.telemetry(lambda t: t.state == RobotState.FAULT_ESTOP, timeout=2)
    assert estop.fault_flags == 0


@scenario_timeout(20)
def test_native_sim_sonar_dropout_and_noisy_ranges_are_visible(native):
    nominal = native.telemetry(lambda t: t.front_range_mm == 350)
    assert nominal.left_range_mm == 400 and nominal.right_range_mm == 400
    native.front_mm = -1
    dropout = native.telemetry(lambda t: t.front_range_mm == 0xFFFF, timeout=2)
    assert dropout.front_range_mm == 0xFFFF
    noise_values = (322, 344, 331)
    observed = []
    for value in noise_values:
        native.front_mm = value
        sample = native.telemetry(lambda t, expected=value: t.front_range_mm == expected, timeout=2)
        observed.append(sample.front_range_mm)
    assert len(set(observed)) == len(noise_values) and nominal.front_range_mm not in observed
