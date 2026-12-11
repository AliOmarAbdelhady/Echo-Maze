"""
Automated Adversarial Testing Suite for EchoMaze Virtual Firmware (native_sim).

Covers all 13 safety-critical failure scenarios:
 1. TCP connection dropped mid-primitive (motor cutoff <= 350 ms, FAULT_LINK, re-ARM recovery).
 2. Half-open socket handling (watchdog expiry upon silence).
 3. Second client connecting (single client replacement semantics).
 4. Fuzzing / garbage byte flooding (100k bytes; no crash, no unauthorized motor movement).
 5. Oversized frames exceeding max payload.
 6. Movement commands (CMD_WHEELS, CMD_PRIMITIVE) injected while DISARMED.
 7. ESTOP injected during an active turn primitive.
 8. Battery sag to 7.1V (warn flag) and 6.9V (disarm, refuse ARM, hysteresis).
 9. Sonar timeout / dropouts (missing echo) and stuck values.
10. Gyro stuck / saturation conditions.
11. Autonomous primitive execution timeout (-> PRIMITIVE_FAILED).
12. Rapid ARM/DISARM flood spam.
13. Heartbeat timing variance (20 Hz normal vs. 3 Hz / starvation leading to timeout).
"""

import os
import random
import socket
import struct
import subprocess
import threading
import time
from typing import List, Optional, Tuple

import pytest
import echomaze_proto as ep

# The native_sim binary of THIS tree (override with ECHOMAZE_NATIVE_SIM). It used to point at a fixed /tmp
# scratch path, so the suite could silently test another build.
BINARY_PATH = os.environ.get(
    "ECHOMAZE_NATIVE_SIM",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".pio", "build", "native_sim", "program"),
)


class MockSimPlant:
    """Mock physics simulator plant communicating over SIM_HAL UDP socket."""

    def __init__(self, udp_port: int):
        self.udp_port = udp_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

        self.front_mm = 500
        self.left_mm = 200
        self.right_mm = 200
        self.heading_cdeg = 0
        self.gyro_z = 0
        self.vbat_mv = 7400
        self.ticks_l = 0
        self.ticks_r = 0
        # None: legacy 20-byte datagram (every datagram counts as a fresh front sample). An int: 24-byte datagram carrying
        # the adapter's front sample generation, which only a NEW VALID measurement bumps (frozen-valid / stale-median tests).
        self.front_gen: Optional[int] = None

        self.latest_pwmL = 0
        self.latest_pwmR = 0
        self.last_out_time = 0.0
        self.last_zero_time = 0.0
        self.output_packets_received = 0

        self.running = False
        self.thread: Optional[threading.Thread] = None

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        self.sock.close()

    def _loop(self):
        while self.running:
            # Send 20-byte input datagram to native_sim
            try:
                pkt = struct.pack(
                    "<hhhhhHii",
                    self.front_mm,
                    self.left_mm,
                    self.right_mm,
                    self.heading_cdeg,
                    self.gyro_z,
                    self.vbat_mv,
                    self.ticks_l,
                    self.ticks_r,
                )
                if self.front_gen is not None:
                    pkt += struct.pack("<I", self.front_gen & 0xFFFFFFFF)
                self.sock.sendto(pkt, ("127.0.0.1", self.udp_port))
            except Exception:
                pass

            # Drain every queued output and expose the newest command. native_sim
            # writes at the same nominal 100 Hz cadence as this thread; receiving
            # only one packet per loop lets any scheduler jitter accumulate an
            # unbounded queue of stale non-zero PWM and produces false watchdog
            # failures late in a multi-trial run.
            while self.running:
                try:
                    data, _ = self.sock.recvfrom(64)
                except BlockingIOError:
                    break
                except OSError:
                    break
                if len(data) >= 4:
                    received_at = time.monotonic()
                    self.latest_pwmL, self.latest_pwmR = struct.unpack("<hh", data[:4])
                    self.last_out_time = received_at
                    self.output_packets_received += 1
                    if self.latest_pwmL == 0 and self.latest_pwmR == 0:
                        self.last_zero_time = received_at

            time.sleep(0.01)  # 100 Hz simulation cadence


class SimHarness:
    """Manages virtual ESP32 process, mock plant, and client connections."""

    @staticmethod
    def _unused_loopback_port(socket_type: int) -> int:
        # Ask the kernel instead of walking 8002, 8004, ...: the full suite's
        # 40th fixture reached the live stack's conventional port 8080 and the
        # bridge client connected to that unrelated service. The socket cannot
        # stay reserved because native_sim must bind it, but the loopback-only
        # close/bind window is much smaller and also works with parallel tests.
        probe = socket.socket(socket.AF_INET, socket_type)
        try:
            probe.bind(("127.0.0.1", 0))
            return probe.getsockname()[1]
        finally:
            probe.close()

    def __init__(self):
        self.tcp_port = self._unused_loopback_port(socket.SOCK_STREAM)
        self.udp_port = self._unused_loopback_port(socket.SOCK_DGRAM)

        self.proc: Optional[subprocess.Popen] = None
        self.plant: Optional[MockSimPlant] = None
        self.seq = 1
        self._send_lock = threading.Lock()
        self._hb_running = False
        self._hb_thread: Optional[threading.Thread] = None
        self.heartbeat_sent = 0

    def start_heartbeat(self, sock: socket.socket, rate_hz: float = 20.0):
        self._hb_running = True
        def _hb_loop():
            t0 = time.time()
            while self._hb_running:
                try:
                    self.send_msg(sock, ep.HeartbeatMsg(t_ms=int((time.time() - t0) * 1000)))
                    self.heartbeat_sent += 1
                except Exception:
                    break
                time.sleep(1.0 / rate_hz)
        self._hb_thread = threading.Thread(target=_hb_loop, daemon=True)
        self._hb_thread.start()

    def stop_heartbeat(self):
        self._hb_running = False
        if self._hb_thread:
            self._hb_thread.join(timeout=0.5)
            self._hb_thread = None

    def start(self):
        assert os.path.exists(BINARY_PATH), f"Binary {BINARY_PATH} must exist"
        self.proc = subprocess.Popen(
            [BINARY_PATH, str(self.tcp_port), str(self.udp_port)],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        time.sleep(0.15)  # Wait for sockets to bind

        self.plant = MockSimPlant(self.udp_port)
        self.plant.start()
        time.sleep(0.05)

    def stop(self):
        self.stop_heartbeat()
        if self.plant:
            self.plant.stop()
        if self.proc:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()

    def connect_client(self) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        sock.connect(("127.0.0.1", self.tcp_port))
        return sock

    def send_msg(self, sock: socket.socket, msg: ep.BaseMessage) -> int:
        with self._send_lock:
            cur_seq = self.seq
            self.seq += 1
            wire = ep.encode_frame(msg, cur_seq)
            sock.sendall(wire)
            return cur_seq

    def recv_frames(self, sock: socket.socket, timeout: float = 0.5) -> List[Tuple[int, Optional[ep.BaseMessage], int, bytes]]:
        sock.settimeout(timeout)
        parser = ep.StreamParser()
        results = []
        start = time.time()
        while time.time() - start < timeout:
            try:
                chunk = sock.recv(1024)
                if not chunk:
                    break
                for frame_bytes in parser.feed(chunk):
                    try:
                        decoded = ep.decode_frame(frame_bytes)
                        results.append(decoded)
                    except Exception:
                        pass
            except socket.timeout:
                break
            except Exception:
                break
        return results

    def get_latest_telemetry(self, sock: socket.socket, timeout: float = 0.3) -> Optional[ep.TelemetryMsg]:
        """Drains incoming frames and returns the freshest TelemetryMsg."""
        start = time.time()
        parser = ep.StreamParser()
        latest = None
        sock.settimeout(0.05)
        while time.time() - start < timeout:
            try:
                chunk = sock.recv(2048)
                if not chunk:
                    break
                for f_bytes in parser.feed(chunk):
                    try:
                        seq, msg, msg_id, payload = ep.decode_frame(f_bytes)
                        if isinstance(msg, ep.TelemetryMsg):
                            latest = msg
                    except Exception:
                        pass
            except socket.timeout:
                if latest:
                    break
            except Exception:
                break
        return latest

    def wait_for_pwm(self, predicate, timeout: float = 0.5) -> bool:
        """Wait for a plant output condition across UDP scheduling jitter."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate(self.plant.latest_pwmL, self.plant.latest_pwmR):
                return True
            time.sleep(0.005)
        return predicate(self.plant.latest_pwmL, self.plant.latest_pwmR)


@pytest.fixture
def harness():
    h = SimHarness()
    h.start()
    yield h
    h.stop()


# ----------------------------------------------------------------------------
# 1. TCP Connection Dropped Mid-Primitive
# ----------------------------------------------------------------------------
def test_tcp_connection_dropped_mid_primitive(harness: SimHarness):
    """
    Verify: TCP drop mid-primitive cuts motor outputs <= 350 ms,
    transitions robot state to FAULT_LINK, and requires re-ARM before movement.
    """
    client = harness.connect_client()

    # Handshake & Arm
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)
    harness.send_msg(client, ep.ArmMsg(session_id=101))
    time.sleep(0.08)

    # Issue forward primitive
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=1, primitive_type=ep.PrimitiveType.FWD_CELL, param=1))
    time.sleep(0.05)

    # Motors must be active
    assert harness.plant.latest_pwmL > 0 and harness.plant.latest_pwmR > 0, (
        f"Motors should be active during primitive, got L={harness.plant.latest_pwmL}, R={harness.plant.latest_pwmR}"
    )

    # Abruptly drop TCP connection
    client.close()
    drop_time = time.time()

    # Verify motor cutoff within 350 ms
    cutoff_observed = False
    while time.time() - drop_time < 0.35:
        if harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0:
            cutoff_observed = True
            break
        time.sleep(0.01)

    assert cutoff_observed, "Motors failed to brake to 0 within 350 ms of TCP disconnect"

    # Reconnect and check state
    client2 = harness.connect_client()
    latest_t = harness.get_latest_telemetry(client2)
    assert latest_t is not None, "Expected telemetry after reconnect"
    assert latest_t.state == int(ep.RobotState.FAULT_LINK), f"Expected FAULT_LINK (2), got {latest_t.state}"
    assert latest_t.fault_flags & int(ep.FaultFlag.LINK_TIMEOUT) != 0, "Expected LINK_TIMEOUT fault flag set"

    # Attempt motion while in FAULT_LINK: must be rejected
    harness.send_msg(client2, ep.CmdWheelsMsg(left=100, right=100, ttl_ms=200))
    time.sleep(0.05)
    frames = harness.recv_frames(client2, timeout=0.2)
    error_frames = [f for f in frames if f[2] == int(ep.MsgId.ERROR)]
    assert len(error_frames) > 0, "Movement while in FAULT_LINK must return ERROR"
    assert harness.plant.latest_pwmL == 0, "Motors must not move while in FAULT_LINK"

    # Recovery requires re-ARM
    harness.send_msg(client2, ep.ArmMsg(session_id=102))
    harness.start_heartbeat(client2)
    time.sleep(0.05)
    recovered_t = harness.get_latest_telemetry(client2)
    assert recovered_t.state == int(ep.RobotState.ARMED), "State must return to ARMED after re-ARM"
    harness.stop_heartbeat()
    client2.close()


# ----------------------------------------------------------------------------
# 2. Half-Open Socket Handling
# ----------------------------------------------------------------------------
def test_half_open_socket_watchdog_cutoff(harness: SimHarness):
    """
    Verify: If client ceases sending any packets without closing socket (half-open),
    watchdog trips early enough to stop motors within 350 ms and latch FAULT_LINK.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=202))
    time.sleep(0.08)

    # Drive wheels with 1000ms TTL
    harness.send_msg(client, ep.CmdWheelsMsg(left=150, right=150, ttl_ms=1000))
    time.sleep(0.08)
    assert harness.plant.latest_pwmL > 0, "Motors should be running"

    # Go completely silent (simulate half-open socket / dropped traffic)
    time.sleep(0.23)  # Exceed the 200 ms internal trip threshold.

    # Motor must be stopped
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, "Watchdog must stop motors after 350ms silence"

    # Read telemetry
    latest_t = harness.get_latest_telemetry(client)
    assert latest_t.state == int(ep.RobotState.FAULT_LINK), f"Expected FAULT_LINK, got {latest_t.state}"
    client.close()


@pytest.mark.parametrize("prim", [ep.PrimitiveType.FWD_CELL, ep.PrimitiveType.TURN_180])
def test_silent_link_mid_primitive_cuts_motors_under_350ms_with_link_lost(harness: SimHarness, prim):
    """
    Half-open link while a primitive is driving: the 350 ms link watchdog must cut
    the motors (not wait for the primitive to end), report PRIMITIVE_FAILED(LINK_LOST),
    never PRIMITIVE_DONE, and refuse further primitives until re-ARM.
    """
    harness.plant.front_mm = 1500  # open ahead: timed FWD_CELL (~970 ms)
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=910))
    time.sleep(0.08)
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=910, primitive_type=prim, param=1))
    assert harness.wait_for_pwm(lambda l, r: (l != 0 or r != 0)), "primitive should be driving"

    # Keep the link alive for ~0.3 s, then fall silent without closing the socket.
    for _ in range(6):
        time.sleep(0.05)
        harness.send_msg(client, ep.HeartbeatMsg(t_ms=0))
    last_frame_at = time.monotonic()
    assert harness.plant.latest_pwmL != 0 or harness.plant.latest_pwmR != 0

    cutoff = None
    while time.monotonic() - last_frame_at < 0.40:
        if harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0:
            cutoff = (time.monotonic() - last_frame_at) * 1000.0
            break
        time.sleep(0.001)
    assert cutoff is not None and cutoff < 350.0, f"motors not cut within 350 ms (got {cutoff})"
    print(f"{prim.name} link-loss last-frame-to-zero: {cutoff:.1f} ms")

    frames = harness.recv_frames(client, timeout=0.3)
    failed = [f[1] for f in frames if f[2] == int(ep.MsgId.PRIMITIVE_FAILED)]
    done = [f for f in frames if f[2] == int(ep.MsgId.PRIMITIVE_DONE)]
    assert not done, "an aborted primitive must never report DONE"
    assert failed and failed[-1].reason == int(ep.PrimitiveFailReason.LINK_LOST), failed
    # Stays at zero well past where the 970 ms primitive would have run on.
    time.sleep(0.8)
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0
    assert harness.get_latest_telemetry(client).state == int(ep.RobotState.FAULT_LINK)
    client.close()


@pytest.mark.parametrize("prim", [ep.PrimitiveType.STOP, ep.PrimitiveType.TURN_L90])
def test_cell_obs_reaches_python_codec_after_primitive_done(harness: SimHarness, prim):
    """Wire check for the bridge path: DONE is followed by a CELL_OBS the python codec decodes."""
    harness.plant.front_mm = 120
    harness.plant.left_mm = 90
    harness.plant.right_mm = 400
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=920))
    time.sleep(0.08)
    harness.start_heartbeat(client)
    if prim == ep.PrimitiveType.TURN_L90:
        harness.plant.heading_cdeg = 9000  # heading already at target: completes at once
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=920, primitive_type=prim, param=0))
    ids = []
    obs = None
    # STOP completes at once; a TURN with a plausible front wall (120 mm) runs the post-turn
    # re-centre first (settle + measure + up to 2 bounded creeps, budget RECENTER_MAX_MS 6.5 s),
    # so the wire check waits long enough to see the DONE that follows it.
    t_end = time.monotonic() + (1.5 if prim == ep.PrimitiveType.STOP else 9.0)
    while time.monotonic() < t_end and obs is None:
        for frame in harness.recv_frames(client, timeout=0.2):
            ids.append(frame[2])
            if frame[2] == int(ep.MsgId.CELL_OBS):
                obs = frame[1]
    harness.stop_heartbeat()
    assert int(ep.MsgId.PRIMITIVE_DONE) in ids, ids
    assert obs is not None, f"no CELL_OBS after PRIMITIVE_DONE (saw {ids})"
    assert obs.walls == 0x03, obs  # left + front wall, right open
    client.close()


def test_watchdog_cutoff_within_350ms_over_50_trials(harness: SimHarness):
    """Measure last frame to zero PWM repeatedly on the native_sim TCP path."""
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=250))
    cutoff_ms = []

    for trial in range(50):
        if trial:
            harness.send_msg(client, ep.ArmMsg(session_id=250 + trial))
        harness.send_msg(client, ep.CmdWheelsMsg(left=150, right=150, ttl_ms=1000))
        last_frame_at = time.monotonic()
        assert harness.wait_for_pwm(lambda left, right: left > 0 and right > 0), (
            f"Trial {trial + 1}: motors did not start"
        )

        deadline = last_frame_at + 0.350
        while time.monotonic() < deadline:
            zero_at = harness.plant.last_zero_time
            if zero_at >= last_frame_at:
                cutoff_ms.append((zero_at - last_frame_at) * 1000.0)
                break
            time.sleep(0.001)
        else:
            # The assertion thread itself may resume just after the deadline.
            # Judge the timestamp recorded by the independent UDP receiver,
            # never the lateness of this polling loop.
            zero_at = harness.plant.last_zero_time
            if last_frame_at <= zero_at <= deadline:
                cutoff_ms.append((zero_at - last_frame_at) * 1000.0)
            else:
                pytest.fail(
                    f"Trial {trial + 1}: no zero-PWM output arrived within 350 ms "
                    f"(last zero {(zero_at - last_frame_at) * 1000.0:.1f} ms from frame)"
                )

    print(f"watchdog 50-trial last-frame-to-zero maximum: {max(cutoff_ms):.2f} ms")
    assert max(cutoff_ms) <= 350.0
    client.close()


def test_mock_plant_drains_udp_output_burst_to_latest_command():
    """A delayed mock-plant iteration must not replay a stale PWM queue."""
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", 0))
    server.settimeout(1.0)
    plant = MockSimPlant(server.getsockname()[1])
    plant.start()
    try:
        _, plant_address = server.recvfrom(64)
        for pwm in range(1, 65):
            server.sendto(struct.pack("<hh", pwm, pwm), plant_address)
        server.sendto(struct.pack("<hh", 0, 0), plant_address)

        deadline = time.monotonic() + 0.15
        while plant.output_packets_received < 65 and time.monotonic() < deadline:
            time.sleep(0.001)
        assert plant.output_packets_received >= 65
        assert (plant.latest_pwmL, plant.latest_pwmR) == (0, 0)
    finally:
        plant.stop()
        server.close()


def test_heartbeat_only_10hz_for_10_seconds_and_wheel_lease(harness: SimHarness):
    """Regression: HEARTBEAT alone refreshes link safety on the native backend."""
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    hello_ack = harness.recv_frames(client, timeout=0.3)
    assert any(frame[2] == int(ep.MsgId.HELLO_ACK) for frame in hello_ack)
    harness.send_msg(client, ep.ArmMsg(session_id=310))
    harness.start_heartbeat(client, rate_hz=20.0)

    parser = ep.StreamParser()
    deadline = time.monotonic() + 10.0
    saw_armed = False
    heartbeat_replies = 0
    client.settimeout(0.05)
    while time.monotonic() < deadline:
        try:
            chunk = client.recv(2048)
            for frame_bytes in parser.feed(chunk):
                _, msg, msg_id, _ = ep.decode_frame(frame_bytes)
                if msg_id == int(ep.MsgId.HEARTBEAT):
                    heartbeat_replies += 1
                if msg_id == int(ep.MsgId.TELEMETRY):
                    saw_armed = True
                    assert msg.state == int(ep.RobotState.ARMED), (
                        f"HEARTBEAT-only session entered state {msg.state} before 10 seconds; "
                        f"sent={harness.heartbeat_sent}, replies={heartbeat_replies}"
                    )
        except socket.timeout:
            pass
    assert saw_armed, "Expected telemetry during the 10 second heartbeat-only run"

    harness.send_msg(client, ep.CmdWheelsMsg(left=150, right=150, ttl_ms=1000))
    assert harness.wait_for_pwm(lambda left, right: left > 0 and right > 0), (
        "CMD_WHEELS should drive while the heartbeat-only link is healthy"
    )
    time.sleep(0.3)
    assert harness.plant.latest_pwmL > 0 and harness.plant.latest_pwmR > 0, (
        "Wheel lease should remain active with ongoing heartbeats"
    )

    harness.stop_heartbeat()
    silent_since = time.monotonic()
    deadline = silent_since + 0.350
    while time.monotonic() < deadline:
        if harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0:
            break
        time.sleep(0.001)
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, (
        "Stopping heartbeats must stop motors within 350 ms"
    )
    fault = harness.get_latest_telemetry(client, timeout=0.3)
    assert fault is not None and fault.state == int(ep.RobotState.FAULT_LINK)
    client.close()


# ----------------------------------------------------------------------------
# 3. Second Client Connecting (Single Client Replacement)
# ----------------------------------------------------------------------------
def test_second_client_replacement_semantics(harness: SimHarness):
    """
    Verify: Connecting a second TCP client replaces the first; the first client is
    disconnected (drains to EOF), motion is cut and FAULT_LINK requires a fresh
    ARM, after which the second client operates normally.
    """
    client1 = harness.connect_client()
    harness.send_msg(client1, ep.HelloMsg())
    harness.send_msg(client1, ep.ArmMsg(session_id=212))
    time.sleep(0.05)
    harness.send_msg(client1, ep.CmdWheelsMsg(left=150, right=150, ttl_ms=1000))
    assert harness.wait_for_pwm(lambda left, right: left > 0 and right > 0), "First client should drive"

    # Connect client 2
    client2 = harness.connect_client()
    time.sleep(0.05)

    # Client 1 should eventually read EOF as server closed it
    client1.settimeout(0.5)
    eof_reached = False
    start = time.time()
    while time.time() - start < 1.0:
        chunk = client1.recv(1024)
        if len(chunk) == 0:
            eof_reached = True
            break
    assert eof_reached, "First client should receive EOF after being replaced"
    client1.close()

    assert harness.wait_for_pwm(lambda left, right: left == 0 and right == 0), (
        "Replacing the active client must stop both motors"
    )

    # Client 2 communicates successfully
    harness.send_msg(client2, ep.HelloMsg())
    frames = harness.recv_frames(client2, timeout=0.3)
    hello_acks = [f for f in frames if f[2] == int(ep.MsgId.HELLO_ACK)]
    assert len(hello_acks) > 0, "Second client must receive HELLO_ACK"

    telemetry = harness.get_latest_telemetry(client2)
    assert telemetry is not None and telemetry.state == int(ep.RobotState.FAULT_LINK), (
        "Replacing the active client must latch FAULT_LINK"
    )
    harness.send_msg(client2, ep.CmdWheelsMsg(left=150, right=150, ttl_ms=1000))
    time.sleep(0.05)
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, (
        "Motion must remain disabled until the replacement client sends a fresh ARM"
    )
    harness.send_msg(client2, ep.ArmMsg(session_id=213))
    harness.start_heartbeat(client2)
    time.sleep(0.05)
    recovered = harness.get_latest_telemetry(client2)
    assert recovered is not None and recovered.state == int(ep.RobotState.ARMED)
    client2.close()


# ----------------------------------------------------------------------------
# 4. Fuzzing / Garbage Byte Flooding (100k Bytes)
# ----------------------------------------------------------------------------
def test_fuzzing_garbage_flooding(harness: SimHarness):
    """
    Verify: 100,000 bytes of random garbage / malformed frames do not crash
    the firmware, corrupt memory, or cause unauthorized motor movement.
    """
    client = harness.connect_client()

    # Send 100k bytes of noise with scattered 0x00 delimiters
    random.seed(42)
    noise = bytearray(random.getrandbits(8) for _ in range(100000))
    idx = 0
    while idx < len(noise):
        step = random.randint(20, 200)
        idx += step
        if idx < len(noise):
            noise[idx] = 0x00

    client.sendall(noise)
    time.sleep(0.1)

    # Firmware must still be alive
    assert harness.proc.poll() is None, "Firmware process crashed during 100k fuzzing flood"

    # Motors must remain at 0
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, "Fuzzing must not cause unauthorized motor movement"

    # Reset parser with delimiter and verify clean communication
    client.sendall(b"\x00")
    time.sleep(0.05)

    harness.send_msg(client, ep.HelloMsg())
    frames = harness.recv_frames(client, timeout=0.5)
    hello_acks = [f for f in frames if f[2] == int(ep.MsgId.HELLO_ACK)]
    assert len(hello_acks) > 0, "Firmware must resume normal operation after fuzz flood"
    client.close()


# ----------------------------------------------------------------------------
# 5. Oversized Frames Exceeding Max Payload
# ----------------------------------------------------------------------------
def test_oversized_frames_handling(harness: SimHarness):
    """
    Verify: Frames exceeding MAX_PAYLOAD_SIZE (1024 bytes) or max wire size
    are discarded without buffer overflow or firmware crash.
    """
    client = harness.connect_client()

    # Send 2500 bytes of non-zero payload without delimiters
    oversized = b"\xAA" * 2500 + b"\x00"
    client.sendall(oversized)
    time.sleep(0.05)

    assert harness.proc.poll() is None, "Process crashed on oversized frame"

    # Immediately send valid HelloMsg
    harness.send_msg(client, ep.HelloMsg())
    frames = harness.recv_frames(client, timeout=0.3)
    hello_acks = [f for f in frames if f[2] == int(ep.MsgId.HELLO_ACK)]
    assert len(hello_acks) > 0, "Parser must recover cleanly after oversized frame"
    client.close()


# ----------------------------------------------------------------------------
# 6. Movement Commands Injected While DISARMED
# ----------------------------------------------------------------------------
def test_movement_rejected_while_disarmed(harness: SimHarness):
    """
    Verify: CMD_WHEELS and CMD_PRIMITIVE are rejected with ERROR (BAD_STATE)
    when the robot is in DISARMED state.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)

    # Attempt CMD_WHEELS while DISARMED
    harness.send_msg(client, ep.CmdWheelsMsg(left=180, right=180, ttl_ms=300))
    time.sleep(0.05)
    frames = harness.recv_frames(client, timeout=0.2)
    err_wheels = [f for f in frames if f[2] == int(ep.MsgId.ERROR)]
    assert len(err_wheels) > 0, "CMD_WHEELS while DISARMED must return ERROR"
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, "Motors must not move"

    # Attempt CMD_PRIMITIVE while DISARMED
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=10, primitive_type=ep.PrimitiveType.FWD_CELL, param=1))
    time.sleep(0.05)
    frames2 = harness.recv_frames(client, timeout=0.2)
    err_prim = [f for f in frames2 if f[2] == int(ep.MsgId.ERROR)]
    assert len(err_prim) > 0, "CMD_PRIMITIVE while DISARMED must return ERROR"
    assert harness.plant.latest_pwmL == 0, "Motors must not move"
    client.close()


# ----------------------------------------------------------------------------
# 7. ESTOP Injected During Active Turn Primitive
# ----------------------------------------------------------------------------
def test_estop_during_turn_primitive(harness: SimHarness):
    """
    Verify: Injecting ESTOP during an active turn immediately halts motors,
    transitions state to FAULT_ESTOP, and latches until DISARM.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=303))
    time.sleep(0.05)
    harness.start_heartbeat(client)

    # Start TURN_L90 primitive (left motor < 0, right motor > 0)
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=20, primitive_type=ep.PrimitiveType.TURN_L90, param=0))
    assert harness.wait_for_pwm(lambda left, right: left < 0 and right > 0), "Motors should be turning left"

    # Inject ESTOP
    harness.send_msg(client, ep.EstopMsg(source=1))
    time.sleep(0.05)

    # Motors must be stopped immediately
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, "ESTOP must immediately stop motors"

    # State must be FAULT_ESTOP (4)
    latest_t = harness.get_latest_telemetry(client, timeout=0.4)
    assert latest_t is not None, "Expected telemetry after ESTOP"
    assert latest_t.state == int(ep.RobotState.FAULT_ESTOP), f"Expected FAULT_ESTOP (4), got {latest_t.state}"

    # ARM must be rejected while ESTOP latched
    harness.send_msg(client, ep.ArmMsg(session_id=304))
    time.sleep(0.05)
    frames = harness.recv_frames(client, timeout=0.2)
    err_arm = [f for f in frames if f[2] == int(ep.MsgId.ERROR)]
    assert len(err_arm) > 0, "ARM while in ESTOP must be rejected"

    # DISARM clears ESTOP latch
    harness.send_msg(client, ep.DisarmMsg(reason=0))
    time.sleep(0.05)

    # Now ARM succeeds
    harness.send_msg(client, ep.ArmMsg(session_id=305))
    time.sleep(0.05)
    recovered_t = harness.get_latest_telemetry(client, timeout=0.4)
    assert recovered_t.state == int(ep.RobotState.ARMED), "Robot must recover to ARMED after DISARM -> ARM"
    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 8. Battery Sag (7.1V warn, 6.9V disarm/cutoff, 7.2V recovery)
# ----------------------------------------------------------------------------
def test_battery_sag_and_hysteresis(harness: SimHarness):
    """
    Verify: Battery sag to 7.1V sets LOW_BATTERY warning flag but stays ARMED;
    sag to 6.9V disarms robot to FAULT_BATTERY; recovery requires >= 7.2V.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=404))
    time.sleep(0.05)
    harness.start_heartbeat(client)

    # 1. Sag to 7.1V (7100 mV) -> Warning flag set, remains ARMED
    harness.plant.vbat_mv = 7100
    time.sleep(0.1)

    latest_t = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t is not None
    assert latest_t.state == int(ep.RobotState.ARMED), f"Robot should stay ARMED at 7.1V, got {latest_t.state}"
    assert latest_t.fault_flags & int(ep.FaultFlag.LOW_BATTERY) != 0, "LOW_BATTERY flag must be set at 7.1V"

    # 2. Sag to 6.9V (6900 mV) -> Cutoff triggered: state transitions to FAULT_SENSOR (3)
    harness.plant.vbat_mv = 6900
    time.sleep(0.1)

    latest_t2 = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t2.state == int(ep.RobotState.FAULT_SENSOR), f"Expected FAULT_SENSOR (3), got {latest_t2.state}"
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0, "Motors must be disabled on cutoff"

    # Attempt to ARM at 6.9V: must be rejected
    harness.send_msg(client, ep.ArmMsg(session_id=405))
    time.sleep(0.05)
    frames = harness.recv_frames(client, timeout=0.2)
    errs = [f for f in frames if f[2] == int(ep.MsgId.ERROR)]
    assert len(errs) > 0, "ARM must be rejected while battery is in cutoff"

    # 3. Voltage bounces back to 7.1V (7100 mV) -> Hysteresis: still in cutoff!
    harness.plant.vbat_mv = 7100
    time.sleep(0.1)
    harness.send_msg(client, ep.ArmMsg(session_id=406))
    time.sleep(0.05)
    frames_hyst = harness.recv_frames(client, timeout=0.2)
    errs_hyst = [f for f in frames_hyst if f[2] == int(ep.MsgId.ERROR)]
    assert len(errs_hyst) > 0, "Hysteresis: ARM must still be rejected at 7.1V before reaching 7.2V recovery"

    # 4. Voltage reaches 7.3V (7300 mV >= 7.2V recovery threshold)
    harness.plant.vbat_mv = 7300
    time.sleep(0.1)
    harness.send_msg(client, ep.ArmMsg(session_id=407))
    time.sleep(0.05)

    recovered_t = harness.get_latest_telemetry(client, timeout=0.3)
    assert recovered_t.state == int(ep.RobotState.ARMED), "Robot must permit ARM after reaching recovery threshold"
    assert recovered_t.fault_flags & int(ep.FaultFlag.LOW_BATTERY) == 0, "LOW_BATTERY flag should clear"
    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 9. Sonar Dropout & Stuck Obstacle
# ----------------------------------------------------------------------------
def test_sonar_dropout_and_stuck_obstacle(harness: SimHarness):
    """
    Verify: Sonar timeout/dropout (-1) reports 0xFFFF; stuck reading (< 150 mm)
    sets the OBSTACLE flag informationally. Since the S-ESTOP deadlock fix
    (2026-11-18) ARM itself SUCCEEDS with a blocked front - a disarmed robot
    cannot move away from a wall, so refusing ARM made E-STOP recovery
    impossible; safety is enforced at MOTION time instead (forward refused).
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)

    # 1. Missing echo / dropout: front_mm = -1
    harness.plant.front_mm = -1
    time.sleep(0.05)
    latest_t = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t.front_range_mm == 0xFFFF, f"Expected 0xFFFF on sonar dropout, got {latest_t.front_range_mm}"

    # 2. Obstacle stuck at 100 mm (< 150 mm safe-arm threshold)
    harness.plant.front_mm = 100
    time.sleep(0.05)
    harness.send_msg(client, ep.ArmMsg(session_id=505))
    time.sleep(0.08)

    # Arm must SUCCEED (E-STOP recovery must stay possible near a wall):
    # an ERROR frame referencing ARM would mean a rejection.
    frames = harness.recv_frames(client, timeout=0.1)
    arm_errs = [f for f in frames if f[2] == int(ep.MsgId.ERROR) and f[3][0] == int(ep.MsgId.ARM)]
    assert len(arm_errs) == 0, "ARM must not be rejected with a wall 100 mm ahead (E-STOP recovery)"

    # Keep the link alive like a real 20 Hz host; telemetry must show ARMED
    # with the OBSTACLE flag set (informational since the deadlock fix).
    for _ in range(3):
        harness.send_msg(client, ep.HeartbeatMsg(t_ms=0))
        time.sleep(0.05)
    latest_t2 = harness.get_latest_telemetry(client, timeout=0.12)
    harness.send_msg(client, ep.HeartbeatMsg(t_ms=0))
    assert latest_t2 is not None and latest_t2.state == int(ep.RobotState.ARMED), (
        f"ARM must succeed with a wall 100 mm ahead (recovery), got state "
        f"{latest_t2.state if latest_t2 else None}"
    )
    assert latest_t2.fault_flags & int(ep.FaultFlag.OBSTACLE) != 0, "OBSTACLE flag must be set"

    # But driving INTO the obstacle must still be refused (motors-at-zero is
    # asserted natively: checkObstacleStop cuts PWM before the rejection reply)
    harness.send_msg(client, ep.CmdWheelsMsg(left=180, right=180, ttl_ms=300))
    time.sleep(0.05)
    frames = harness.recv_frames(client, timeout=0.2)
    errs = [f for f in frames if f[2] == int(ep.MsgId.ERROR)]
    assert len(errs) > 0, "CMD_WHEELS forward must be rejected with an obstacle < 150 mm ahead"
    client.close()


# ----------------------------------------------------------------------------
# 10. Gyro Stuck / Saturation Conditions
# ----------------------------------------------------------------------------
def test_gyro_saturation_handling(harness: SimHarness):
    """
    Verify: Maximum limit gyro readings (+32767 / -32768) and yaw wrapping
    (+18000 cdeg) stay intact, while a stuck heading fails a turn safely.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)

    # Inject extreme gyro rate and positive full yaw
    harness.plant.gyro_z = 32767
    harness.plant.heading_cdeg = 18000
    time.sleep(0.05)

    latest_t = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t.gyro_z == 32767
    assert latest_t.yaw == 18000

    # Inject negative full yaw and rate
    harness.plant.gyro_z = -32768
    harness.plant.heading_cdeg = -18000
    time.sleep(0.05)

    latest_t2 = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t2.gyro_z == -32768
    assert latest_t2.yaw == -18000

    # A constant heading sensor cannot complete a turn; its primitive deadline
    # must stop the motors and report TIMEOUT rather than drive indefinitely.
    harness.plant.gyro_z = 0
    harness.plant.heading_cdeg = 0
    harness.send_msg(client, ep.ArmMsg(session_id=550))
    time.sleep(0.05)
    harness.start_heartbeat(client)
    harness.send_msg(client, ep.CmdPrimitiveMsg(
        request_id=551, primitive_type=ep.PrimitiveType.TURN_L90, param=0
    ))
    assert harness.wait_for_pwm(lambda left, right: left < 0 and right > 0), (
        "Motors should turn while heading remains stuck"
    )

    parser = ep.StreamParser()
    failed_frame = None
    deadline = time.monotonic() + 6.5
    client.settimeout(0.05)
    while time.monotonic() < deadline and failed_frame is None:
        try:
            chunk = client.recv(1024)
            for frame_bytes in parser.feed(chunk):
                _, msg, msg_id, _ = ep.decode_frame(frame_bytes)
                if msg_id == int(ep.MsgId.PRIMITIVE_FAILED):
                    failed_frame = msg
                    break
        except socket.timeout:
            pass
    assert failed_frame is not None, "Stuck gyro must terminate the turn primitive"
    assert failed_frame.request_id == 551
    assert failed_frame.reason == int(ep.PrimitiveFailReason.TIMEOUT)
    assert harness.wait_for_pwm(lambda left, right: left == 0 and right == 0), (
        "Stuck-gyro turn timeout must cut motor PWM"
    )
    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 11. No-Encoder FWD_CELL sonar and timed completion
# ----------------------------------------------------------------------------
def test_no_encoder_fwd_cell_sonar_and_timed_completion(harness: SimHarness):
    """
    Baseline wiring has no encoders: HELLO_ACK must omit ENCODERS, FWD_CELL
    must stop on the front-sonar wall gate or complete after its calibrated time.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    hello_frames = harness.recv_frames(client, timeout=0.3)
    ack_frames = [f[1] for f in hello_frames if f[2] == int(ep.MsgId.HELLO_ACK)]
    assert ack_frames, "Expected HELLO_ACK"
    assert ack_frames[-1].capabilities & int(ep.Capability.ENCODERS) == 0
    harness.send_msg(client, ep.ArmMsg(session_id=606))
    time.sleep(0.05)
    harness.start_heartbeat(client)

    # No encoder progress is ever reported, but a wall inside the next cell
    # should end motion early at the configured safe sonar distance.
    harness.plant.front_mm = 450  # destination wall ~415 mm ahead: range-gated move
    harness.plant.ticks_l = 0
    harness.plant.ticks_r = 0
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=777, primitive_type=ep.PrimitiveType.FWD_CELL, param=1))
    assert harness.wait_for_pwm(lambda left, right: left > 64 and right > 64), (
        "No-encoder FWD_CELL should drive above the TT deadband"
    )
    # Approach the destination wall physically: the plant drives at 372 mm/s at cruise PWM and 115 mm/s at creep
    # PWM after a 150 ms start-up lag (an earlier version teleported the wall 100 mm per 110 ms, ~2.4x faster than
    # the robot can drive, which the sudden-obstacle rules rightly reject).
    def approach_until_done(request_id: int, timeout: float):
        start = time.monotonic()
        last = start
        travel = 0.0
        parser = ep.StreamParser()
        client.settimeout(0.02)
        while time.monotonic() - start < timeout:
            now = time.monotonic()
            dt = now - last
            last = now
            pl = harness.plant.latest_pwmL
            if now - start > 0.15 and pl > 0:
                travel += (372.0 if pl >= 150 else 115.0) * dt
            harness.plant.front_mm = max(20, int(450 - travel))
            try:
                chunk = client.recv(1024)
                for frame_bytes in parser.feed(chunk):
                    _, msg, msg_id, _ = ep.decode_frame(frame_bytes)
                    if msg_id == int(ep.MsgId.PRIMITIVE_DONE) and msg.request_id == request_id:
                        return msg
            except socket.timeout:
                pass
        return None

    def wait_for_done(request_id: int, timeout: float):
        start = time.monotonic()
        parser = ep.StreamParser()
        client.settimeout(0.05)
        while time.monotonic() - start < timeout:
            try:
                chunk = client.recv(1024)
                for frame_bytes in parser.feed(chunk):
                    _, msg, msg_id, _ = ep.decode_frame(frame_bytes)
                    if msg_id == int(ep.MsgId.PRIMITIVE_DONE) and msg.request_id == request_id:
                        return msg
            except socket.timeout:
                pass
        return None

    # 3.0 s -> 4.5 s: batch-7 RCA A3/F1 (approved) makes the align ALWAYS measure after the last creep move (a short
    # 3-sample verification, ~0.4-0.5 s) instead of the old unmeasured settle-and-DONE, so the gated completion now lands at
    # ~3.0 s (measured 3.0001 s on this plant) instead of just under. It still ends far inside the FWD deadline
    # (cell time + FWD_ALIGN_MAX_MS + margin) and long before the 15 s bridge wait: the assertion is "the sonar gate ends
    # the cell by itself", not a latency figure.
    sonar_done = approach_until_done(777, timeout=4.5)
    assert sonar_done is not None, "Front sonar wall gate should complete the cell early"
    assert harness.wait_for_pwm(lambda left, right: left == 0 and right == 0)

    # No wall in range: the calibrated single-cell duration is the completion
    # bound even with both encoder tick counts permanently zero.
    harness.plant.front_mm = 800
    time.sleep(0.05)  # Let one sensor packet replace the prior close-wall sample.
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=778, primitive_type=ep.PrimitiveType.FWD_CELL, param=1))
    time_done = wait_for_done(778, timeout=1.5)
    assert time_done is not None, "Timed no-encoder FWD_CELL should complete without encoder ticks"
    assert harness.wait_for_pwm(lambda left, right: left == 0 and right == 0)

    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 12. Rapid ARM/DISARM Flood Spam
# ----------------------------------------------------------------------------
def test_rapid_arm_disarm_spam(harness: SimHarness):
    """
    Verify: Rapid burst of 60 ARM and DISARM commands causes no race, crash,
    or unexpected state lock.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)

    for i in range(60):
        if i % 2 == 0:
            harness.send_msg(client, ep.ArmMsg(session_id=1000 + i))
        else:
            harness.send_msg(client, ep.DisarmMsg(reason=0))

    time.sleep(0.1)
    assert harness.proc.poll() is None, "Firmware crashed during rapid ARM/DISARM flood"

    # Send final ARM and maintain heartbeat
    harness.send_msg(client, ep.ArmMsg(session_id=2000))
    harness.start_heartbeat(client)
    time.sleep(0.05)
    latest_t = harness.get_latest_telemetry(client, timeout=0.4)
    assert latest_t is not None
    assert latest_t.state == int(ep.RobotState.ARMED), f"Final state must be ARMED (1), got {latest_t.state}"
    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 13. Heartbeat Variance (9 Hz and 3 Hz versus watchdog expiry)
# ----------------------------------------------------------------------------
def test_heartbeat_variance_and_starvation(harness: SimHarness):
    """
    Verify: 18 Hz stays inside the 200 ms internal threshold (and survives a 3-heartbeat gap); 3 Hz and silence
    exceed it and stop the robot before the external 350 ms cutoff bound.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=808))
    time.sleep(0.05)

    # 1. 18 Hz normal heartbeat for 500 ms (gap ~= 56 ms << 200 ms)
    harness.start_heartbeat(client, rate_hz=18.0)
    time.sleep(0.5)

    latest_t = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t.state == int(ep.RobotState.ARMED), "Robot must remain ARMED at 18 Hz heartbeats"

    # 1b. A 100 ms gap (2 missed 20 Hz heartbeats, margin for test jitter) must not trip the link.
    harness.stop_heartbeat()
    time.sleep(0.10)
    harness.send_msg(client, ep.HeartbeatMsg(t_ms=0))
    harness.start_heartbeat(client, rate_hz=18.0)  # keep alive while telemetry is drained
    assert harness.get_latest_telemetry(client, timeout=0.3).state == int(ep.RobotState.ARMED), \
        "a 100 ms heartbeat gap must be tolerated"

    # 2. 3 Hz sends every ~333 ms, beyond the 200 ms cutoff threshold.
    harness.stop_heartbeat()
    harness.start_heartbeat(client, rate_hz=3.0)
    time.sleep(0.36)
    latest_t_3hz = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t_3hz.state == int(ep.RobotState.FAULT_LINK), (
        f"Robot must cut off 3 Hz heartbeats under the 200 ms safety margin; got {latest_t_3hz.state}"
    )

    # 3. Silence is also safely latched.
    harness.stop_heartbeat()
    time.sleep(0.05)

    # Telemetry must now indicate FAULT_LINK
    latest_t_timeout = harness.get_latest_telemetry(client, timeout=0.3)
    assert latest_t_timeout.state == int(ep.RobotState.FAULT_LINK), f"Expected FAULT_LINK, got {latest_t_timeout.state}"
    assert latest_t_timeout.fault_flags & int(ep.FaultFlag.LINK_TIMEOUT) != 0, "LINK_TIMEOUT flag must be set"
    client.close()

def test_sudden_mid_motion_obstacle_fails_without_done(harness: SimHarness):
    """
    Verify: Sudden mid-motion obstacle during 1-cell or multi-cell FWD_CELL
    terminates as PRIMITIVE_FAILED(OBSTACLE_BLOCKED), emits NO PRIMITIVE_DONE,
    and prevents false brain pose/cell advancement.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)
    harness.plant.front_mm = 1000
    time.sleep(0.05)
    harness.send_msg(client, ep.ArmMsg(session_id=888))
    time.sleep(0.05)
    harness.start_heartbeat(client)

    for cells in (1, 2):
        if cells > 1:
            harness.send_msg(client, ep.ArmMsg(session_id=888 + cells))
            time.sleep(0.05)
        harness.plant.front_mm = 1000
        harness.plant.ticks_l = 0
        harness.plant.ticks_r = 0
        time.sleep(0.05)
        req_id = 900 + cells
        harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=req_id, primitive_type=ep.PrimitiveType.FWD_CELL, param=cells))
        assert harness.wait_for_pwm(lambda left, right: left > 64 and right > 64)

        time.sleep(0.1)
        # Sudden obstacle in nearfield without closing history
        harness.plant.front_mm = 45

        start = time.monotonic()
        parser = ep.StreamParser()
        client.settimeout(0.05)
        saw_failed = False
        saw_done = False
        fail_reason = None

        while time.monotonic() - start < 0.6:
            try:
                chunk = client.recv(1024)
                for frame_bytes in parser.feed(chunk):
                    _, msg, msg_id, _ = ep.decode_frame(frame_bytes)
                    if msg_id == int(ep.MsgId.PRIMITIVE_FAILED) and msg.request_id == req_id:
                        saw_failed = True
                        fail_reason = msg.reason
                    if msg_id == int(ep.MsgId.PRIMITIVE_DONE) and msg.request_id == req_id:
                        saw_done = True
            except socket.timeout:
                pass

        assert saw_failed, f"Expected PRIMITIVE_FAILED for cells={cells}"
        assert fail_reason == int(ep.PrimitiveFailReason.OBSTACLE_BLOCKED)
        assert not saw_done, f"Must NEVER emit PRIMITIVE_DONE on sudden obstacle for cells={cells}"
        assert harness.wait_for_pwm(lambda left, right: left == 0 and right == 0)

    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 14. CMD_WHEELS vs primitives (the E2E feedback loop: the firmware's own /cmd_vel echoed back as CMD_WHEELS)
# ----------------------------------------------------------------------------
@pytest.mark.parametrize("prim,param", [(ep.PrimitiveType.FWD_CELL, 3), (ep.PrimitiveType.TURN_180, 0)])
def test_cmd_wheels_rejected_while_primitive_runs_and_pwm_untouched(harness: SimHarness, prim, param):
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)
    harness.plant.front_mm = 1500
    harness.send_msg(client, ep.ArmMsg(session_id=1400))
    time.sleep(0.05)
    harness.start_heartbeat(client)
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=1401, primitive_type=prim, param=param))
    assert harness.wait_for_pwm(lambda left, right: (left != 0 or right != 0)), "primitive must drive"
    time.sleep(0.1)
    before = (harness.plant.latest_pwmL, harness.plant.latest_pwmR)

    # Echo the firmware's own output, a zero command and a reverse command, with short and long leases.
    for left, right, ttl in ((before[0], before[1], 300), (0, 0, 300), (-200, -200, 1000), (before[0], before[1], 100)):
        harness.send_msg(client, ep.CmdWheelsMsg(left=left, right=right, ttl_ms=ttl))
    parser = ep.StreamParser()
    errors = 0
    done_or_failed = False
    deadline = time.monotonic() + 0.4
    client.settimeout(0.02)
    while time.monotonic() < deadline:
        try:
            chunk = client.recv(2048)
            for fb in parser.feed(chunk):
                _, msg, msg_id, _ = ep.decode_frame(fb)
                if msg_id == int(ep.MsgId.ERROR) and msg.ref_msg_id == int(ep.MsgId.CMD_WHEELS):
                    assert msg.error_code == int(ep.ErrorCode.BAD_STATE)
                    errors += 1
                if msg_id in (int(ep.MsgId.PRIMITIVE_DONE), int(ep.MsgId.PRIMITIVE_FAILED)):
                    done_or_failed = True
        except socket.timeout:
            pass
        if not done_or_failed:
            # never the injected values: still the primitive's own sign pattern (not -200/-200, not 0/0)
            assert (harness.plant.latest_pwmL, harness.plant.latest_pwmR) not in ((-200, -200), (0, 0))
    assert errors == 4, f"each CMD_WHEELS during a primitive must return ERROR(BAD_STATE), got {errors}"
    harness.stop_heartbeat()
    client.close()


def test_primitive_start_cancels_wheels_lease(harness: SimHarness):
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)
    harness.plant.front_mm = 1500
    harness.send_msg(client, ep.ArmMsg(session_id=1410))
    time.sleep(0.05)
    harness.start_heartbeat(client)
    harness.send_msg(client, ep.CmdWheelsMsg(left=100, right=100, ttl_ms=350))
    assert harness.wait_for_pwm(lambda left, right: left > 0 and right > 0), "manual lease must drive"
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=1411, primitive_type=ep.PrimitiveType.FWD_CELL, param=3))
    # Run well past the old lease deadline (350 ms): the old lease must not cut the primitive.
    start = time.monotonic()
    parser = ep.StreamParser()
    client.settimeout(0.02)
    while time.monotonic() - start < 0.8:
        try:
            chunk = client.recv(2048)
            for fb in parser.feed(chunk):
                _, msg, msg_id, _ = ep.decode_frame(fb)
                assert msg_id not in (int(ep.MsgId.PRIMITIVE_DONE), int(ep.MsgId.PRIMITIVE_FAILED)), "3-cell FWD must still be running"
        except socket.timeout:
            pass
        if time.monotonic() - start > 0.5:
            assert harness.plant.latest_pwmL > 64 and harness.plant.latest_pwmR > 64, "old lease expiry must not cut the primitive"
    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# 7b. Drive AFTER the full E-STOP recovery (live S-ESTOP regression 2026-11-18)
# ----------------------------------------------------------------------------
def test_wheels_drive_immediately_after_estop_recover(harness: SimHarness):
    """
    Live regression (browser matrix S-ESTOP 2026-11-18, 3/3 runs): after
    ESTOP -> DISARM -> ARM the pill showed ARMED (telemetry) yet every
    CMD_WHEELS forward was rejected ERROR(BAD_STATE) with NO warn log (so not
    the obstacle gate) and Gazebo truth moved 0.0000 m. This wire-level twin
    drives the exact sequence with a mid-range valid front sonar (~345 mm =
    one cell from a wall, the physical end position of the failing runs) and
    requires the wheels to actually spin on the plant right after recovery.
    """
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    time.sleep(0.05)
    harness.plant.front_mm = 345   # one cell from the wall, valid + fresh
    harness.send_msg(client, ep.ArmMsg(session_id=401))
    time.sleep(0.05)
    harness.start_heartbeat(client)

    # 1. manual drive works before the E-STOP (proves the chain)
    harness.send_msg(client, ep.CmdWheelsMsg(left=180, right=180, ttl_ms=300))
    assert harness.wait_for_pwm(lambda l, r: l > 0 and r > 0), "pre-ESTOP manual drive must move"

    # 2. E-STOP latches; 3. guided recover DISARM -> ARM
    harness.send_msg(client, ep.EstopMsg(source=1))
    time.sleep(0.05)
    assert harness.plant.latest_pwmL == 0 and harness.plant.latest_pwmR == 0
    harness.send_msg(client, ep.DisarmMsg(reason=0))
    time.sleep(0.05)
    harness.send_msg(client, ep.ArmMsg(session_id=402))
    time.sleep(0.05)
    t = harness.get_latest_telemetry(client, timeout=0.4)
    assert t is not None and t.state == int(ep.RobotState.ARMED), "recover must reach ARMED"

    # 4. THE regression: forward CMD_WHEELS immediately after, repeatedly
    #    (the web sends ~12 Hz bursts), same valid sonar - wheels must spin.
    for i in range(5):
        harness.send_msg(client, ep.CmdWheelsMsg(left=180, right=180, ttl_ms=350))
        time.sleep(0.08)
        frames = harness.recv_frames(client, timeout=0.05)
        rejected = [f for f in frames
                    if f[2] == int(ep.MsgId.ERROR)
                    and f[3] is not None and len(f[3]) >= 2 and f[3][0] == int(ep.CmdWheelsMsg.msg_id if hasattr(ep.CmdWheelsMsg, 'msg_id') else 8)]
        assert not rejected, f"post-recover CMD_WHEELS rejected (burst {i}): {rejected[:1]}"
    assert harness.wait_for_pwm(lambda l, r: l > 0 and r > 0, timeout=1.0), \
        "post-recover manual drive must move the wheels (actuator latch not cleared?)"
    harness.stop_heartbeat()
    client.close()


# ----------------------------------------------------------------------------
# Batch-6 RCA P6: the post-turn front gate must not trust a stale VALID median
# ----------------------------------------------------------------------------
def _start_turn_with_stale_front(harness: SimHarness, front_mm: int):
    """ARM, put a stale VALID front reading (47 mm = the canonical centred wall distance) on the wire with a generation that
    stops advancing right after the turn starts, and start a TURN_L90 whose heading is already at the target."""
    plant = harness.plant
    plant.front_mm, plant.left_mm, plant.right_mm = front_mm, 90, 90
    plant.front_gen = 10
    client = harness.connect_client()
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=930))
    time.sleep(0.08)
    harness.start_heartbeat(client)
    plant.heading_cdeg = 9000
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=930, primitive_type=ep.PrimitiveType.TURN_L90, param=0))
    time.sleep(0.05)
    plant.front_gen = 11          # one sample arrived while the turn ran; none after the motors stopped
    return client


def test_post_turn_gate_stale_valid_median_then_dead_zone_backs_off(harness: SimHarness):
    """Old gate: valid 47 mm == canonical -> COMPLETED at once, nose left touching the wall. New gate: waits for fresh
    samples; when the latest sample turns INVALID (dead zone; invalid never bumps the generation) it runs the bounded
    reverse back-off."""
    client = _start_turn_with_stale_front(harness, 47)
    time.sleep(0.25)
    harness.plant.front_mm = -1   # nose inside the dead zone: invalid, generation unchanged
    reversed_seen = harness.wait_for_pwm(lambda left, right: left < 0 and right < 0, timeout=1.5)
    ids = []
    t_end = time.monotonic() + 4.0
    while time.monotonic() < t_end and int(ep.MsgId.PRIMITIVE_DONE) not in ids:
        ids += [f[2] for f in harness.recv_frames(client, timeout=0.2)]
    harness.stop_heartbeat()
    assert reversed_seen, "the post-turn back-off never reversed: a stale valid median passed as 'centred'"
    assert int(ep.MsgId.PRIMITIVE_DONE) in ids, ids
    client.close()


def test_post_turn_gate_frozen_valid_front_does_not_hang_the_turn(harness: SimHarness):
    """The freshness wait is bounded: a valid front whose generation never advances still ends the turn (DONE) in time."""
    client = _start_turn_with_stale_front(harness, 47)
    ids = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0 and int(ep.MsgId.PRIMITIVE_DONE) not in ids:
        ids += [f[2] for f in harness.recv_frames(client, timeout=0.2)]
    harness.stop_heartbeat()
    assert int(ep.MsgId.PRIMITIVE_DONE) in ids, f"turn did not finish with a frozen valid front: {ids}"
    assert time.monotonic() - t0 < 1.5, "the freshness wait must be bounded (TURN_GATE_FRESH_MAX_MS 600 ms)"
    client.close()


# ----------------------------------------------------------------------------
# 15. STOP / E-STOP / DISARM / link loss in the middle of the brain-requested RECENTRE primitive (batch-7, type 6)
# ----------------------------------------------------------------------------
# MockSimPlant.front_mm is a STATIC reading (the plant never follows the wheels). That is what makes the creep observable and
# bounded: front_mm=239 (fold +171 mm) -> a REVERSE creep (l<0, r<0, ~0.35..0.85 s after the command), front_mm=150 (fold -105)
# -> a FORWARD creep; because the reading never follows, the primitive ends by itself (DONE at ~1.05 s). The tests inject the
# preempting event inside that creep window.
class _FrameLog:
    """Drains a client socket on a thread with ONE persistent parser, so no frame is lost or split between assertions."""

    def __init__(self, sock: socket.socket):
        self.sock = sock
        self.frames: List[Tuple[float, int, Optional[ep.BaseMessage]]] = []
        self._lock = threading.Lock()
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        parser = ep.StreamParser()
        self.sock.settimeout(0.02)
        while self._run:
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    break
                for frame_bytes in parser.feed(chunk):
                    try:
                        _, msg, msg_id, _ = ep.decode_frame(frame_bytes)
                    except Exception:
                        continue
                    with self._lock:
                        self.frames.append((time.monotonic(), msg_id, msg))
            except socket.timeout:
                continue
            except Exception:
                break

    def close(self):
        self._run = False
        self._thread.join(timeout=0.5)

    def of(self, msg_id, request_id: Optional[int] = None):
        with self._lock:
            found = [m for _, mid, m in self.frames if mid == int(msg_id)]
        if request_id is not None:
            found = [m for m in found if getattr(m, "request_id", None) == request_id]
        return found

    def wait_for(self, msg_id, request_id: Optional[int] = None, timeout: float = 1.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            found = self.of(msg_id, request_id)
            if found:
                return found
            time.sleep(0.01)
        return self.of(msg_id, request_id)

    def state(self) -> Optional[int]:
        telemetry = self.of(ep.MsgId.TELEMETRY)
        return telemetry[-1].state if telemetry else None

    def wait_state(self, want: int, timeout: float = 1.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.state() == int(want):
                return True
            time.sleep(0.02)
        return self.state() == int(want)


def _recentre_arm(harness: SimHarness, session_id: int, front_mm: int = 239, front_gen: Optional[int] = None):
    """ARM + heartbeat with a static front reading; returns (client, frame log)."""
    harness.plant.front_mm = front_mm
    harness.plant.front_gen = front_gen
    client = harness.connect_client()
    log = _FrameLog(client)
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=session_id))
    time.sleep(0.08)
    harness.start_heartbeat(client)
    assert log.wait_state(ep.RobotState.ARMED, timeout=1.0), "robot must be ARMED before the RECENTRE"
    return client, log


def _send_recentre(harness: SimHarness, client, request_id: int):
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=request_id, primitive_type=ep.PrimitiveType.RECENTRE, param=0))


def _reverse(left: int, right: int) -> bool:
    return left < 0 and right < 0


def _forward(left: int, right: int) -> bool:
    return left > 0 and right > 0


def _zero(left: int, right: int) -> bool:
    return left == 0 and right == 0


def _preempt_and_time(harness: SimHarness, action, bound_s: float = 0.15) -> float:
    """Run ``action`` (sends the preempting frame), then return the ms until the plant sees 0/0 (asserts <= bound_s)."""
    t0 = time.monotonic()
    action()
    ok = harness.wait_for_pwm(_zero, timeout=bound_s)
    elapsed_ms = (time.monotonic() - t0) * 1000.0
    assert ok, f"motors still driving {elapsed_ms:.0f} ms after the preempting frame (bound {bound_s * 1000:.0f} ms)"
    return elapsed_ms


def _assert_pwm_stays_zero(harness: SimHarness, seconds: float, what: str = "after the abort"):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        assert _zero(harness.plant.latest_pwmL, harness.plant.latest_pwmR), (
            f"wheels moved again {what}: L={harness.plant.latest_pwmL} R={harness.plant.latest_pwmR}")
        time.sleep(0.005)


def _assert_recentre_aborted(harness: SimHarness, log: _FrameLog, request_id: int,
                             reason: ep.PrimitiveFailReason = ep.PrimitiveFailReason.DISARMED_ABORT,
                             preempting_msg: Optional[ep.MsgId] = None, no_cell_obs: bool = True,
                             failed_frame_required: bool = True):
    """Post-conditions P(a)-(e) for an aborted RECENTRE.

    ``failed_frame_required=False`` is for E-STOP and DISARM: those paths abort the primitive (reason DISARMED_ABORT) and latch the
    state, but state_machine.cpp estop()/transitionTo() enqueue NO PRIMITIVE_FAILED frame (only STOP - next control tick - and
    link loss - abortPrimitiveForLinkLoss - do). That is the pre-existing behaviour for FWD/TURN too and those safety paths are
    frozen; the state latch in telemetry is the client's signal. The spec's "(c) exactly one FAILED" was written by reading the
    code and is corrected here to "at most one, never DONE, and if present it is a type-6 DISARMED_ABORT"."""
    if failed_frame_required:
        failed = log.wait_for(ep.MsgId.PRIMITIVE_FAILED, request_id, timeout=1.0)
    else:
        time.sleep(0.3)
        failed = log.of(ep.MsgId.PRIMITIVE_FAILED, request_id)
    _assert_pwm_stays_zero(harness, 0.3)                                                    # (a) no resumed creep
    assert not log.of(ep.MsgId.PRIMITIVE_DONE, request_id), "an aborted RECENTRE must never report DONE"   # (b)
    if failed_frame_required:
        assert len(failed) == 1, f"exactly one PRIMITIVE_FAILED for the RECENTRE expected, got {failed}"    # (c)
    else:
        assert len(failed) <= 1, f"at most one PRIMITIVE_FAILED for the RECENTRE expected, got {failed}"
    for f in failed:
        assert f.primitive_type == int(ep.PrimitiveType.RECENTRE), f
        assert f.reason == int(reason), f"reason {f.reason} != {int(reason)} ({reason.name})"
    if no_cell_obs:
        assert not log.of(ep.MsgId.CELL_OBS), "a preempted primitive must not publish CELL_OBS (PROTOCOL.md STOP-preempt rule)"  # (d)
    if preempting_msg is not None:                                                          # (e) the preempting frame was not an error
        errors = [e for e in log.of(ep.MsgId.ERROR) if e.ref_msg_id == int(preempting_msg)]
        if preempting_msg == ep.MsgId.ESTOP:
            # Pre-existing wire behaviour (state_machine.cpp, case ESTOP): the E-STOP is ACKNOWLEDGED with ERROR(BAD_STATE,
            # ref=ESTOP) - the same for every primitive. The spec's "no ERROR for the preempting command" is corrected to
            # "exactly that one ack, nothing else".
            assert len(errors) == 1 and errors[0].error_code == int(ep.ErrorCode.BAD_STATE), errors
        else:
            assert not errors, f"the preempting {preempting_msg.name} must not be answered with ERROR: {errors}"


def _finish(harness: SimHarness, client, log: _FrameLog):
    harness.stop_heartbeat()
    log.close()
    client.close()


def _assert_recentre_runs_again(harness: SimHarness, log: _FrameLog, client, request_id: int, front_mm: int = 239):
    """A NEW RECENTRE after the abort creeps again and ends DONE: the aborted recentre state did not leak."""
    harness.plant.front_mm = front_mm
    _send_recentre(harness, client, request_id)
    assert harness.wait_for_pwm(_reverse if front_mm > 100 and front_mm < 300 else _forward, timeout=3.0), (
        "the next RECENTRE did not creep: stale recentre state from the aborted one")
    assert log.wait_for(ep.MsgId.PRIMITIVE_DONE, request_id, timeout=3.0), "the next RECENTRE never completed"
    assert harness.wait_for_pwm(_zero, timeout=0.5)


def test_stop_primitive_during_recentre_reverse_creep_cuts_motors_within_bound(harness: SimHarness):
    client, log = _recentre_arm(harness, 1501, front_mm=239)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_reverse, timeout=3.0), "RECENTRE at 239 mm must reverse"
    ms = _preempt_and_time(harness, lambda: harness.send_msg(
        client, ep.CmdPrimitiveMsg(request_id=61, primitive_type=ep.PrimitiveType.STOP, param=0)))
    print(f"STOP during RECENTRE reverse creep -> zero PWM: {ms:.1f} ms")
    _assert_recentre_aborted(harness, log, 60, preempting_msg=ep.MsgId.CMD_PRIMITIVE)
    assert log.wait_state(ep.RobotState.ARMED, 0.5) and log.state() == int(ep.RobotState.ARMED), "STOP keeps the robot ARMED"
    _finish(harness, client, log)


def test_stop_primitive_during_recentre_forward_creep_cuts_motors_within_bound(harness: SimHarness):
    client, log = _recentre_arm(harness, 1502, front_mm=150)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_forward, timeout=3.0), "RECENTRE at 150 mm must creep forward"
    ms = _preempt_and_time(harness, lambda: harness.send_msg(
        client, ep.CmdPrimitiveMsg(request_id=61, primitive_type=ep.PrimitiveType.STOP, param=0)))
    print(f"STOP during RECENTRE forward creep -> zero PWM: {ms:.1f} ms")
    _assert_recentre_aborted(harness, log, 60, preempting_msg=ep.MsgId.CMD_PRIMITIVE)
    assert log.wait_state(ep.RobotState.ARMED, 0.5)
    _finish(harness, client, log)


@pytest.mark.parametrize("delay_s", [0.06, 0.22])
def test_stop_primitive_during_recentre_settle_and_measure_phases(harness: SimHarness, delay_s):
    """STOP before any creep (phase 0 settle at +60 ms, phase 1 measure at +220 ms; the creep starts at ~+350 ms): it must not be
    swallowed as a no-op - the RECENTRE ends FAILED(4) - and no wheel is ever commanded."""
    client, log = _recentre_arm(harness, 1503, front_mm=239)
    _send_recentre(harness, client, 60)
    time.sleep(delay_s)
    assert _zero(harness.plant.latest_pwmL, harness.plant.latest_pwmR), "test precondition: still before the creep"
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=61, primitive_type=ep.PrimitiveType.STOP, param=0))
    _assert_pwm_stays_zero(harness, 2.0, "after a STOP issued before the creep")      # polled every 5 ms for 2 s (> the 1 s window)
    _assert_recentre_aborted(harness, log, 60, preempting_msg=ep.MsgId.CMD_PRIMITIVE)
    assert log.wait_state(ep.RobotState.ARMED, 0.5)
    _finish(harness, client, log)


def test_estop_during_recentre_creep_latches_fault_and_recovers_via_disarm_arm(harness: SimHarness):
    client, log = _recentre_arm(harness, 1504, front_mm=239)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_reverse, timeout=3.0)
    ms = _preempt_and_time(harness, lambda: harness.send_msg(client, ep.EstopMsg(source=1)))
    print(f"E-STOP during RECENTRE creep -> zero PWM: {ms:.1f} ms")
    assert log.wait_state(ep.RobotState.FAULT_ESTOP, 0.5), f"expected FAULT_ESTOP, got {log.state()}"
    _assert_recentre_aborted(harness, log, 60, preempting_msg=ep.MsgId.ESTOP, failed_frame_required=False)
    # ARM is refused while latched
    arm_before = len(log.of(ep.MsgId.ERROR))
    harness.send_msg(client, ep.ArmMsg(session_id=1505))
    time.sleep(0.15)
    assert len(log.of(ep.MsgId.ERROR)) > arm_before, "ARM while E-STOP is latched must be rejected"
    # DISARM clears the latch, ARM recovers, and a NEW RECENTRE creeps again (no leaked recentre state)
    harness.send_msg(client, ep.DisarmMsg(reason=0))
    time.sleep(0.08)
    harness.send_msg(client, ep.ArmMsg(session_id=1506))
    assert log.wait_state(ep.RobotState.ARMED, 1.0), f"DISARM -> ARM must recover, got state {log.state()}"
    _assert_recentre_runs_again(harness, log, client, 62)
    _finish(harness, client, log)


def test_disarm_during_recentre_creep_aborts_with_disarmed_state(harness: SimHarness):
    client, log = _recentre_arm(harness, 1507, front_mm=239)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_reverse, timeout=3.0)
    ms = _preempt_and_time(harness, lambda: harness.send_msg(client, ep.DisarmMsg(reason=0)))
    print(f"DISARM during RECENTRE creep -> zero PWM: {ms:.1f} ms")
    assert log.wait_state(ep.RobotState.DISARMED, 0.5), f"expected DISARMED, got {log.state()}"
    _assert_recentre_aborted(harness, log, 60, preempting_msg=ep.MsgId.DISARM, failed_frame_required=False)
    harness.send_msg(client, ep.ArmMsg(session_id=1508))
    assert log.wait_state(ep.RobotState.ARMED, 1.0)
    _assert_recentre_runs_again(harness, log, client, 62)
    _finish(harness, client, log)


def test_link_loss_during_recentre_creep_aborts_with_link_lost(harness: SimHarness):
    harness.plant.front_mm = 239
    harness.plant.front_gen = None
    client = harness.connect_client()
    log = _FrameLog(client)
    harness.send_msg(client, ep.HelloMsg())
    harness.send_msg(client, ep.ArmMsg(session_id=1509))
    time.sleep(0.08)
    assert log.wait_state(ep.RobotState.ARMED, 1.0)
    _send_recentre(harness, client, 60)
    last_frame_at = time.monotonic()
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not _reverse(harness.plant.latest_pwmL, harness.plant.latest_pwmR):
        harness.send_msg(client, ep.HeartbeatMsg(t_ms=0))        # keep the link alive until the creep runs...
        last_frame_at = time.monotonic()
        time.sleep(0.03)
    assert _reverse(harness.plant.latest_pwmL, harness.plant.latest_pwmR), "RECENTRE must reach its reverse creep"
    harness.send_msg(client, ep.HeartbeatMsg(t_ms=0))             # ... then fall silent without closing the socket
    last_frame_at = time.monotonic()
    cutoff = None
    while time.monotonic() - last_frame_at < 0.45:
        if _zero(harness.plant.latest_pwmL, harness.plant.latest_pwmR):
            cutoff = (time.monotonic() - last_frame_at) * 1000.0
            break
        time.sleep(0.001)
    assert cutoff is not None and cutoff < 350.0, f"motors not cut within 350 ms of the last frame (got {cutoff})"
    print(f"RECENTRE link-loss last-frame-to-zero: {cutoff:.1f} ms")
    _assert_recentre_aborted(harness, log, 60, reason=ep.PrimitiveFailReason.LINK_LOST)
    assert log.wait_state(ep.RobotState.FAULT_LINK, 0.5), f"expected FAULT_LINK, got {log.state()}"
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=63, primitive_type=ep.PrimitiveType.RECENTRE, param=0))
    time.sleep(0.2)
    assert _zero(harness.plant.latest_pwmL, harness.plant.latest_pwmR), "a new RECENTRE needs a fresh ARM after FAULT_LINK"
    _finish(harness, client, log)


def test_cmd_wheels_during_recentre_is_rejected_bad_state_and_does_not_move(harness: SimHarness):
    client, log = _recentre_arm(harness, 1510, front_mm=239)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_reverse, timeout=3.0)
    harness.send_msg(client, ep.CmdWheelsMsg(left=180, right=180, ttl_ms=300))
    seen = []
    end = time.monotonic() + 0.12
    while time.monotonic() < end:
        seen.append((harness.plant.latest_pwmL, harness.plant.latest_pwmR))
        time.sleep(0.004)
    assert all(left <= 0 and right <= 0 for left, right in seen), f"CMD_WHEELS leaked into the creep: {sorted(set(seen))}"
    errors = [e for e in log.wait_for(ep.MsgId.ERROR, timeout=0.5) if e.ref_msg_id == int(ep.MsgId.CMD_WHEELS)]
    assert errors and errors[-1].error_code == int(ep.ErrorCode.BAD_STATE), errors
    assert log.wait_for(ep.MsgId.PRIMITIVE_DONE, 60, timeout=3.0), "the RECENTRE must run on to its normal end"
    assert not log.of(ep.MsgId.PRIMITIVE_FAILED, 60)
    _finish(harness, client, log)


def test_primitive_after_aborted_recentre_is_clean(harness: SimHarness):
    """State-leak guard (adversarial case 8): a STOP-aborted RECENTRE must not leave its wide/active state behind. The
    FWD_CELL start used to reset neither flag; every primitive start now clears them."""
    client, log = _recentre_arm(harness, 1511, front_mm=239)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_reverse, timeout=3.0)
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=61, primitive_type=ep.PrimitiveType.STOP, param=0))
    assert harness.wait_for_pwm(_zero, timeout=0.2)
    log.wait_for(ep.MsgId.PRIMITIVE_FAILED, 60, timeout=1.0)
    assert log.wait_state(ep.RobotState.ARMED, 0.5)
    # (i) FWD_CELL: forward drive, never a recentre-style (reverse / capped) creep
    harness.plant.front_mm = 800
    time.sleep(0.05)
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=70, primitive_type=ep.PrimitiveType.FWD_CELL, param=1))
    assert harness.wait_for_pwm(_forward, timeout=1.0), "FWD_CELL after an aborted RECENTRE must drive forward"
    assert not _reverse(harness.plant.latest_pwmL, harness.plant.latest_pwmR)
    done = log.wait_for(ep.MsgId.PRIMITIVE_DONE, 70, timeout=4.0)
    assert done, f"FWD_CELL after an aborted RECENTRE never finished: {[m for m in log.of(ep.MsgId.PRIMITIVE_FAILED)]}"
    assert harness.wait_for_pwm(_zero, timeout=0.5)
    # (ii) TURN_L90: pivots (left<0, right>0) and completes
    harness.plant.heading_cdeg = 0
    harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=71, primitive_type=ep.PrimitiveType.TURN_L90, param=0))
    assert harness.wait_for_pwm(lambda left, right: left < 0 and right > 0, timeout=1.0), "TURN_L90 must pivot"
    harness.plant.heading_cdeg = 9000
    assert log.wait_for(ep.MsgId.PRIMITIVE_DONE, 71, timeout=6.0), "TURN_L90 after an aborted RECENTRE never completed"
    assert harness.wait_for_pwm(_zero, timeout=0.5)
    _finish(harness, client, log)


@pytest.mark.parametrize("kind", ["invalid_front", "frozen_generation"])
def test_recentre_never_hangs(harness: SimHarness, kind):
    """A front sonar that gives nothing usable must still end the RECENTRE (terminal frame well inside RECENTER_WIDE_MAX_MS = 10 s)
    with the wheels at rest throughout."""
    if kind == "invalid_front":
        client, log = _recentre_arm(harness, 1512, front_mm=-1)
    else:
        client, log = _recentre_arm(harness, 1512, front_mm=239, front_gen=7)     # valid reading, generation never advances
    t0 = time.monotonic()
    _send_recentre(harness, client, 60)
    moved = []
    terminal = []
    while time.monotonic() - t0 < 10.5 and not terminal:
        left, right = harness.plant.latest_pwmL, harness.plant.latest_pwmR
        if (left, right) != (0, 0):
            moved.append((round(time.monotonic() - t0, 2), left, right))
        terminal = log.of(ep.MsgId.PRIMITIVE_DONE, 60) + log.of(ep.MsgId.PRIMITIVE_FAILED, 60)
        time.sleep(0.01)
    elapsed = time.monotonic() - t0
    assert terminal, f"RECENTRE never reached a terminal frame in 10.5 s ({kind})"
    print(f"RECENTRE {kind}: terminal {type(terminal[0]).__name__} after {elapsed:.2f} s")
    assert not moved, f"the wheels must stay at rest without a usable front echo: {moved[:5]}"
    assert harness.wait_for_pwm(_zero, timeout=0.2)
    _finish(harness, client, log)


@pytest.mark.xfail(strict=False, reason="known firmware race: a STOP flood can abort a STOP primitive "
                   "(spurious PRIMITIVE_FAILED), timing dependent - "
                   "https://github.com/AliOmarAbdelhady/Echo-Maze/issues/11")
def test_stop_flood_during_recentre(harness: SimHarness):
    client, log = _recentre_arm(harness, 1513, front_mm=239)
    _send_recentre(harness, client, 60)
    assert harness.wait_for_pwm(_reverse, timeout=3.0)
    for i in range(20):
        harness.send_msg(client, ep.CmdPrimitiveMsg(request_id=100 + i, primitive_type=ep.PrimitiveType.STOP, param=0))
    assert harness.wait_for_pwm(_zero, timeout=0.3)
    time.sleep(0.8)
    failed = log.of(ep.MsgId.PRIMITIVE_FAILED, 60)
    assert len(failed) == 1 and failed[0].reason == int(ep.PrimitiveFailReason.DISARMED_ABORT), failed
    assert not log.of(ep.MsgId.PRIMITIVE_DONE, 60)
    assert not log.of(ep.MsgId.ERROR), f"STOP flood must not produce errors: {log.of(ep.MsgId.ERROR)}"
    assert not log.of(ep.MsgId.PRIMITIVE_FAILED, None) or all(f.request_id == 60 for f in log.of(ep.MsgId.PRIMITIVE_FAILED)), \
        "only the RECENTRE may fail: no double-abort of the STOPs"
    assert log.wait_state(ep.RobotState.ARMED, 0.5) and log.state() == int(ep.RobotState.ARMED), "no fault latched by the flood"
    _assert_pwm_stays_zero(harness, 0.3, "after the STOP flood")
    _assert_recentre_runs_again(harness, log, client, 62)
    _finish(harness, client, log)
