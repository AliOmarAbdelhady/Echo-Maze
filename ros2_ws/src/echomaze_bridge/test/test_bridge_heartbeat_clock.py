"""heartbeat_clock: what paces the heartbeat that feeds the firmware link watchdog.

The watchdog trips on 200 ms of the FIRMWARE's clock between feeds (firmware_esp32/lib/core/watchdog.h,
state_machine.cpp handleFrame/tick).  On hardware that clock is wall time, so the default "wall" mode sends
heartbeat_hz wall-time heartbeats from a dedicated thread and the node does not look at /clock at all.  Only
the Gazebo stack (scripts/e2e_up.sh) selects "firmware": native_sim's clock is the sim time of the last
sensor datagram it consumed, slower than wall time and catching up in jumps, so there every TelemetryMsg
(each means the firmware's clock moved 20 ms) is answered with a heartbeat.

The last test runs native_sim's loop and watchdog rule in miniature against the real client.
"""
import socket
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock

from echomaze_proto.codec import decode_frame, encode_frame
from echomaze_proto.constants import MsgId, RobotState
from echomaze_proto.messages import HelloAckMsg, TelemetryMsg
from echomaze_bridge.bridge_node import EchoMazeBridgeNode
from echomaze_bridge.tcp_client import EchoMazeTcpClient
from test_bridge_ros_node import MockRobotServer


def _heartbeats(server):
    return sum(1 for m in list(server.received_msgs) if m.MSG_ID == MsgId.HEARTBEAT)


def _wait_connected(node, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end and not node.client.is_connected:
        time.sleep(0.05)
    assert node.client.is_connected


def _spin(node, *others):
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    for other in others:
        executor.add_node(other)
    threading.Thread(target=executor.spin, daemon=True).start()
    return executor


def test_wall_is_the_default_and_a_clock_topic_changes_nothing():
    server = MockRobotServer(port=5790)
    rclpy.init()
    node = EchoMazeBridgeNode(host="127.0.0.1", port=5790)
    pub_node = rclpy.create_node("clock_pub_5790")
    clock_pub = pub_node.create_publisher(Clock, "/clock", 10)
    executor = _spin(node, pub_node)
    try:
        _wait_connected(node)
        assert node.heartbeat_clock == "wall" and node.client.heartbeat_clock == "wall"
        assert "/clock" not in [subscription.topic_name for subscription in node.subscriptions]
        time.sleep(0.3)
        n0, t0 = _heartbeats(server), time.time()
        # 1 s of wall time while sim time races 20x ahead (a /clock every 10 ms, +200 ms each)
        for k in range(100):
            ms = 1000 + 200 * (k + 1)
            msg = Clock()
            msg.clock.sec = ms // 1000
            msg.clock.nanosec = (ms % 1000) * 1_000_000
            clock_pub.publish(msg)
            time.sleep(0.010)
        rate = (_heartbeats(server) - n0) / (time.time() - t0)
        assert 15 <= rate <= 25, f"the hardware heartbeat is 20 Hz wall time regardless of /clock, got {rate:.1f} Hz"
    finally:
        executor.shutdown()
        node.destroy_node()
        pub_node.destroy_node()
        rclpy.shutdown()
        server.close()


def test_firmware_mode_answers_each_telemetry_frame_and_never_the_wall_clock():
    server = MockRobotServer(port=5791)
    rclpy.init(args=["--ros-args", "-p", "heartbeat_clock:=firmware"])
    node = EchoMazeBridgeNode(host="127.0.0.1", port=5791)
    executor = _spin(node)
    try:
        _wait_connected(node)
        assert node.heartbeat_clock == "firmware" and node.client.heartbeat_clock == "firmware"
        time.sleep(0.6)
        assert _heartbeats(server) == 0, "no telemetry from the firmware: nothing paces a heartbeat"

        def send(t_ms):
            server.send(TelemetryMsg(t_ms=t_ms, front_range_mm=300, state=RobotState.ARMED))

        def expect(count, timeout=3.0):
            end = time.time() + timeout
            while time.time() < end and _heartbeats(server) < count:
                time.sleep(0.01)
            assert _heartbeats(server) == count

        send(1000)
        expect(1)
        time.sleep(0.5)
        assert _heartbeats(server) == 1, "wall time must not add heartbeats in firmware mode"
        for t_ms in (1020, 1040, 1060, 1080, 1100):
            send(t_ms)
            expect(_heartbeats(server) + 1)
        time.sleep(0.5)
        assert _heartbeats(server) == 6
        send(1100)
        time.sleep(0.3)
        assert _heartbeats(server) == 6, "a telemetry frame whose clock did not move is not a new feed"
        send(400)                       # firmware restarted: its clock went backwards
        expect(7)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        server.close()


def test_unknown_heartbeat_clock_is_rejected():
    with pytest.raises(ValueError):
        EchoMazeTcpClient(host="127.0.0.1", port=5792, heartbeat_clock="sim")


class _NativeSimLoop:
    """native_sim's main loop (firmware_esp32/src/main_sim.cpp) and link watchdog (state_machine.cpp,
    watchdog.h) in miniature, run against the real client over loopback TCP.

    Per iteration, in the firmware's order: TCP frames are handled (a heartbeat feeds the watchdog with the
    clock as it is at that moment), ONE sensor datagram is consumed (the clock takes the datagram's sim time),
    tick() trips FAULT_LINK when clock - last_feed >= 200 ms, telemetry stamped with the loop-top clock goes
    out when that clock moved 20 ms since the previous telemetry.  A feed is stamped with the clock as it
    stands when the frame is handled (handleFrame's nowMs), exactly as the firmware does it.
    """

    TIMEOUT_MS = 200

    def __init__(self, port, steps, iteration_s=0.006):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", port))
        self.sock.listen(1)
        self.steps = steps
        self.iteration_s = iteration_s
        self.trips = 0
        self.worst_gap_ms = 0
        self.heartbeats = 0
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        conn, _ = self.sock.accept()
        conn.settimeout(0.002)
        buf = bytearray()
        clock = last_tele = 0
        last_feed = pending = None
        try:
            for step in self.steps:
                end = time.monotonic() + self.iteration_s
                # 1. TCP frames handled at the top of the iteration
                while time.monotonic() < end:
                    try:
                        chunk = conn.recv(1024)
                    except socket.timeout:
                        continue
                    if not chunk:
                        return
                    buf.extend(chunk)
                    while b"\x00" in buf:
                        idx = buf.index(b"\x00")
                        frame = bytes(buf[: idx + 1])
                        del buf[: idx + 1]
                        _seq, _msg, msg_id, _payload = decode_frame(frame)
                        if msg_id == MsgId.HELLO:
                            conn.sendall(encode_frame(HelloAckMsg(), seq=0))
                        elif msg_id == MsgId.HEARTBEAT:
                            self.heartbeats += 1
                            pending = clock                 # handleFrame: watchdog_.feed(clock.millis())
                if pending is not None:
                    last_feed, pending = pending, None
                # 2. one sensor datagram: the clock takes its sim time
                clock += step
                # 3. tick
                if last_feed is not None:
                    gap = clock - last_feed
                    self.worst_gap_ms = max(self.worst_gap_ms, gap)
                    self.trips += gap >= self.TIMEOUT_MS
                # 4. telemetry when the loop-top clock moved 20 ms since the previous one
                if clock - step - last_tele >= 20:
                    last_tele = clock - step
                    conn.sendall(encode_frame(TelemetryMsg(t_ms=last_tele), seq=0))
        except OSError:
            pass
        finally:
            conn.close()

    def close(self):
        self.sock.close()


# One firmware iteration = 6 ms wall.  In sim time the clock moves 20 ms per iteration, with six
# catch-up jumps (150 and 170 ms) scattered through: about 3.3x wall speed and the jumps seen in the
# 2026-11-27 traces.
def _jumpy_steps():
    steps = []
    for jump in (150, 170, 150, 170, 150, 170):
        steps += [20] * 40 + [jump]
    steps += [20] * 40
    return steps


@pytest.mark.parametrize("heartbeat_clock, expect_trips", [("firmware", False), ("wall", True)])
def test_firmware_clock_heartbeat_keeps_the_native_sim_watchdog_fed_through_clock_jumps(heartbeat_clock, expect_trips):
    port = 5793 if heartbeat_clock == "firmware" else 5794
    firmware = _NativeSimLoop(port, _jumpy_steps())
    firmware.thread.start()
    client = EchoMazeTcpClient(host="127.0.0.1", port=port, heartbeat_clock=heartbeat_clock)
    client.start()
    try:
        firmware.thread.join(timeout=30)
        assert not firmware.thread.is_alive()
        if expect_trips:
            assert firmware.trips >= 1, (
                "control: 20 Hz wall-time heartbeats must leave >= 200 ms of this clock between feeds")
        else:
            assert firmware.trips == 0, f"FAULT_LINK would have tripped {firmware.trips} times"
            # Between feeds the watchdog saw never more than one clock jump: the feed before a jump is
            # stamped with the clock of the iteration right before it.
            assert firmware.worst_gap_ms == max(_jumpy_steps()), f"closest call {firmware.worst_gap_ms} ms of 200"
        # one heartbeat per telemetry frame in firmware mode; a 20 Hz wall thread over the ~2 s run otherwise
        assert firmware.heartbeats >= (150 if heartbeat_clock == "firmware" else 20)
    finally:
        client.stop()
        firmware.close()
