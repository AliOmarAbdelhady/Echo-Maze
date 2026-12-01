"""(a) CELL_OBS is decoded and republished on /cell_obs bit-exact; firmware states reach /robot_state."""
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from echomaze_interfaces.msg import CellObs
from echomaze_proto.constants import MsgId, RobotState
from echomaze_proto.messages import CellObsMsg, TelemetryMsg

from echomaze_bridge.bridge_node import EchoMazeBridgeNode
from test_bridge_ros_node import MockRobotServer


def test_cell_obs_decoded_and_published_and_firmware_states_forwarded():
    server = MockRobotServer(port=5797)
    rclpy.init()
    node = EchoMazeBridgeNode(host="127.0.0.1", port=5797)
    sub_node = rclpy.create_node("probe")
    obs, states = [], []
    sub_node.create_subscription(CellObs, "/cell_obs", obs.append, 10)
    sub_node.create_subscription(String, "/robot_state", lambda m: states.append(m.data), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(sub_node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        for _ in range(30):
            if node.client.is_connected:
                break
            time.sleep(0.1)
        assert node.client.is_connected
        time.sleep(0.5)  # let DDS match the probe subscriptions
        # walls robot-relative: bit0=L bit1=F bit2=R; firmware keeps no maze pose (cell/heading 0)
        walls_values = (0b101, 0b010, 0b111, 0b000, 0b001000 | 0b000010, 0b100000 | 0b010000)
        for walls in walls_values:
            server.send(CellObsMsg(cell_x=0, cell_y=0, heading=0, walls=walls,
                                   confidence_left=90, confidence_front=80, confidence_right=70))
        for heading in range(4):
            server.send(CellObsMsg(cell_x=0, cell_y=0, heading=heading, walls=0))
        for st in (RobotState.ARMED, RobotState.DISARMED, RobotState.FAULT_ESTOP, RobotState.FAULT_LINK):
            server.send(TelemetryMsg(t_ms=1, battery_mv=7400, state=st))
            time.sleep(0.25)   # /robot_state is the LATEST state republished at 20 Hz; back-to-back frames coalesce
        deadline = time.time() + 4
        while time.time() < deadline and (len(obs) < 10 or len(states) < 4):
            time.sleep(0.05)
        # bits 3/4/5 = UNKNOWN left/front/right survive the bridge bit-exact
        assert [o.walls for o in obs[:6]] == [0b101, 0b010, 0b111, 0b000, 0b001010, 0b110000]
        assert [o.heading for o in obs[-4:]] == [0, 1, 2, 3], "bridge must preserve v2.2 ARM-relative indices"
        assert (obs[0].confidence_left, obs[0].confidence_front, obs[0].confidence_right) == (90, 80, 70)
        dedup = [x for i, x in enumerate(states) if i == 0 or x != states[i - 1]]
        dedup = dedup[dedup.index("ARMED"):]   # drop the initial pre-telemetry DISARMED
        assert dedup[:4] == ["ARMED", "DISARMED", "FAULT_ESTOP", "FAULT_LINK"]
        assert len(states) > 4, "robot_state must be re-published continuously (>= 10 Hz), not only on telemetry"
    finally:
        ex.shutdown()
        node.destroy_node()
        sub_node.destroy_node()
        rclpy.shutdown()
        server.close()


def test_heartbeat_default_20hz_and_parameter():
    from echomaze_bridge.tcp_client import EchoMazeTcpClient
    import inspect
    assert inspect.signature(EchoMazeTcpClient.__init__).parameters["heartbeat_hz"].default == 20.0
    server = MockRobotServer(port=5796)
    rclpy.init()
    node = EchoMazeBridgeNode(host="127.0.0.1", port=5796)
    try:
        assert node.heartbeat_hz == 20.0 and node.client.heartbeat_hz == 20.0
        for _ in range(30):
            if node.client.is_connected:
                break
            time.sleep(0.1)
        n0 = sum(1 for m in server.received_msgs if m.MSG_ID == MsgId.HEARTBEAT)
        time.sleep(1.0)
        n1 = sum(1 for m in server.received_msgs if m.MSG_ID == MsgId.HEARTBEAT)
        assert 15 <= n1 - n0 <= 25, f"expected ~20 Hz heartbeats, got {n1 - n0}/s"
    finally:
        node.destroy_node()
        rclpy.shutdown()
        server.close()


def test_link_drop_fails_inflight_primitive_with_link_lost_reason_immediately():
    from echomaze_bridge.tcp_client import EchoMazeTcpClient, LINK_LOST_REASON
    server = MockRobotServer(port=5795)
    c = EchoMazeTcpClient(host="127.0.0.1", port=5795)
    c.start()
    try:
        for _ in range(30):
            if c.is_connected:
                break
            time.sleep(0.1)
        assert c.is_connected
        out = {}
        t = threading.Thread(target=lambda: out.update(c.execute_primitive_sync(1, 1, 1, timeout=10.0)))
        t0 = time.time()
        t.start()
        time.sleep(0.3)
        import socket as _s
        server.client_sock.shutdown(_s.SHUT_RDWR)   # link drops mid-primitive
        server.client_sock.close()
        t.join(timeout=3)
        assert not t.is_alive() and time.time() - t0 < 3, "must fail fast, not wait the 10 s timeout"
        assert out["success"] is False and out["reason"] == LINK_LOST_REASON == 6
        # not connected: a new primitive is refused as LINK_LOST too
        c._disconnect()
        r = c.execute_primitive_sync(2, 1, 1, timeout=1.0)
        assert r["reason"] == 6
    finally:
        c.stop()
        server.close()
