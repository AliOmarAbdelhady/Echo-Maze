"""Owner-mode API: ESCAPE / A_TO_B / MANUAL dispatch to the brain, pose + stage forwarding."""
import json
import time

import pytest
from fastapi.testclient import TestClient

from echomaze_ui_bridge.server import app, state, apply_brain_state


class _Fut:
    def __init__(self, success, message):
        self._r = type("R", (), {"success": success, "message": message})()

    def done(self):
        return True

    def result(self):
        return self._r


class FakeBrainNode:
    def __init__(self, reject=None):
        self.calls, self.reject, self.commands = [], reject, []

    def call_autonomy(self, mode, row, col):
        self.calls.append((mode, row, col))
        if self.reject:
            return _Fut(False, self.reject)
        return _Fut(True, f"{mode} started")

    def call_cmd_wheels(self, l, r, ttl):
        self.commands.append((l, r, ttl))
        return True


@pytest.fixture
def client():
    state.armed = True
    state.ros_node = None
    state.current_lease = None
    state.autonomy_mode, state.autonomy_stage, state.autonomy_goal = "MANUAL", "IDLE", None
    state.autonomy_decisions, state.autonomy_last_decision = [], None
    state.maze_rows = state.maze_cols = 4
    state.pwm_l = state.pwm_r = 0
    with TestClient(app) as c:
        yield c
    state.ros_node = None
    state.maze_rows = state.maze_cols = 8   # don't leak into other test modules
    state.pose_row = state.pose_col = 0
    state.autonomy_mode, state.autonomy_stage, state.autonomy_goal = "MANUAL", "IDLE", None


def test_a_to_b_dispatched_to_brain_with_goal(client):
    node = FakeBrainNode()
    state.ros_node = node
    r = client.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 2, "col": 3}})
    assert r.status_code == 200, r.text
    assert node.calls == [("A_TO_B", 2, 3)]
    assert r.json()["goal"] == {"row": 2, "col": 3} and r.json()["stage"] == "NAVIGATING"


def test_escape_dispatched_without_goal(client):
    node = FakeBrainNode()
    state.ros_node = node
    r = client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert r.status_code == 200 and node.calls == [("ESCAPE", 0, 0)]
    assert r.json()["stage"] == "ESCAPING"


def test_out_of_bounds_goal_rejected_before_reaching_brain(client):
    node = FakeBrainNode()
    state.ros_node = node
    r = client.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 4, "col": 0}})
    assert r.status_code == 400 and "outside the 4x4 maze" in r.json()["detail"]
    assert node.calls == []


def test_brain_rejection_surfaces_message(client):
    state.ros_node = FakeBrainNode(reject="goal cell (1,1) outside 2x2 maze")
    r = client.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 1}})
    assert r.status_code == 400 and "outside 2x2" in r.json()["detail"]


def test_not_armed_without_a_car_link_is_503(client):
    """Start arms the car itself (owner decision 2026-12-09); with no bridge it cannot, and says so."""
    state.armed = False
    r = client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert r.status_code == 503 and "not connected" in r.json()["detail"]


def test_start_stops_wheels_and_manual_hands_back(client):
    node = FakeBrainNode()
    state.ros_node = node
    client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert node.commands[-1] == (0, 0, 0)
    r = client.post("/api/autonomy/start", json={"mode": "MANUAL"})
    assert r.status_code == 200 and node.calls[-1][0] == "MANUAL" and r.json()["stage"] == "IDLE"


def test_nonzero_teleop_takes_over_from_autonomy(client):
    node = FakeBrainNode()
    state.ros_node = node
    client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert state.autonomy_mode == "ESCAPE"
    client.post("/api/teleop/acquire", json={"client_id": "k"})
    r = client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.0, "client_id": "k", "ttl_ms": 300})
    assert r.status_code == 200
    assert node.calls[-1][0] == "MANUAL" and state.autonomy_mode == "MANUAL"


def test_brain_state_updates_pose_stage_and_ws_stream(client):
    with client.websocket_connect("/ws/maze") as ws:
        ws.receive_text()
        apply_brain_state({
            "state": "X", "stage": "NAVIGATING", "mode": "A_TO_B", "goal": {"row": 2, "col": 2},
            "turns_count": 1, "net_turn_degrees": 90, "explored_percent": 10.0,
            "pose": {"row": 1, "col": 2, "heading": 1, "heading_label": "E", "x": 0.875, "y": 0.525,
                     "theta": 0.0, "inside_maze": True},
            "maze": {"rows": 6, "cols": 5, "cell_size_m": 0.35}, "fault_reason": "",
        })
        # loop is captured at startup; the broadcast reaches the websocket
        msg = json.loads(ws.receive_text())
    assert msg["stage"] == "NAVIGATING" and msg["pose"]["col"] == 2 and msg["pose"]["heading_label"] == "E"
    assert state.maze_active is True and state.x == 0.875
    assert (state.maze_rows, state.maze_cols) == (6, 5)
    with client.websocket_connect("/ws/telemetry") as ws:
        frame = json.loads(ws.receive_text())
    assert frame["x"] == 0.875 and frame["pose"]["row"] == 1 and frame["autonomy"]["stage"] == "NAVIGATING"


def test_fault_reason_is_forwarded(client):
    apply_brain_state({"stage": "FAULT", "mode": "A_TO_B", "fault_reason": "TURN_R90 failed twice (TIMEOUT)"})
    j = client.get("/api/autonomy").json()
    assert j["stage"] == "FAULT" and "TIMEOUT" in j["fault_reason"]
    assert state.maze_active is False


def test_standalone_sim_reaches_goal(client):
    r = client.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 2}})
    assert r.status_code == 200
    t = time.time() + 5
    while time.time() < t and client.get("/api/autonomy").json()["stage"] != "ARRIVED":
        time.sleep(0.1)
    j = client.get("/api/autonomy").json()
    assert j["stage"] == "ARRIVED" and (j["pose"]["row"], j["pose"]["col"]) == (1, 2)


def test_link_lost_fault_is_shown_with_reason(client):
    apply_brain_state({"stage": "FAULT", "mode": "A_TO_B", "fault_reason": "link lost"})
    j = client.get("/api/autonomy").json()
    assert j["stage"] == "FAULT" and j["fault_reason"] == "link lost"


def test_brain_decisions_are_forwarded_and_legacy_payload_defaults(client):
    decision = {"seq": 3, "t_ms": 1234, "outcome": "MOVE", "action": "TURN_L90", "reason": "", "why": "turning left", "pose": {"r": 1, "c": 2, "h": 0}}
    apply_brain_state({"stage": "SCANNING", "mode": "SCAN", "decisions": [decision], "last_decision": decision})
    snapshot = client.get("/api/autonomy").json()
    assert snapshot["decisions"] == [decision]
    assert snapshot["last_decision"] == decision

    apply_brain_state({"stage": "SCANNING", "mode": "SCAN"})
    snapshot = client.get("/api/autonomy").json()
    assert snapshot["decisions"] == []
    assert snapshot["last_decision"] is None
