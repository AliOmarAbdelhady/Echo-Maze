"""Gateway contract for the real brain's full-scan mode."""

from concurrent.futures import Future
import threading
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from echomaze_ui_bridge import server


class ScanBrain:
    def __init__(self):
        self.calls = []
        self.stop_reply = "SCAN_STOPPING"

    def call_autonomy(self, mode, row, col):
        self.calls.append((mode, row, col))
        future = Future()
        message = self.stop_reply if mode == "SCAN_STOP" else f"{mode} accepted"
        future.set_result(SimpleNamespace(success=True, message=message))
        return future


@pytest.fixture
def scan_api(monkeypatch):
    state = server.BridgeState()
    brain = ScanBrain()
    state.armed = True
    state.ros_node = brain
    monkeypatch.setattr(server, "state", state)
    monkeypatch.setattr(server, "SCAN_SWITCH_TIMEOUT_S", 0.3)
    with TestClient(server.app) as client:
        yield client, state, brain


def test_scan_start_dispatches_to_the_brain(scan_api):
    client, _, brain = scan_api

    response = client.post("/api/autonomy/start", json={"mode": "SCAN"})

    assert response.status_code in (200, 202), response.text
    assert brain.calls == [("SCAN", 0, 0)]
    assert response.json()["mode"] == "SCAN"


def test_scan_start_needs_a_car_it_can_arm(scan_api):
    """Start arms the car itself (owner decision 2026-12-09); without an ARM path the scan never starts."""
    client, state, brain = scan_api
    state.armed = False

    response = client.post("/api/autonomy/start", json={"mode": "SCAN"})

    assert response.status_code == 503, response.text
    assert "not connected" in response.json()["detail"]
    assert brain.calls == []


def test_scan_start_refuses_absent_brain(scan_api):
    client, state, _ = scan_api
    state.ros_node = None

    response = client.post("/api/autonomy/start", json={"mode": "SCAN"})

    assert response.status_code == 503, response.text
    assert "service is not available" in response.json()["detail"]


def test_scan_stop_dispatches_scan_stop_to_brain(scan_api):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCANNING"

    response = client.post("/api/autonomy/stop")

    assert response.status_code in (200, 202), response.text
    assert brain.calls == [("SCAN_STOP", 0, 0)]
    data = response.json()
    assert data["stage"] == "SCAN_STOPPING"
    assert data["mode"] == "SCAN"
    assert state.armed is True


def test_scan_stop_refuses_absent_brain(scan_api):
    client, state, _ = scan_api
    state.ros_node = None

    response = client.post("/api/autonomy/stop")

    assert response.status_code == 503, response.text
    assert "service is not available" in response.json()["detail"]


def test_scan_stopping_blocks_new_scan_or_a_to_b(scan_api):
    client, state, brain = scan_api
    state.autonomy_stage = "SCAN_STOPPING"

    # Blocked for new scan
    resp_scan = client.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert resp_scan.status_code == 409, resp_scan.text
    assert "stop in progress" in resp_scan.json()["detail"].lower()

    # Blocked for A_TO_B
    resp_ab = client.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 1}})
    assert resp_ab.status_code == 409, resp_ab.text
    assert "stop in progress" in resp_ab.json()["detail"].lower()
    assert brain.calls == []


def test_scan_stopping_blocks_manual_movement(scan_api):
    client, state, brain = scan_api
    state.autonomy_stage = "SCAN_STOPPING"

    response = client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.0})
    assert response.status_code == 409, response.text
    assert "stop in progress" in response.json()["detail"].lower()


def test_scan_snapshot_includes_scan_object(scan_api):
    client, state, _ = scan_api
    scan_data = {
        "coverage_pct": 50.0,
        "frontier_count": 1,
        "reachable_cells": 6,
        "surveyed_cells": 3,
        "known_edges": 12,
        "wall_edges": 5,
        "unreachable_cells": None,
        "unreachable_edges": None,
        "reason": None,
    }
    server.apply_brain_state({"scan": scan_data, "mode": "SCAN", "stage": "SCANNING"})
    assert state.autonomy_scan == scan_data

    resp = client.get("/api/autonomy")
    assert resp.status_code == 200
    assert resp.json()["scan"] == scan_data


def test_http_brain_state_ordering_scan_stopping_ignores_stale_scanning(scan_api):
    client, state, _ = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCAN_STOPPING"

    server.apply_brain_state({"stage": "SCANNING", "mode": "SCAN"})
    assert state.autonomy_stage == "SCAN_STOPPING"

    server.apply_brain_state({"stage": "SCAN_PAUSED", "mode": "SCAN"})
    assert state.autonomy_stage == "SCAN_PAUSED"


def test_scan_stop_does_not_disarm_or_estop(scan_api):
    client, state, brain = scan_api
    state.armed = True
    state.robot_state = "ARMED"
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCANNING"

    client.post("/api/autonomy/stop")

    assert state.armed is True
    assert state.robot_state == "ARMED"
    assert "DISARMED" not in state.robot_state


def test_scan_path_forwarded_in_snapshot(scan_api):
    client, state, _ = scan_api
    path_data = [{"row": 0, "col": 0}, {"row": 0, "col": 1}, {"row": 1, "col": 1}]
    server.apply_brain_state({"scan_path": path_data, "mode": "SCAN", "stage": "SCAN_COMPLETE"})

    assert state.autonomy_scan_path == path_data
    resp = client.get("/api/autonomy")
    assert resp.status_code == 200
    assert resp.json()["scan_path"] == path_data


def test_scan_stop_message_reflects_brain_stage(scan_api):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCANNING"

    # Simulate brain returning SCAN_PAUSED in message
    def call_autonomy_paused(mode, row, col):
        from concurrent.futures import Future
        from types import SimpleNamespace
        fut = Future()
        fut.set_result(SimpleNamespace(success=True, message="SCAN_PAUSED"))
        return fut

    brain.call_autonomy = call_autonomy_paused
    resp = client.post("/api/autonomy/stop")
    assert resp.status_code in (200, 202)
    assert resp.json()["stage"] == "SCAN_PAUSED"


def test_scan_start_preserves_scan_complete_when_already_complete_message(scan_api):
    client, state, brain = scan_api

    def call_already_complete(mode, row, col):
        from concurrent.futures import Future
        from types import SimpleNamespace
        fut = Future()
        fut.set_result(SimpleNamespace(success=True, message="Scan already complete"))
        return fut

    brain.call_autonomy = call_already_complete
    resp = client.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert resp.status_code in (200, 202)
    assert resp.json()["stage"] == "SCAN_COMPLETE"
    assert state.autonomy_stage == "SCAN_COMPLETE"


def test_scan_start_preserves_newer_terminal_state_arrived_during_call(scan_api):
    client, state, brain = scan_api
    state.autonomy_stage = "SCAN_COMPLETE"

    # Brain returns standard started message, but terminal state already arrived
    resp = client.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert resp.status_code in (200, 202)
    assert resp.json()["stage"] == "SCAN_COMPLETE"
    assert state.autonomy_stage == "SCAN_COMPLETE"


def test_scan_stop_late_stopping_ack_does_not_regress_paused_or_fault(scan_api):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCAN_PAUSED"

    def call_late_stopping(mode, row, col):
        from concurrent.futures import Future
        from types import SimpleNamespace
        fut = Future()
        fut.set_result(SimpleNamespace(success=True, message="SCAN_STOPPING"))
        return fut

    brain.call_autonomy = call_late_stopping
    resp = client.post("/api/autonomy/stop")
    assert resp.status_code in (200, 202)
    assert resp.json()["stage"] == "SCAN_PAUSED"
    assert state.autonomy_stage == "SCAN_PAUSED"

    # Also test FAULT preservation
    state.autonomy_stage = "FAULT"
    resp = client.post("/api/autonomy/stop")
    assert resp.status_code in (200, 202)
    assert resp.json()["stage"] == "FAULT"
    assert state.autonomy_stage == "FAULT"


# --- One-tap mode switching mid-scan (docs/USABILITY-FIX-PLAN.md #3) ---------------------------

@pytest.mark.parametrize("request_body, expected_stage", [
    ({"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 1}}, "NAVIGATING"),
    ({"mode": "ESCAPE"}, "ESCAPING"),
    ({"mode": "MANUAL"}, "IDLE"),
])
def test_new_mode_while_scanning_stops_the_scan_then_starts(scan_api, request_body, expected_stage):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCANNING"
    brain.stop_reply = "SCAN_PAUSED"  # the brain parked at once

    response = client.post("/api/autonomy/start", json=request_body)

    assert response.status_code in (200, 202), response.text
    assert brain.calls[0] == ("SCAN_STOP", 0, 0)
    assert brain.calls[1][0] == request_body["mode"]
    assert response.json()["stage"] == expected_stage
    assert state.armed is True


def test_new_mode_during_scan_stopping_waits_for_the_park(scan_api):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCAN_STOPPING"
    parked = threading.Timer(0.1, lambda: server.apply_brain_state({"stage": "SCAN_PAUSED", "mode": "SCAN"}))
    parked.start()

    response = client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    parked.join()

    assert response.status_code in (200, 202), response.text
    assert brain.calls == [("ESCAPE", 0, 0)]
    assert response.json()["stage"] == "ESCAPING"


def test_drive_while_scanning_asks_the_scan_to_park(scan_api):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCANNING"
    brain.stop_reply = "SCAN_PAUSED"  # the brain parked at once

    response = client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.0})

    assert response.status_code == 409, response.text
    assert brain.calls == [("SCAN_STOP", 0, 0)]
    assert state.autonomy_stage == "SCAN_PAUSED"
    # The next drive command (stick still held) drives.
    assert client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.0}).status_code == 200


def test_rescan_while_scanning_does_not_stop_it(scan_api):
    client, state, brain = scan_api
    state.autonomy_mode = "SCAN"
    state.autonomy_stage = "SCANNING"

    response = client.post("/api/autonomy/start", json={"mode": "SCAN"})

    assert response.status_code in (200, 202), response.text
    assert brain.calls == [("SCAN", 0, 0)]
