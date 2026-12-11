"""Owner UX 2026-12-09: Start arms the car itself, and the maze (rows, cols, cell size) is set from the apps."""
import json

import pytest
from fastapi.testclient import TestClient

import echomaze_ui_bridge.server as srv
from echomaze_ui_bridge.server import app, apply_robot_state, state


class _Fut:
    def __init__(self, success, message):
        self._r = type("R", (), {"success": success, "message": message})()

    def done(self):
        return True

    def result(self):
        return self._r


class Car:
    """Fake bridge + brain: ARM/DISARM obey the firmware latch and report back as telemetry would."""

    def __init__(self, fw_state="DISARMED", arm_ok=True):
        self.fw_state, self.arm_ok, self.calls = fw_state, arm_ok, []
        self.geom = {"rows": 4, "cols": 4, "inner_mm": 350.0, "wall_mm": 15.0, "pitch_mm": 365.0}

    def call_disarm(self):
        self.calls.append("DISARM")
        self.fw_state = "DISARMED"
        apply_robot_state("DISARMED")
        return _Fut(True, "disarmed")

    def call_arm(self):
        self.calls.append("ARM")
        if self.arm_ok and self.fw_state in ("DISARMED", "FAULT_LINK"):
            self.fw_state = "ARMED"
            apply_robot_state("ARMED")
            return _Fut(True, "armed")
        return _Fut(False, "ERROR(BAD_STATE)")

    def call_autonomy(self, mode, r, c):
        self.calls.append(mode)
        return _Fut(True, f"{mode} started")

    def call_configure(self, rows=0, cols=0, inner_mm=0.0, wall_mm=0.0):
        self.calls.append(("CONFIGURE", rows, cols, inner_mm, wall_mm))
        if rows <= 0:
            return _Fut(True, json.dumps(self.geom))
        if rows > 16 or inner_mm < 300:
            return _Fut(False, "inner size must be 300..600 mm")
        self.geom = {"rows": rows, "cols": cols, "inner_mm": inner_mm, "wall_mm": wall_mm,
                     "pitch_mm": inner_mm + wall_mm}
        return _Fut(True, json.dumps(self.geom))


@pytest.fixture
def client():
    def _make(car):
        apply_robot_state(car.fw_state if car else "DISARMED")
        state.state_hold = None
        state.autonomy_stage, state.autonomy_mode = "IDLE", "MANUAL"
        state.maze_rows = state.maze_cols = 4
        state.ros_node = car
        return TestClient(app)
    yield _make
    state.ros_node = None


@pytest.mark.parametrize(("fw_state", "expected"), [
    ("DISARMED", ["ARM", "ESCAPE"]),
    ("FAULT_LINK", ["ARM", "ESCAPE"]),                 # link fault: ARM directly, heading reference kept
    ("FAULT_ESTOP", ["DISARM", "ARM", "ESCAPE"]),      # the latch needs DISARM first; the Start tap is the operator
    ("ARMED", ["ESCAPE"]),
])
def test_start_arms_the_car_itself(client, fw_state, expected):
    car = Car(fw_state)
    with client(car) as c:
        r = c.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert r.status_code == 200, r.text
    assert car.calls == expected and state.armed


def test_start_fails_clearly_when_the_car_will_not_arm(client, monkeypatch):
    monkeypatch.setattr(srv, "ARM_CONFIRM_WAIT_S", 0.1)
    car = Car(arm_ok=False)
    with client(car) as c:
        r = c.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert r.status_code == 409 and "SCAN" not in car.calls


def test_manual_arms_so_the_arrows_work(client):
    car = Car()
    with client(car) as c:
        r = c.post("/api/autonomy/start", json={"mode": "MANUAL"})
    assert r.status_code == 200 and car.calls == ["ARM", "MANUAL"] and state.armed


def test_manual_still_hands_control_back_when_the_car_cannot_arm(client, monkeypatch):
    monkeypatch.setattr(srv, "ARM_CONFIRM_WAIT_S", 0.1)
    car = Car(arm_ok=False)
    with client(car) as c:
        r = c.post("/api/autonomy/start", json={"mode": "MANUAL"})
    assert r.status_code == 200 and "motors not armed" in r.json()["message"] and "MANUAL" in car.calls


def test_maze_config_round_trip(client):
    car = Car()
    with client(car) as c:
        assert c.get("/api/maze/config").json()["rows"] == 4
        r = c.post("/api/maze/config", json={"rows": 6, "cols": 5, "inner_mm": 400, "wall_mm": 12})
        assert r.status_code == 200, r.text
        assert r.json()["pitch_mm"] == 412
        snap = c.get("/api/autonomy").json()["maze"]
    assert (snap["rows"], snap["cols"]) == (6, 5)
    assert snap["cell_size_m"] == pytest.approx(0.4) and snap["cell_pitch_m"] == pytest.approx(0.412)
    assert car.calls[-1] == ("CONFIGURE", 6, 5, 400.0, 12.0)


def test_maze_config_rejection_is_400_and_changes_nothing(client):
    with client(Car()) as c:
        r = c.post("/api/maze/config", json={"rows": 4, "cols": 4, "inner_mm": 200, "wall_mm": 15})
        assert r.status_code == 400 and "300" in r.json()["detail"]
        assert c.get("/api/autonomy").json()["maze"]["rows"] == 4


def test_maze_config_without_brain_is_503(client):
    with client(None) as c:
        r = c.post("/api/maze/config", json={"rows": 4, "cols": 4, "inner_mm": 350, "wall_mm": 15})
    assert r.status_code == 503


# ---------- no switching limitations (owner 2026-12-09) ----------

class BusyCar(Car):
    """The brain refuses while the previous mode parks, then accepts."""

    def __init__(self, refusals, **kw):
        super().__init__(fw_state="ARMED", **kw)
        self.refusals = list(refusals)

    def call_autonomy(self, mode, r, c):
        self.calls.append(mode)
        if mode != "MANUAL" and self.refusals:
            return _Fut(False, self.refusals.pop(0))
        if mode == "MANUAL":
            state.autonomy_stage = "IDLE"
        return _Fut(True, f"{mode} started")

    def call_configure(self, rows=0, cols=0, inner_mm=0.0, wall_mm=0.0):
        if rows > 0 and self.refusals:
            self.calls.append(("CONFIGURE-REFUSED",))
            return _Fut(False, self.refusals.pop(0))
        return super().call_configure(rows, cols, inner_mm, wall_mm)


@pytest.mark.parametrize("refusal", [
    "Stop the current autonomous mode before starting Scan",
    "an agent motion is still executing; wait for it to finish before starting autonomy",
    "ARM the robot before starting Scan",
    "Stop scanning and wait for the robot to settle before changing modes",
])
def test_a_settling_previous_mode_is_retried_not_refused(client, monkeypatch, refusal):
    monkeypatch.setattr(srv, "MODE_SWITCH_POLL_S", 0.0)
    car = BusyCar([refusal, refusal])
    with client(car) as c:
        r = c.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert r.status_code == 200, r.text
    assert car.calls.count("SCAN") == 3


def test_scan_during_escape_stops_escape_first(client, monkeypatch):
    monkeypatch.setattr(srv, "MODE_SWITCH_POLL_S", 0.0)
    car = BusyCar([])
    with client(car) as c:
        state.autonomy_stage, state.autonomy_mode = "ESCAPING", "ESCAPE"
        r = c.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert r.status_code == 200, r.text
    assert car.calls == ["MANUAL", "SCAN"]


def test_a_real_refusal_is_not_retried(client, monkeypatch):
    monkeypatch.setattr(srv, "MODE_SWITCH_POLL_S", 0.0)
    car = BusyCar(["Target unreachable through the confirmed scan openings"])
    with client(car) as c:
        r = c.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 1}})
    assert r.status_code == 400 and "unreachable" in r.json()["detail"]
    assert car.calls.count("A_TO_B") == 1


def test_changing_the_maze_during_a_run_stops_the_run_then_applies_it(client, monkeypatch):
    monkeypatch.setattr(srv, "MODE_SWITCH_POLL_S", 0.0)
    car = BusyCar(["stop the current run before changing the maze"])
    with client(car) as c:
        state.autonomy_stage, state.autonomy_mode = "NAVIGATING", "A_TO_B"
        r = c.post("/api/maze/config", json={"rows": 5, "cols": 6, "inner_mm": 400, "wall_mm": 12})
    assert r.status_code == 200, r.text
    assert car.calls[0] == "MANUAL" and ("CONFIGURE-REFUSED",) in car.calls
    assert (r.json()["rows"], r.json()["cols"]) == (5, 6)
