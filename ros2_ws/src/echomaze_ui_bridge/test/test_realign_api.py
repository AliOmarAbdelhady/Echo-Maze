"""POST /api/brain/realign ('Place robot'): fail closed, never disarms (always armed), truthful about refusals."""
import pytest
from fastapi.testclient import TestClient

from echomaze_ui_bridge.server import app, state


class _Fut:
    def __init__(self, success, message, done=True):
        self._done = done
        self._r = type("R", (), {"success": success, "message": message})()

    def done(self):
        return self._done

    def result(self):
        return self._r


class RealignNode:
    def __init__(self, reply=None, unavailable=False, hang=False):
        self.calls, self.reply, self.unavailable, self.hang = [], reply or (True, "placed at (1,2) facing E; pick a mission"), unavailable, hang

    def call_realign(self, r, c, h):
        self.calls.append((r, c, h))
        if self.unavailable:
            return None
        return _Fut(*self.reply, done=not self.hang)


@pytest.fixture
def make_client():
    def _make(node):
        state.armed, state.robot_state, state.state_hold = False, "DISARMED", None
        state.maze_rows = state.maze_cols = 8
        state.ros_node = node
        return TestClient(app)
    yield _make
    state.ros_node = None


BODY = {"start_row": 1, "start_col": 2, "start_heading": 1}


def test_success_calls_brain_and_returns_new_pose(make_client):
    node = RealignNode()
    with make_client(node) as c:
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 200, r.text
    assert node.calls == [(1, 2, 1)]
    j = r.json()
    assert j["status"] == "OK" and j["pose"]["row"] == 1 and j["pose"]["col"] == 2 and j["pose"]["heading_label"] == "E"
    assert j["mode"] == "MANUAL" and "diagnostics" in j


def test_no_ros_node_is_503_and_changes_nothing(make_client):
    with make_client(None) as c:
        state.pose_row = 5
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 503 and "ROS node absent" in r.json()["detail"] and state.pose_row == 5


def test_brain_service_unavailable_is_503(make_client):
    with make_client(RealignNode(unavailable=True)) as c:
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 503 and "not available" in r.json()["detail"]


def test_brain_timeout_is_504(make_client, monkeypatch):
    import echomaze_ui_bridge.server as srv
    orig = srv._await_ros_future

    async def fast(fut, timeout_s=4.0):
        return await orig(fut, timeout_s=0.2)
    monkeypatch.setattr(srv, "_await_ros_future", fast)
    with make_client(RealignNode(hang=True)) as c:
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 504


def test_armed_car_is_placed_without_disarming(make_client):
    """Owner decision 2026-12-09: the car is always armed; Place never disarms it."""
    node = RealignNode()
    disarms = []
    node.call_disarm = lambda: disarms.append(1) or _Fut(True, "disarmed")
    with make_client(node) as c:
        state.armed, state.robot_state = True, "ARMED"
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 200, r.text
    assert disarms == [] and node.calls == [(1, 2, 1)] and state.armed is True


def test_a_run_still_stopping_is_retried_until_the_brain_accepts(make_client):
    node = RealignNode()
    replies = [(False, "realign refused: a run is still stopping; try again in a moment"),
               (False, "realign refused: no fresh heading from the car yet; try again in a moment")]
    orig = node.call_realign
    node.call_realign = lambda r, c, h: _Fut(*replies.pop(0)) if replies else orig(r, c, h)
    with make_client(node) as c:
        state.armed, state.robot_state = True, "ARMED"
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 200, r.text and replies == []


def test_place_after_an_estop_re_arms_first(make_client, monkeypatch):
    import echomaze_ui_bridge.server as srv
    node = RealignNode()
    sent = []

    async def fake_disarm():
        sent.append("DISARM")

    async def fake_arm():
        sent.append("ARM")
        state.armed, state.robot_state = True, "ARMED"
    monkeypatch.setattr(srv, "post_disarm", fake_disarm)
    monkeypatch.setattr(srv, "post_arm", fake_arm)
    node.call_arm = lambda: None
    with make_client(node) as c:
        state.armed, state.robot_state = False, "FAULT_ESTOP"
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 200, r.text
    assert sent == ["DISARM", "ARM"] and node.calls == [(1, 2, 1)]


def test_brain_refusal_is_409_with_its_message(make_client, monkeypatch):
    import echomaze_ui_bridge.server as srv
    monkeypatch.setattr(srv, "PLACE_STOP_WAIT_S", 0.0)
    with make_client(RealignNode(reply=(False, "realign refused: the car is FAULT_ESTOP; wait until it is connected"))) as c:
        r = c.post("/api/brain/realign", json=BODY)
    assert r.status_code == 409 and "FAULT_ESTOP" in r.json()["detail"]


@pytest.mark.parametrize("body", [
    {"start_row": 1, "start_col": 2, "start_heading": 4},
    {"start_row": 1, "start_col": 2, "start_heading": -1},
    {"start_row": 8, "start_col": 0, "start_heading": 0},
    {"start_row": 0, "start_col": -1, "start_heading": 0},
    {"start_row": "x", "start_col": 0, "start_heading": 0},
    {},
])
def test_bad_input_is_400_and_never_reaches_the_brain(make_client, body):
    node = RealignNode()
    with make_client(node) as c:
        r = c.post("/api/brain/realign", json=body)
    assert r.status_code == 400 and r.json()["detail"] and node.calls == []


def test_brain_diagnostics_are_surfaced_in_autonomy_state(make_client):
    from echomaze_ui_bridge.server import apply_brain_state
    with make_client(RealignNode()) as c:
        apply_brain_state({"travel_corrections": 3, "travel_unverified": 2, "front_check_failures": 0,
                           "realign_count": 1, "heading_frame_valid": False})
        d = c.get("/api/autonomy").json()["diagnostics"]
    assert d["travel_corrections"] == 3 and d["heading_frame_valid"] is False
