"""d1 single motion path (firmware only), d2 firmware state -> status, d3 E-STOP -> FAULT_ESTOP + zero PWM."""
import json
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from echomaze_ui_bridge.server import app, state
from echomaze_ui_bridge.ui_bridge_node import EchoMazeUiBridgeNode


class FakeNode:
    def __init__(self, arm_success=True, estop_success=True, disarm_success=True):
        self.wheels = []
        self.cmd_vel_calls = 0
        self.arm_success = arm_success
        self.estop_success = estop_success
        self.disarm_success = disarm_success

    def call_cmd_wheels(self, l, r, ttl):
        self.wheels.append((l, r, ttl))
        return True

    def publish_cmd_vel(self, vx, wz):      # must NEVER be used any more
        self.cmd_vel_calls += 1

    def call_estop(self):
        msg = "ESTOP command transmitted" if self.estop_success else "ESTOP transmission failed"
        return _Fut(self.estop_success, msg)

    def call_disarm(self):
        msg = "Disarm command transmitted" if self.disarm_success else "Disarm transmission failed"
        return _Fut(self.disarm_success, msg)

    def call_arm(self):
        message = "Arm command transmitted" if self.arm_success else "firmware 2.1 is incompatible; require protocol 2.2 or newer"
        return _Fut(self.arm_success, message)


class _Fut:
    def __init__(self, success, message):
        self._r = type("R", (), {"success": success, "message": message})()

    def done(self):
        return True

    def result(self):
        return self._r


@pytest.fixture
def client():
    state.armed = True
    state.robot_state = "ARMED"
    state.state_hold = None
    state.current_lease = None
    state.pwm_l = state.pwm_r = 0
    state.autonomy_mode, state.autonomy_stage = "MANUAL", "IDLE"
    state.ros_node = FakeNode()
    with TestClient(app) as c:
        yield c
    state.ros_node = None


def _ws_send(c, payload):
    with c.websocket_connect("/ws/teleop") as ws:
        ws.send_text(json.dumps(payload))
        return json.loads(ws.receive_text())


def test_ws_teleop_goes_through_firmware_wheels_with_ttl_never_cmd_vel(client):
    r = _ws_send(client, {"vx": 0.25, "wz": 0.0, "ttl_ms": 150})
    assert r["status"] == "OK" and r["pwm_l"] > 0
    assert state.ros_node.wheels[0] == (r["pwm_l"], r["pwm_r"], 150)
    assert state.ros_node.cmd_vel_calls == 0
    time.sleep(0.4)  # TTL watchdog zeroes wheels again
    assert state.ros_node.wheels[-1] == (0, 0, 0)
    assert state.ros_node.cmd_vel_calls == 0


def test_ws_teleop_enforces_lease_like_rest(client):
    assert client.post("/api/teleop/acquire", json={"client_id": "owner", "duration_ms": 2000}).status_code == 200
    r = _ws_send(client, {"vx": 0.3, "wz": 0.0, "client_id": "thief"})
    assert r["status"] == 409 and "lease" in r["error"].lower()
    r = _ws_send(client, {"vx": 0.3, "wz": 0.0})                      # anonymous while a lease is held
    assert r["status"] == 409
    assert state.ros_node.wheels == []                                # nothing reached the firmware
    r = _ws_send(client, {"vx": 0.3, "wz": 0.0, "client_id": "owner", "ttl_ms": 5000})
    assert r["status"] == "OK"
    assert state.ros_node.wheels[0][2] <= 2000                        # TTL capped by remaining lease


def test_arm_rejects_incompatible_firmware_and_does_not_claim_armed(client):
    state.ros_node = FakeNode(arm_success=False)
    response = client.post("/api/arm")
    assert response.status_code == 409
    assert "firmware 2.1 is incompatible" in response.json()["detail"]
    assert state.armed is False and state.robot_state == "DISARMED"


def test_ws_teleop_rejects_expired_lease_and_bad_frames(client):
    client.post("/api/teleop/acquire", json={"client_id": "owner", "duration_ms": 100})
    time.sleep(0.25)
    assert _ws_send(client, {"vx": 0.3, "wz": 0, "client_id": "owner"})["status"] == 409
    assert _ws_send(client, {"vx": "x", "wz": 0})["status"] == 400
    assert _ws_send(client, {"vx": 0.1, "wz": 0, "ttl_ms": 999999})["status"] == 400
    assert all(w == (0, 0, 0) for w in state.ros_node.wheels)   # only lease-expiry stops, no motion


def test_rest_teleop_also_never_uses_cmd_vel(client):
    client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.1, "ttl_ms": 100})
    client.post("/api/disarm")
    assert state.ros_node.cmd_vel_calls == 0


def test_node_has_no_cmd_vel_publisher_api():
    assert not hasattr(EchoMazeUiBridgeNode, "publish_cmd_vel")


def _robot_state(value):
    EchoMazeUiBridgeNode._on_robot_state(SimpleNamespace(), SimpleNamespace(data=value))


@pytest.mark.parametrize("fw", ["DISARMED", "FAULT_LINK", "FAULT_SENSOR", "FAULT_ESTOP"])
def test_firmware_disarm_or_fault_propagates_to_status_and_telemetry(client, fw):
    assert client.get("/api/status").json()["armed"] is True
    client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.0, "ttl_ms": 3000})
    assert state.pwm_l > 0
    _robot_state(fw)                      # e.g. battery sag below 7.0 V -> firmware disarms
    s = client.get("/api/status").json()
    assert s["armed"] is False and s["robot_state"] == fw
    with client.websocket_connect("/ws/telemetry") as ws:
        f = json.loads(ws.receive_text())
    assert f["state"] == fw and f["pwm_l"] == 0 and f["pwm_r"] == 0


def test_firmware_armed_state_propagates(client):
    _robot_state("DISARMED")
    _robot_state("ARMED")
    assert client.get("/api/status").json()["armed"] is True


def test_estop_latches_fault_estop_with_zero_pwm_immediately(client):
    client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.0, "ttl_ms": 3000})
    assert client.post("/api/estop").json()["estopped"] is True
    with client.websocket_connect("/ws/telemetry") as ws:
        f = json.loads(ws.receive_text())
    assert f["state"] == "FAULT_ESTOP" and f["pwm_l"] == 0 and f["pwm_r"] == 0
    # a teleop frame after E-STOP cannot move the robot
    r = client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.0, "ttl_ms": 300}).json()
    assert r["pwm_l"] == 0 and r["pwm_r"] == 0


def test_disarm_ack_is_immediate_and_stale_armed_telemetry_is_ignored(client, monkeypatch):
    import echomaze_ui_bridge.server as srv
    monkeypatch.setattr(srv, "ARM_CONFIRM_WAIT_S", 0.1)
    assert client.post("/api/disarm").status_code == 200
    _robot_state("ARMED")                      # telemetry frame that was already in flight
    s = client.get("/api/status").json()
    assert s["armed"] is False and s["robot_state"] == "DISARMED"
    # Start must not trust the stale frame: it arms the car itself and waits for fresh telemetry.
    r = client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert r.status_code == 504 and "did not arm" in r.json()["detail"]


def test_arm_transmission_requires_firmware_telemetry_to_confirm_state(client):
    state.armed = False
    state.robot_state = "DISARMED"
    res = client.post("/api/arm")
    assert res.status_code == 200
    assert res.json()["transmitted"] is True
    # APPS008: Transmission alone does not invent armed state without firmware telemetry
    assert client.get("/api/status").json()["armed"] is False
    # When firmware telemetry confirms ARMED
    _robot_state("ARMED")
    assert client.get("/api/status").json()["armed"] is True


def test_fault_always_overrides_and_disarm_hold_rejects_stale_in_flight_telemetry(client):
    _robot_state("ARMED")
    assert client.get("/api/status").json()["armed"] is True

    # Real fault wins immediately
    _robot_state("FAULT_LINK")
    assert client.get("/api/status").json()["armed"] is False

    # Disarm sets local stop and DISARMED hold, rejecting late in-flight ARMED frame
    _robot_state("ARMED")
    client.post("/api/disarm")
    assert client.get("/api/status").json()["armed"] is False
    _robot_state("ARMED")  # Stale in-flight frame arrives right after disarm
    assert client.get("/api/status").json()["armed"] is False
    assert client.get("/api/status").json()["robot_state"] == "DISARMED"

    # Hold elapsed: firmware telemetry is accepted again
    state.state_hold = ("DISARMED", time.monotonic() - 0.1)
    _robot_state("ARMED")
    assert client.get("/api/status").json()["armed"] is True


def test_estop_rejects_with_503_when_service_unavailable(client):
    class UnavailableNode(FakeNode):
        def call_estop(self):
            return None

    state.ros_node = UnavailableNode()
    state.armed = True
    client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.0, "ttl_ms": 3000})
    assert state.pwm_l > 0

    response = client.post("/api/estop")
    assert response.status_code == 503
    assert "ESTOP service unavailable" in response.json()["detail"]
    # Local stop inhibition and safety state must still be applied
    assert state.armed is False
    assert state.robot_state == "FAULT_ESTOP"
    assert (state.pwm_l, state.pwm_r) == (0, 0)


def test_estop_rejects_with_503_when_service_fails(client):
    state.ros_node = FakeNode(estop_success=False)
    state.armed = True
    response = client.post("/api/estop")
    assert response.status_code == 503
    assert "ESTOP command rejected" in response.json()["detail"]
    assert state.armed is False
    assert state.robot_state == "FAULT_ESTOP"
    assert (state.pwm_l, state.pwm_r) == (0, 0)


def test_estop_rejects_with_504_on_timeout(client):
    class TimeoutFut:
        def done(self): return False
    class TimeoutNode(FakeNode):
        def call_estop(self):
            return TimeoutFut()

    state.ros_node = TimeoutNode()
    response = client.post("/api/estop")
    assert response.status_code == 504
    assert "Timed out" in response.json()["detail"]
    assert state.armed is False
    assert state.robot_state == "FAULT_ESTOP"
    assert (state.pwm_l, state.pwm_r) == (0, 0)


def test_disarm_rejects_with_503_when_service_unavailable(client):
    class UnavailableNode(FakeNode):
        def call_disarm(self):
            return None

    state.ros_node = UnavailableNode()
    state.armed = True
    response = client.post("/api/disarm")
    assert response.status_code == 503
    assert "DISARM service unavailable" in response.json()["detail"]
    assert state.armed is False
    assert state.robot_state == "DISARMED"
    assert (state.pwm_l, state.pwm_r) == (0, 0)


def test_disarm_rejects_with_503_when_service_fails(client):
    state.ros_node = FakeNode(disarm_success=False)
    state.armed = True
    response = client.post("/api/disarm")
    assert response.status_code == 503
    assert "DISARM command rejected" in response.json()["detail"]
    assert state.armed is False
    assert state.robot_state == "DISARMED"
    assert (state.pwm_l, state.pwm_r) == (0, 0)


def test_disarm_rejects_with_504_on_timeout(client):
    class TimeoutFut:
        def done(self): return False
    class TimeoutNode(FakeNode):
        def call_disarm(self):
            return TimeoutFut()

    state.ros_node = TimeoutNode()
    response = client.post("/api/disarm")
    assert response.status_code == 504
    assert "Timed out" in response.json()["detail"]
    assert state.armed is False
    assert state.robot_state == "DISARMED"
    assert (state.pwm_l, state.pwm_r) == (0, 0)
