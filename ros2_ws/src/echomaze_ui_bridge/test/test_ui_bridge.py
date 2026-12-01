"""
test_ui_bridge.py
~~~~~~~~~~~~~~~~~
Unit tests for FastAPI UI bridge server:
- Status & mode toggle
- Arm / Disarm & immediate PWM cutoff
- Teleop differential drive calculation & bounds
- Teleop lease arbitration (expiry, contention 409)
- JSON schema conformance
"""

import time
import asyncio
import httpx
import pytest
from fastapi.testclient import TestClient

from echomaze_ui_bridge.server import app, state


@pytest.fixture
def client():
    # Reset state
    state.armed = False
    state.robot_state = "DISARMED"
    state.state_hold = None
    state.pwm_l = 0
    state.pwm_r = 0
    state.current_lease = None
    state.source = "SIMULATION"
    state.ros_node = None
    state.map_payload = None
    state.teleop_command_generation = 0
    state.teleop_command_expires_at_ms = 0
    return TestClient(app)


def test_status_endpoint(client):
    r = client.get("/api/status")
    assert r.status_code == 200
    data = r.json()
    assert data["source"] == "SIMULATION"
    assert data["armed"] is False
    assert data["telemetry_rate_hz"] == 20.0


def test_absent_ros_node_fails_closed(client):
    state.ros_node = None
    r_arm = client.post("/api/arm")
    assert r_arm.status_code == 503
    assert "Bridge ROS node absent" in r_arm.json()["detail"]

    r_disarm = client.post("/api/disarm")
    assert r_disarm.status_code == 503
    assert "Bridge ROS node absent" in r_disarm.json()["detail"]

    r_estop = client.post("/api/estop")
    assert r_estop.status_code == 503
    assert "Bridge ROS node absent" in r_estop.json()["detail"]


def test_arm_disarm_lifecycle(client):
    class LifecycleNode:
        def call_arm(self):
            fut = asyncio.get_event_loop().create_future()
            fut.set_result(type("Res", (), {"success": True, "message": "Arm command transmitted"})())
            return fut

        def call_disarm(self):
            fut = asyncio.get_event_loop().create_future()
            fut.set_result(type("Res", (), {"success": True, "message": "Disarm command transmitted"})())
            return fut

    state.ros_node = LifecycleNode()
    r_arm = client.post("/api/arm")
    assert r_arm.status_code == 200
    assert r_arm.json()["transmitted"] is True
    # In EchoMaze v2.2, arm transmission does not invent armed state; telemetry sets state
    from echomaze_ui_bridge.server import apply_robot_state
    apply_robot_state("ARMED")
    assert client.get("/api/status").json()["armed"] is True

    # Send teleop command to set non-zero PWM
    r_tel = client.post("/ws/teleop", json={"vx": 0.3, "wz": 0.0})
    assert r_tel.status_code == 200
    assert state.pwm_l > 0

    # Disarm must immediately zero PWMs
    r_disarm = client.post("/api/disarm")
    assert r_disarm.status_code == 200
    assert r_disarm.json()["local_stopped"] is True
    assert client.get("/api/status").json()["armed"] is False
    assert state.pwm_l == 0
    assert state.pwm_r == 0


def test_estop_uses_ros_safety_service_and_clears_outputs(client):
    class FakeRosNode:
        called = False

        def call_estop(self):
            self.called = True
            class _Fut:
                def done(self): return True
                def result(self):
                    return type("Res", (), {"success": True, "message": "ESTOP command transmitted"})()
            return _Fut()

    ros_node = FakeRosNode()
    state.ros_node = ros_node
    state.armed = True
    state.pwm_l = 90
    state.pwm_r = -75

    response = client.post("/api/estop")

    assert response.status_code == 200
    assert response.json()["estopped"] is True
    assert ros_node.called is True
    assert state.armed is False
    assert (state.pwm_l, state.pwm_r) == (0, 0)


def test_maze_start_and_stop_dispatch_to_brain_services(client):
    class FakeRosNode:
        calls = []

        def call_maze_start(self):
            self.calls.append("start")

        def call_maze_stop(self):
            self.calls.append("stop")

    ros_node = FakeRosNode()
    state.ros_node = ros_node
    assert client.post("/ws/maze", json={"algorithm": "FLOOD_FILL", "active": True}).status_code == 200
    assert client.post("/ws/maze", json={"algorithm": "FLOOD_FILL", "active": False}).status_code == 200
    assert ros_node.calls == ["start", "stop"]


def test_ros_occupancy_grid_map_is_served(client):
    state.map_payload = {"width": 2, "height": 2, "resolution": 0.35, "origin": {"x": 0, "y": 0, "theta": 0}, "data": [0, 100, -1, 0]}
    response = client.get("/api/map")
    assert response.status_code == 200
    assert response.json()["data"] == [0, 100, -1, 0]


def test_map_and_maze_websockets_cleanup_after_client_disconnect():
    with TestClient(app) as test_client:
        with test_client.websocket_connect("/ws/maze"):
            pass
        with test_client.websocket_connect("/ws/map"):
            pass
    assert state.maze_clients == set()
    assert state.map_clients == set()


def test_teleop_ttl_is_passed_to_firmware_and_stops_wheels():
    async def scenario():
        class FakeRosNode:
            def __init__(self):
                self.commands = []

            def call_cmd_wheels(self, left, right, ttl_ms):
                self.commands.append((left, right, ttl_ms))

        ros_node = FakeRosNode()
        state.ros_node = ros_node
        state.armed = True
        state.current_lease = None
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url="http://test") as client:
            response = await client.post("/ws/teleop", json={"vx": 0.2, "wz": 0, "ttl_ms": 150})
            assert response.status_code == 200
            assert ros_node.commands[0] == (102, 102, 150)
            await asyncio.sleep(0.22)
        assert (state.pwm_l, state.pwm_r) == (0, 0)
        assert ros_node.commands[-1] == (0, 0, 0)

    asyncio.run(scenario())


def test_lease_expiry_caps_firmware_ttl_and_stops_wheels():
    async def scenario():
        class FakeRosNode:
            def __init__(self):
                self.commands = []

            def call_cmd_wheels(self, left, right, ttl_ms):
                self.commands.append((left, right, ttl_ms))

        ros_node = FakeRosNode()
        state.ros_node = ros_node
        state.armed = True
        state.current_lease = None
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url="http://test") as client:
            acquired = await client.post("/api/teleop/acquire", json={"client_id": "short_owner", "duration_ms": 180})
            assert acquired.status_code == 200
            response = await client.post("/ws/teleop", json={
                "vx": 0.2, "wz": 0, "client_id": "short_owner", "ttl_ms": 4000,
            })
            assert response.status_code == 200
            assert 100 <= ros_node.commands[0][2] <= 180
            await asyncio.sleep(0.26)
        assert state.current_lease is None
        assert (state.pwm_l, state.pwm_r) == (0, 0)
        assert ros_node.commands[-1] == (0, 0, 0)

    asyncio.run(scenario())


def test_mode_toggle_and_set(client):
    r_toggle = client.post("/api/mode/toggle")
    assert r_toggle.status_code == 200
    assert r_toggle.json()["source"] == "REAL_HARDWARE"

    r_set = client.post("/api/mode", json={"source": "SIMULATION", "port": "127.0.0.1:5000"})
    assert r_set.status_code == 200
    assert r_set.json()["source"] == "SIMULATION"


def test_teleop_lease_concurrency_and_expiry(client):
    # 1. Acquire lease
    r1 = client.post("/api/teleop/acquire", json={"client_id": "client_A", "duration_ms": 150})
    assert r1.status_code == 200
    assert r1.json()["granted"] is True

    # 2. Contention from client B -> 409 Conflict
    r2 = client.post("/api/teleop/acquire", json={"client_id": "client_B", "duration_ms": 500})
    assert r2.status_code == 409
    assert r2.json()["granted"] is False
    assert r2.json()["current_owner"] == "client_A"

    # 3. Unauthorized release from client B
    r_rel = client.post("/api/teleop/release", json={"client_id": "client_B"})
    assert r_rel.status_code == 200
    assert client.get("/api/teleop/lease").json()["client_id"] == "client_A"

    # 4. Wait for expiry
    time.sleep(0.2)
    assert client.get("/api/teleop/lease").json() is None


def test_malformed_json_and_validation(client):
    # Malformed JSON
    r = client.post("/api/mode", content=b"invalid json")
    assert 400 <= r.status_code < 500

    # Type mismatch
    r2 = client.post("/ws/teleop", json={"vx": "fast", "wz": 0.0})
    assert 400 <= r2.status_code < 500
