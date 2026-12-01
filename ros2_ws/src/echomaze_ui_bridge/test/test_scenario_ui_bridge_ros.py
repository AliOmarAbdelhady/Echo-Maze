"""
Scenario ROS Integration Test Suite for EchoMaze UI Bridge
Path: ros2_ws/src/echomaze_ui_bridge/test/test_scenario_ui_bridge_ros.py

Validates ROS node service propagation, arm/disarm/realign bridges,
and autonomy commands.
"""

from unittest.mock import MagicMock
import pytest
from starlette.testclient import TestClient

from echomaze_ui_bridge.server import app, state


class _MockFuture:
    def __init__(self, success=True, message="OK"):
        self._success = success
        self._message = message

    def done(self):
        return True

    def result(self):
        res = MagicMock()
        res.success = self._success
        res.message = self._message
        return res


class MockROSNode:
    def __init__(self):
        self.arm_called = False
        self.disarm_called = False
        self.realign_args = None
        self.autonomy_calls = []
        self.cmd_wheels_calls = []

    def call_arm(self):
        self.arm_called = True
        return _MockFuture(True, "Armed")

    def call_disarm(self):
        self.disarm_called = True
        return _MockFuture(True, "Disarmed")

    def call_realign(self, r, c, heading):
        self.realign_args = (r, c, heading)
        return _MockFuture(True, "Realigned")

    def call_autonomy(self, mode, row, col):
        self.autonomy_calls.append((mode, row, col))
        return _MockFuture(True, f"{mode} accepted")

    def call_cmd_wheels(self, pwm_l, pwm_r, ttl_ms):
        self.cmd_wheels_calls.append((pwm_l, pwm_r, ttl_ms))
        return True


@pytest.fixture
def client():
    mock_node = MockROSNode()
    state.ros_node = mock_node
    state.armed = False
    state.robot_state = "DISARMED"
    state.current_lease = None
    return TestClient(app), mock_node


def test_ros_arm_and_disarm_services(client):
    """POST /api/arm and /api/disarm call the underlying ROS node services."""
    tc, mock_node = client

    # Arm
    res_arm = tc.post("/api/arm")
    assert res_arm.status_code == 200
    assert mock_node.arm_called is True
    assert res_arm.json()["transmitted"] is True

    # Simulate firmware arm telemetry arriving
    state.armed = True
    state.robot_state = "ARMED"

    # Disarm
    res_disarm = tc.post("/api/disarm")
    assert res_disarm.status_code == 200
    assert mock_node.disarm_called is True
    assert state.armed is False


def test_ros_realign_service(client):
    """POST /api/brain/realign propagates coordinates and heading to ROS service."""
    tc, mock_node = client
    res = tc.post("/api/brain/realign", json={"start_row": 2, "start_col": 3, "start_heading": 1})
    assert res.status_code == 200
    assert mock_node.realign_args == (2, 3, 1)


def test_ros_autonomy_dispatch(client):
    """POST /api/autonomy/start forwards autonomy mode to ROS service client."""
    tc, mock_node = client
    state.armed = True

    # Start A_TO_B
    res = tc.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 2}})
    assert res.status_code == 200
    assert len(mock_node.autonomy_calls) == 1
    assert mock_node.autonomy_calls[0] == ("A_TO_B", 1, 2)


def test_ros_teleop_cmd_wheels_forwarding(client):
    """POST /ws/teleop forwards calculated PWM to ROS node cmd_wheels."""
    tc, mock_node = client
    state.armed = True

    res = tc.post("/ws/teleop", json={"vx": 0.25, "wz": 0.0, "ttl_ms": 250})
    assert res.status_code == 200
    assert len(mock_node.cmd_wheels_calls) >= 1
    last_call = mock_node.cmd_wheels_calls[-1]
    assert last_call[0] > 0  # left pwm
    assert last_call[1] > 0  # right pwm
