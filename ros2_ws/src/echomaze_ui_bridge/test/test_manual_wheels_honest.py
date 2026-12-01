"""Firmware-applied manual wheels honesty (design decision, 2026-11-18).

The wedge hold showed HUD 'PWM 255/255' while the firmware refused forward and
held the motors at 0. The bridge now publishes /manual_wheels (applied + blocked
reason); ui_bridge must carry it into /ws/telemetry and /api/status, and fall
back to the requested values only when the topic is absent (old bridge).
"""
from __future__ import annotations

import pytest
from fastapi.testclient import TestClient

from echomaze_ui_bridge.server import app, build_telemetry_frame, state


@pytest.fixture()
def client():
    state.ros_node = None
    state.armed = False
    state.robot_state = "DISARMED"
    state.pwm_applied = None
    state.pwm_source = "requested"
    state.manual_blocked = ""
    state.pwm_l = 0
    state.pwm_r = 0
    return TestClient(app)


def test_frame_uses_firmware_applied_pwm_and_blocked_reason(client):
    state.pwm_applied = {"l": 0, "r": 0, "blocked": "obstacle", "age_ms": 210.0}
    state.pwm_l = 255                      # requested by the held key
    state.pwm_r = 255
    state.armed = True
    state.robot_state = "ARMED"
    frame = build_telemetry_frame()
    assert frame["pwm_l"] == 0 and frame["pwm_r"] == 0
    assert frame["pwm_source"] == "firmware_applied"
    assert frame["manual_blocked"] == "obstacle"
    assert state.manual_blocked == "obstacle"


def test_frame_keeps_applied_values_when_driving(client):
    state.pwm_applied = {"l": 180, "r": 180, "blocked": "", "age_ms": 12.0}
    state.pwm_l = 180
    state.pwm_r = 180
    state.armed = True
    state.robot_state = "ARMED"
    frame = build_telemetry_frame()
    assert frame["pwm_l"] == 180 and frame["pwm_r"] == 180
    assert frame["manual_blocked"] == ""


def test_frame_falls_back_to_requested_without_bridge_topic(client):
    state.pwm_applied = None
    state.pwm_l = 120
    state.pwm_r = 120
    state.armed = True
    state.robot_state = "ARMED"
    frame = build_telemetry_frame()
    assert frame["pwm_source"] == "requested"
    assert frame["pwm_l"] == 120 and frame["pwm_r"] == 120
    assert frame["manual_blocked"] == ""


def test_frame_zeroes_pwm_and_blocked_when_disarmed(client):
    state.pwm_applied = {"l": 200, "r": 200, "blocked": "refused", "age_ms": 5.0}
    state.armed = False
    state.robot_state = "DISARMED"
    frame = build_telemetry_frame()
    assert frame["pwm_l"] == 0 and frame["pwm_r"] == 0
    assert frame["manual_blocked"] == ""


def test_status_endpoint_reports_applied_fields(client):
    state.pwm_applied = {"l": 0, "r": 0, "blocked": "refused", "age_ms": 30.0}
    state.pwm_l = 255
    state.pwm_r = 255
    state.armed = True
    state.robot_state = "ARMED"
    r = client.get("/api/status").json()
    assert r["pwm_l"] == 0 and r["pwm_r"] == 0
    assert r["pwm_source"] == "firmware_applied"
    assert r["manual_blocked"] == "refused"


def test_node_callback_parses_manual_wheels_and_ignores_garbage():
    pytest.importorskip("std_msgs.msg")
    from std_msgs.msg import String

    from echomaze_ui_bridge.ui_bridge_node import EchoMazeUiBridgeNode

    state.pwm_applied = None
    # The handler only touches json + state, so an unbound call is enough.
    EchoMazeUiBridgeNode._on_manual_wheels(None, String(data='{"l": 0, "r": 0, "blocked": "obstacle", "age_ms": 9.0}'))
    assert state.pwm_applied is not None
    assert state.pwm_applied["blocked"] == "obstacle"
    assert state.pwm_source == "firmware_applied"

    before = dict(state.pwm_applied)
    EchoMazeUiBridgeNode._on_manual_wheels(None, String(data="not json"))
    assert state.pwm_applied == before          # garbage leaves the snapshot alone
    EchoMazeUiBridgeNode._on_manual_wheels(None, String(data='{"l": "x", "r": 0}'))
    assert state.pwm_applied == before          # non-int l/r is rejected too
