"""
test_rest_teleop_nav_maze.py
~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Contract tests for HTTP-driven motion, navigation, and maze commands:
- POST /ws/teleop
- POST /ws/nav
- POST /ws/maze
"""

from __future__ import annotations
import httpx
import pytest


@pytest.mark.asyncio
async def test_post_teleop_contract(client: httpx.AsyncClient, validate_schema):
    """POST /ws/teleop must return 200 OK with applied differential PWM values."""
    payload = {"vx": 0.2, "wz": 0.1}
    response = await client.post("/ws/teleop", json=payload)
    assert response.status_code == 200, f"Expected 200, got {response.status_code}: {response.text}"
    data = response.json()
    validate_schema(data, "teleop_post_response")

    pwm_l = data.get("pwm_l") if "pwm_l" in data else data.get("applied", {}).get("pwm_left")
    pwm_r = data.get("pwm_r") if "pwm_r" in data else data.get("applied", {}).get("pwm_right")
    assert pwm_l is not None and -255 <= pwm_l <= 255
    assert pwm_r is not None and -255 <= pwm_r <= 255


@pytest.mark.asyncio
async def test_post_nav_waypoint_contract(client: httpx.AsyncClient, validate_schema):
    """POST /ws/nav must return 202 Accepted and queue waypoint goal."""
    payload = {
        "id": "contract_goal_01",
        "x": 0.5,
        "y": -0.5,
        "theta": 1.57
    }
    response = await client.post("/ws/nav", json=payload)
    assert response.status_code == 202, f"Expected 202, got {response.status_code}: {response.text}"
    data = response.json()
    validate_schema(data, "nav_post_response")
    assert data["id"] == "contract_goal_01"
    assert data["status"] == "ACCEPTED"


@pytest.mark.asyncio
async def test_post_maze_command_contract(client: httpx.AsyncClient, validate_schema):
    """POST /ws/maze must return 200 OK and update maze state."""
    # 1. Activate maze mode
    payload_on = {"algorithm": "WAVEFRONT", "active": True}
    res_on = await client.post("/ws/maze", json=payload_on)
    assert res_on.status_code == 200, f"Expected 200, got {res_on.status_code}: {res_on.text}"
    data_on = res_on.json()
    validate_schema(data_on, "maze_post_response")
    assert data_on["active"] is True

    # 2. Deactivate maze mode
    payload_off = {"algorithm": "WAVEFRONT", "active": False}
    res_off = await client.post("/ws/maze", json=payload_off)
    assert res_off.status_code == 200
    data_off = res_off.json()
    assert data_off["active"] is False
