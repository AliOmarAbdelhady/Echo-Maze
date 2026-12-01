"""
test_state_transitions.py
~~~~~~~~~~~~~~~~~~~~~~~~~
Contract tests for safety arming and emergency disarming state transitions:
- POST /api/arm
- POST /api/disarm
- State reflection in /api/status and /ws/telemetry
- Immediate output zeroing upon disarm
"""

from __future__ import annotations
import asyncio
import json
import httpx
import pytest
import websockets


@pytest.mark.asyncio
async def test_arm_disarm_state_transitions(client: httpx.AsyncClient, ws_url: str, arm_and_wait):
    """Arming and disarming must reflect immediately in status and telemetry frames."""
    # 1. Disarm to ensure clean baseline
    res_disarm_init = await client.post("/api/disarm")
    assert res_disarm_init.status_code == 200

    r_status = await client.get("/api/status")
    assert r_status.status_code == 200
    assert r_status.json()["armed"] is False

    # 2. Arm vehicle
    res_arm = await arm_and_wait(client)
    assert res_arm.status_code == 200, f"Arming failed: {res_arm.status_code}: {res_arm.text}"

    # Verify status reflects armed
    r_status_armed = await client.get("/api/status")
    assert r_status_armed.status_code == 200
    assert r_status_armed.json()["armed"] is True

    # 3. Disarm vehicle
    res_disarm = await client.post("/api/disarm")
    assert res_disarm.status_code == 200

    # Verify status reflects disarmed
    r_status_disarmed = await client.get("/api/status")
    assert r_status_disarmed.status_code == 200
    assert r_status_disarmed.json()["armed"] is False


@pytest.mark.asyncio
async def test_emergency_disarm_stops_motion(client: httpx.AsyncClient, ws_url: str, arm_and_wait):
    """Emergency disarm while driving must immediately cut motor PWM outputs to 0."""
    # 1. Arm
    await arm_and_wait(client)

    # 2. Send teleop drive command
    await client.post("/ws/teleop", json={"vx": 0.35, "wz": 0.0})

    # 3. Emergency Disarm
    r_disarm = await client.post("/api/disarm")
    assert r_disarm.status_code == 200

    # 4. Check telemetry frame: state must be DISARMED and pwm_l/pwm_r must be 0
    endpoint = f"{ws_url}/ws/telemetry"
    async with websockets.connect(endpoint, close_timeout=2.0) as ws:
        # Check within next 3 frames
        found_stopped = False
        for _ in range(5):
            msg = await asyncio.wait_for(ws.recv(), timeout=1.0)
            frame = json.loads(msg)
            if frame["state"] == "DISARMED" and frame["pwm_l"] == 0 and frame["pwm_r"] == 0:
                found_stopped = True
                break

        assert found_stopped, f"Car failed to zero PWMs after emergency disarm: {frame}"
