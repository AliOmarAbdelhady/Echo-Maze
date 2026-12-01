"""HTTP and WebSocket contract for the full-scan lifecycle."""

import asyncio
import json
import os

import pytest
import websockets


pytestmark = [
    pytest.mark.asyncio,
    pytest.mark.skipif(os.getenv("ECHOMAZE_CONTRACT_MODE") != "fake-ros",
                       reason="The Scan API contract uses the isolated fake-ROS brain."),
]


async def test_scan_lifecycle_contract(client, arm_and_wait, ws_url, validate_schema):
    await arm_and_wait(client)
    try:
        response = await client.post("/api/autonomy/start", json={"mode": "SCAN"})
        assert response.status_code in (200, 202), response.text
        state = response.json()
        validate_schema(state, "autonomy_state")
        assert state["mode"] == "SCAN" and state["stage"] == "SCANNING"
        # STOP is a motion cancellation. It preserves the SCAN mode and arm state.
        stop = await client.post("/api/autonomy/stop")
        assert stop.status_code in (200, 202), stop.text
        assert stop.json()["stage"] in ("SCAN_STOPPING", "SCAN_PAUSED")
        assert (await client.get("/api/status")).json()["armed"] is True

        async with websockets.connect(f"{ws_url}/ws/telemetry", close_timeout=2.0) as ws:
            deadline = asyncio.get_running_loop().time() + 4.0
            while asyncio.get_running_loop().time() < deadline:
                frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                scan = frame["autonomy"]
                if scan["stage"] == "SCAN_PAUSED":
                    validate_schema(scan, "autonomy_state")
                    assert scan["mode"] == "SCAN"
                    assert scan["scan"]["reachable_cells"] > 0
                    assert scan["scan"]["unreachable_cells"] is None
                    break
            else:
                pytest.fail("fake-ROS SCAN_PAUSED never reached WebSocket telemetry")

        resumed = await client.post("/api/autonomy/start", json={"mode": "SCAN"})
        assert resumed.status_code in (200, 202), resumed.text
        assert resumed.json()["stage"] == "SCANNING"
    finally:
        await client.post("/api/disarm")


async def test_scan_refuses_disarmed_start_contract(client):
    await client.post("/api/disarm")
    response = await client.post("/api/autonomy/start", json={"mode": "SCAN"})
    assert response.status_code == 409
    assert "ARM" in response.json()["detail"]


async def test_scan_stopping_blocks_modes_and_teleop_contract(client, arm_and_wait):
    await arm_and_wait(client)
    try:
        # Start then stop
        await client.post("/api/autonomy/start", json={"mode": "SCAN"})
        stop = await client.post("/api/autonomy/stop")
        assert stop.status_code in (200, 202)
        # While in stop transition, starting autonomy or manual driving is rejected
        # If still in SCAN_STOPPING
        curr = (await client.get("/api/autonomy")).json()
        if curr["stage"] == "SCAN_STOPPING":
            blocked_start = await client.post("/api/autonomy/start", json={"mode": "SCAN"})
            assert blocked_start.status_code == 409
            blocked_teleop = await client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.0})
            assert blocked_teleop.status_code == 409
    finally:
        await client.post("/api/disarm")
