"""
test_autonomy_modes.py
~~~~~~~~~~~~~~~~~~~~~~
Additive owner-mode API: POST /api/autonomy/start (ESCAPE | A_TO_B | MANUAL),
GET /api/autonomy, and live pose/stage forwarding on /ws/telemetry and /ws/maze.
Backend-agnostic: works against the standalone bridge and the ROS-backed one.
"""

from __future__ import annotations
import asyncio
import json
import httpx
import pytest
import websockets


async def _manual(client):
    r = await client.post("/api/autonomy/start", json={"mode": "MANUAL"})
    assert r.status_code == 200, r.text


@pytest.mark.asyncio
async def test_get_autonomy_state_shape(client: httpx.AsyncClient, validate_schema):
    r = await client.get("/api/autonomy")
    assert r.status_code == 200
    body = r.json()
    validate_schema(body, "autonomy_state")
    assert {"pose_known", "pose_provisional"} <= set(body["pose"])
    assert "cell_pitch_m" in body["maze"]
    assert {"diagnostics", "decisions", "last_decision", "maze_parts"} <= set(body)


@pytest.mark.asyncio
@pytest.mark.parametrize("body", [
    {"mode": "FLY"},
    {"mode": "__probe__"},
    {"mode": "A_TO_B"},                                        # goal missing
    {"mode": "A_TO_B", "goal_cell": {"row": -1, "col": 0}},
    {"mode": "A_TO_B", "goal_cell": {"row": 0, "col": 9999}},
    {"mode": "A_TO_B", "goal_cell": {"row": "x", "col": 0}},
    {},
])
async def test_bad_autonomy_requests_are_4xx_with_message(client: httpx.AsyncClient, body, arm_and_wait):
    await arm_and_wait(client)
    r = await client.post("/api/autonomy/start", json=body)
    assert 400 <= r.status_code < 500, f"{body} -> {r.status_code} {r.text}"
    assert r.json().get("detail"), "error must explain what is wrong"
    await _manual(client)


@pytest.mark.asyncio
async def test_start_arms_a_placed_robot_itself(client: httpx.AsyncClient, disarm_and_wait):
    """Owner decision 2026-12-09: no ARM button. A mission tap on a placed, DISARMED robot arms it."""
    await disarm_and_wait(client)
    placed = await client.post("/api/brain/realign", json={"start_row": 0, "start_col": 0, "start_heading": 0})
    assert placed.status_code == 200, placed.text
    try:
        r = await client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
        assert r.status_code in (200, 202), r.text
        assert (await client.get("/api/status")).json()["armed"] is True
    finally:
        await client.post("/api/autonomy/start", json={"mode": "MANUAL"})
        await disarm_and_wait(client)


@pytest.mark.asyncio
async def test_malformed_json_is_4xx(client: httpx.AsyncClient):
    r = await client.post("/api/autonomy/start", content="{not json", headers={"content-type": "application/json"})
    assert 400 <= r.status_code < 500


@pytest.mark.asyncio
async def test_a_to_b_start_reports_mode_goal_and_manual_stops(client: httpx.AsyncClient, validate_schema, arm_and_wait):
    await arm_and_wait(client)
    try:
        r = await client.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 1, "col": 1}})
        assert r.status_code in (200, 202), r.text
        body = r.json()
        validate_schema(body, "autonomy_state")
        assert body["mode"] == "A_TO_B" and body["goal"] == {"row": 1, "col": 1}
        assert body["stage"] in ("NAVIGATING", "ARRIVED")
    finally:
        await _manual(client)
        await client.post("/api/disarm")
    st = (await client.get("/api/autonomy")).json()
    assert st["mode"] == "MANUAL"


@pytest.mark.asyncio
async def test_escape_start_is_accepted(client: httpx.AsyncClient, arm_and_wait):
    await arm_and_wait(client)
    try:
        r = await client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
        assert r.status_code in (200, 202), r.text
        assert r.json()["mode"] == "ESCAPE"
        assert r.json()["stage"] in ("ESCAPING", "ESCAPED")
    finally:
        await _manual(client)
        await client.post("/api/disarm")


@pytest.mark.asyncio
async def test_legacy_maze_and_nav_contract_unchanged(client: httpx.AsyncClient):
    r = await client.post("/ws/nav", json={"id": "a", "x": 0.1, "y": 0.1, "theta": 0.0})
    assert r.status_code == 202 and r.json()["status"] == "ACCEPTED"


@pytest.mark.asyncio
async def test_telemetry_forwards_live_pose_and_stage(ws_url: str):
    async with websockets.connect(f"{ws_url}/ws/telemetry", close_timeout=2.0) as ws:
        frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=3.0))
    assert {"row", "col", "heading", "heading_label", "x", "y", "theta"} <= set(frame["pose"])
    assert frame["autonomy"]["mode"] in ("MANUAL", "ESCAPE", "A_TO_B")
    assert "stage" in frame["autonomy"]


@pytest.mark.asyncio
async def test_maze_stream_carries_mode_stage_pose(ws_url: str, validate_schema):
    async with websockets.connect(f"{ws_url}/ws/maze", close_timeout=2.0) as ws:
        data = json.loads(await asyncio.wait_for(ws.recv(), timeout=3.0))
    validate_schema(data, "maze_update")
    validate_schema(data, "autonomy_state")
