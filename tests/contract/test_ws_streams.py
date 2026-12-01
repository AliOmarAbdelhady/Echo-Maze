"""
test_ws_streams.py
~~~~~~~~~~~~~~~~~~
Contract tests for bidirectional WebSocket channels:
- WS /ws/teleop (bidirectional twist streaming)
- WS /ws/maze (maze potential & path broadcast)
- WS /ws/map (occupancy grid updates)
"""

from __future__ import annotations
import asyncio
import json
import httpx
import pytest
import websockets


@pytest.mark.asyncio
async def test_ws_teleop_bidirectional_contract(ws_url: str):
    """WS /ws/teleop must accept incoming JSON twist commands over WebSocket."""
    endpoint = f"{ws_url}/ws/teleop"
    async with websockets.connect(endpoint, close_timeout=2.0) as ws:
        cmd = {"vx": 0.25, "wz": 0.1}
        await ws.send(json.dumps(cmd))
        # Keep alive briefly to ensure no immediate socket disconnection
        await asyncio.sleep(0.1)


@pytest.mark.asyncio
async def test_ws_maze_stream_contract(ws_url: str, client: httpx.AsyncClient, validate_schema):
    """WS /ws/maze must broadcast MazeStateUpdate when maze mode is activated."""
    endpoint = f"{ws_url}/ws/maze"
    async with websockets.connect(endpoint, close_timeout=2.0) as ws:
        # 1. Trigger maze command via REST POST /ws/maze
        cmd = {"algorithm": "WAVEFRONT", "active": True}
        res = await client.post("/ws/maze", json=cmd)
        assert res.status_code == 200

        # 2. Receive broadcast on WebSocket
        msg = await asyncio.wait_for(ws.recv(), timeout=3.0)
        data = json.loads(msg)
        validate_schema(data, "maze_update")
        assert data["algorithm"] == "WAVEFRONT"
        assert "state" in data

        # 3. Clean up: deactivate maze
        await client.post("/ws/maze", json={"algorithm": "WAVEFRONT", "active": False})


@pytest.mark.asyncio
async def test_ws_map_stream_contract(ws_url: str):
    """WS /ws/map must allow WebSocket connection and streaming."""
    endpoint = f"{ws_url}/ws/map"
    try:
        async with websockets.connect(endpoint, close_timeout=2.0) as ws:
            # Check connection is established
            await asyncio.sleep(0.1)
    except websockets.exceptions.InvalidStatusCode as exc:
        pytest.fail(f"WS /ws/map failed connection with status code: {exc.status_code}")
