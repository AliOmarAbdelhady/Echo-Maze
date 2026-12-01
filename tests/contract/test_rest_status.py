"""
test_rest_status.py
~~~~~~~~~~~~~~~~~~~
Contract tests for Gateway Status and Mode management endpoints:
- GET  /api/status
- POST /api/mode/toggle
- POST /api/mode
"""

from __future__ import annotations
import httpx
import pytest


@pytest.mark.asyncio
async def test_get_status_contract(client: httpx.AsyncClient, validate_schema):
    """GET /api/status must return 200 OK and match GatewayStatus schema."""
    response = await client.get("/api/status")
    assert response.status_code == 200, f"Expected 200, got {response.status_code}: {response.text}"
    data = response.json()
    validate_schema(data, "status")
    assert data["source"] in ("SIMULATION", "REAL_HARDWARE")
    assert isinstance(data["connected"], bool)
    assert isinstance(data["armed"], bool)


@pytest.mark.asyncio
async def test_post_mode_toggle_contract(client: httpx.AsyncClient, validate_schema):
    """POST /api/mode/toggle must switch source mode and return updated GatewayStatus."""
    # 1. Fetch initial status
    r_init = await client.get("/api/status")
    init_mode = r_init.json()["source"]

    # 2. Toggle mode
    r_toggle = await client.post("/api/mode/toggle")
    assert r_toggle.status_code == 200
    toggled_data = r_toggle.json()
    validate_schema(toggled_data, "status")
    expected_new = "REAL_HARDWARE" if init_mode == "SIMULATION" else "SIMULATION"
    assert toggled_data["source"] == expected_new

    # 3. Toggle back to restore clean state
    r_back = await client.post("/api/mode/toggle")
    assert r_back.status_code == 200
    restored_data = r_back.json()
    assert restored_data["source"] == init_mode


@pytest.mark.asyncio
async def test_post_set_mode_swapping(client: httpx.AsyncClient, validate_schema):
    """POST /api/mode must switch transport mode when target is different from current."""
    # 1. Switch to REAL_HARDWARE
    payload_hw = {"source": "REAL_HARDWARE", "port": "/dev/ttyUSB0"}
    r_hw = await client.post("/api/mode", json=payload_hw)
    assert r_hw.status_code == 200
    data_hw = r_hw.json()
    validate_schema(data_hw, "status")
    assert data_hw["source"] == "REAL_HARDWARE"

    # 2. Switch back to SIMULATION
    payload_sim = {"source": "SIMULATION", "port": None}
    r_sim = await client.post("/api/mode", json=payload_sim)
    assert r_sim.status_code == 200
    data_sim = r_sim.json()
    validate_schema(data_sim, "status")
    assert data_sim["source"] == "SIMULATION"


@pytest.mark.asyncio
async def test_post_set_mode_twice_same_mode_within_1s(client: httpx.AsyncClient, validate_schema):
    """
    Calls POST /api/mode twice with the same mode and requires a response within 1.0s.
    Guards against request deadlocks in the active UI bridge implementation.
    """
    r_init = await client.get("/api/status")
    cur_mode = r_init.json()["source"]
    payload = {"source": cur_mode, "port": None}

    # Call 1: Must respond within 1.0s
    r1 = await client.post("/api/mode", json=payload, timeout=1.0)
    assert r1.status_code == 200
    validate_schema(r1.json(), "status")

    # Call 2: Must respond within 1.0s
    r2 = await client.post("/api/mode", json=payload, timeout=1.0)
    assert r2.status_code == 200
    validate_schema(r2.json(), "status")
