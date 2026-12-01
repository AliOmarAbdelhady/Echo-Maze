"""
test_teleop_lease.py
~~~~~~~~~~~~~~~~~~~~
Contract tests for Teleoperation Lease arbitration and expiry:
- POST /api/teleop/acquire
- POST /api/teleop/release
- GET  /api/teleop/lease
- Expiry after lease timeout
- Concurrent multi-client arbitration (409 Conflict)
"""

from __future__ import annotations
import asyncio
import httpx
import pytest


@pytest.mark.asyncio
async def test_lease_lifecycle_contract(client: httpx.AsyncClient, validate_schema):
    """Acquiring, inspecting, and releasing a lease must follow schema and state rules."""
    client_id = "agent_contract_alpha"

    # 1. Acquire lease
    req = {"client_id": client_id, "duration_ms": 1500}
    res_acq = await client.post("/api/teleop/acquire", json=req)
    assert res_acq.status_code == 200, f"Acquire failed: {res_acq.status_code}: {res_acq.text}"
    data_acq = res_acq.json()
    validate_schema(data_acq, "lease_acquire_response")
    assert data_acq["granted"] is True
    assert data_acq["lease"]["client_id"] == client_id

    # 2. Inspect lease
    res_get = await client.get("/api/teleop/lease")
    assert res_get.status_code == 200
    data_get = res_get.json()
    validate_schema(data_get, "control_lease")
    assert data_get is not None
    assert data_get["client_id"] == client_id
    assert data_get["active"] is True

    # 3. Release lease
    res_rel = await client.post("/api/teleop/release", json={"client_id": client_id})
    assert res_rel.status_code == 200

    # 4. Confirm released
    res_post_rel = await client.get("/api/teleop/lease")
    assert res_post_rel.status_code == 200
    assert res_post_rel.json() is None


@pytest.mark.asyncio
async def test_lease_expiry_timeout(client: httpx.AsyncClient):
    """Lease must automatically expire when its duration elapses."""
    client_id = "agent_transient_beta"

    # 1. Acquire short lease (minimum clamped is 100 ms in gateway)
    req = {"client_id": client_id, "duration_ms": 120}
    res = await client.post("/api/teleop/acquire", json=req)
    assert res.status_code == 200
    assert res.json()["granted"] is True

    # 2. Wait for expiration (120ms + margin)
    await asyncio.sleep(0.35)

    # 3. Verify lease is no longer active
    res_check = await client.get("/api/teleop/lease")
    assert res_check.status_code == 200
    assert res_check.json() is None, "Expired lease must return null from /api/teleop/lease"


@pytest.mark.asyncio
async def test_two_clients_lease_contention(client: httpx.AsyncClient, validate_schema):
    """Client B must be rejected with 409 Conflict while Client A holds an unexpired lease."""
    client_a = "client_holder_A"
    client_b = "client_interloper_B"

    # 1. Client A acquires exclusive lease
    res_a = await client.post("/api/teleop/acquire", json={"client_id": client_a, "duration_ms": 2000})
    assert res_a.status_code == 200
    assert res_a.json()["granted"] is True

    try:
        # 2. Client B attempts to acquire lease simultaneously -> 409 Conflict
        res_b = await client.post("/api/teleop/acquire", json={"client_id": client_b, "duration_ms": 1000})
        assert res_b.status_code == 409, f"Expected 409 Conflict, got {res_b.status_code}"
        data_b = res_b.json()
        validate_schema(data_b, "lease_acquire_response")
        assert data_b["granted"] is False
        assert data_b["current_owner"] == client_a

        # 3. Client B attempts unauthorized release -> gateway returns 200 but MUST NOT release Client A
        res_rel_b = await client.post("/api/teleop/release", json={"client_id": client_b})
        assert res_rel_b.status_code == 200

        res_check = await client.get("/api/teleop/lease")
        assert res_check.status_code == 200
        data_check = res_check.json()
        assert data_check is not None
        assert data_check["client_id"] == client_a
        assert data_check["active"] is True, "Unauthorized client release must not revoke active lease"

    finally:
        # 4. Clean up: Client A releases lease
        await client.post("/api/teleop/release", json={"client_id": client_a})
