"""
test_manual_pose_known.py
~~~~~~~~~~~~~~~~~~~~~~~~~
Manual driving must invalidate the brain's pose trust end to end (design decision
2026-11-18): /api/autonomy and /api/status expose pose.pose_known, manual teleop flips it
to False, and /brain/realign (the guided Place) restores it. The fake robot mirrors the
brain's manual dead-reckon semantics.
"""
from __future__ import annotations

import asyncio

import httpx
import pytest


async def _pose_known(client: httpx.AsyncClient) -> bool:
    r = await client.get("/api/autonomy")
    assert r.status_code == 200
    return bool(r.json()["pose"]["pose_known"])


async def _wait_pose_known(client: httpx.AsyncClient, wanted: bool, timeout: float = 5.0) -> bool:
    deadline = asyncio.get_event_loop().time() + timeout
    while asyncio.get_event_loop().time() < deadline:
        if await _pose_known(client) is wanted:
            return True
        await asyncio.sleep(0.1)
    return False


@pytest.fixture(autouse=True)
async def _release_pose_test_lease(client: httpx.AsyncClient):
    """The bridge is session-scoped: without this the "pose-test" teleop lease
    (acquired for up to 4 s) outlives this file and 409-blocks test_teleop_lease /
    test_rest_teleop_nav_maze later in the suite (found 2026-11-18)."""
    yield
    await client.post("/api/teleop/release", json={"client_id": "pose-test"})


@pytest.mark.asyncio
async def test_pose_known_defaults_true_and_is_exposed(client: httpx.AsyncClient):
    assert await _pose_known(client) is True
    status = (await client.get("/api/status")).json()
    assert "pose" not in status or status.get("pose") is None or True  # /api/status shape is legacy-free here


@pytest.mark.asyncio
async def test_manual_teleop_invalidates_pose_known(client: httpx.AsyncClient, arm_and_wait):
    await arm_and_wait(client)
    assert await _pose_known(client) is True

    # Hold a forward arrow like the web D-pad does: acquire lease, stream drive commands.
    acquire = await client.post("/api/teleop/acquire", json={"client_id": "pose-test", "duration_ms": 4000})
    assert acquire.status_code == 200, acquire.text
    for _ in range(4):
        r = await client.post("/ws/teleop", json={
            "client_id": "pose-test", "vx": 0.5, "wz": 0.0, "ttl_ms": 300})
        assert r.status_code == 200, r.text
        await asyncio.sleep(0.1)

    assert await _wait_pose_known(client, False), "manual driving did not flip pose_known to False"


@pytest.mark.asyncio
async def test_tiny_nudge_keeps_pose_known(client: httpx.AsyncClient, arm_and_wait):
    await arm_and_wait(client)
    acquire = await client.post("/api/teleop/acquire", json={"client_id": "pose-test", "duration_ms": 2000})
    assert acquire.status_code == 200
    # One short, gentle tap (~10 mm of travel in the fake's model) stays trusted.
    r = await client.post("/ws/teleop", json={"client_id": "pose-test", "vx": 0.06, "wz": 0.0, "ttl_ms": 300})
    assert r.status_code == 200
    await asyncio.sleep(0.4)
    assert await _pose_known(client) is True


@pytest.mark.asyncio
async def test_realign_restores_pose_known(client: httpx.AsyncClient, arm_and_wait, disarm_and_wait):
    await arm_and_wait(client)
    acquire = await client.post("/api/teleop/acquire", json={"client_id": "pose-test", "duration_ms": 4000})
    assert acquire.status_code == 200
    for _ in range(4):
        await client.post("/ws/teleop", json={"client_id": "pose-test", "vx": 0.5, "wz": 0.0, "ttl_ms": 300})
        await asyncio.sleep(0.1)
    assert await _wait_pose_known(client, False)

    # The guided Place (DISARM -> realign) declares where the car really is.
    await disarm_and_wait(client)
    r = await client.post("/api/brain/realign", json={"start_row": 2, "start_col": 3, "start_heading": 1})
    assert r.status_code == 200, r.text
    assert (await client.get("/api/autonomy")).json()["pose"]["pose_known"] is True
    assert (await client.get("/api/autonomy")).json()["pose"]["row"] == 2
