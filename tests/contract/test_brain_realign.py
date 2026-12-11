"""
test_brain_realign.py
~~~~~~~~~~~~~~~~~~~~~
Contract for POST /api/brain/realign ("Place robot"): {start_row, start_col, start_heading 0=N 1=E 2=S 3=W}.
Accepted ONLY while DISARMED; resets the brain's pose/heading frame so the next DISARMED->ARM (which resets the
firmware heading reference) is consistent. Without it a fresh ARM cycle makes autonomy start return 400.
"""
from __future__ import annotations
import httpx
import pytest

BODY = {"start_row": 1, "start_col": 2, "start_heading": 1}


@pytest.mark.asyncio
async def test_realign_while_disarmed_places_robot(client: httpx.AsyncClient, disarm_and_wait):
    await disarm_and_wait(client)
    r = await client.post("/api/brain/realign", json=BODY)
    assert r.status_code == 200, r.text
    j = r.json()
    assert j["status"] == "OK" and j["pose"]["row"] == 1 and j["pose"]["col"] == 2 and j["pose"]["heading"] == 1
    assert j["mode"] == "MANUAL" and j["stage"] == "IDLE"


@pytest.mark.asyncio
async def test_realign_while_armed_keeps_the_car_armed(client: httpx.AsyncClient, arm_and_wait):
    """Owner decision 2026-12-09: the car is always armed. Placing an ARMED car never disarms it."""
    await arm_and_wait(client)
    r = await client.post("/api/brain/realign", json=BODY)
    assert r.status_code == 200, r.text
    assert (await client.get("/api/status")).json()["armed"] is True


@pytest.mark.asyncio
@pytest.mark.parametrize("body", [
    {"start_row": 0, "start_col": 0, "start_heading": 4},
    {"start_row": 0, "start_col": 0, "start_heading": -1},
    {"start_row": 9999, "start_col": 0, "start_heading": 0},
    {"start_row": 0, "start_col": -1, "start_heading": 0},
    {"start_row": "x", "start_col": 0, "start_heading": 0},
    {},
])
async def test_realign_bad_input_is_400_with_message(client: httpx.AsyncClient, disarm_and_wait, body):
    await disarm_and_wait(client)
    r = await client.post("/api/brain/realign", json=body)
    assert r.status_code == 400 and r.json().get("detail")


@pytest.mark.asyncio
async def test_fresh_arm_cycle_needs_realign_before_autonomy(client: httpx.AsyncClient, arm_and_wait, disarm_and_wait):
    """The E2E S10 failure: DISARM->ARM without placing the robot leaves the brain frame invalid (400)."""
    await arm_and_wait(client)                      # realign + ARM (cycle 1)
    await disarm_and_wait(client)
    # fresh ARM WITHOUT realign
    assert (await client.post("/api/arm")).status_code == 200
    assert await _armed(client)
    r = await client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert r.status_code == 400 and "heading frame reset" in r.json()["detail"], r.text
    # disarm, place, ARM again -> autonomy accepted
    await disarm_and_wait(client)
    await arm_and_wait(client)
    r = await client.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert r.status_code in (200, 202), r.text
    await client.post("/api/autonomy/start", json={"mode": "MANUAL"})
    await disarm_and_wait(client)


async def _armed(client: httpx.AsyncClient) -> bool:
    import asyncio, time
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if (await client.get("/api/status")).json().get("armed"):
            return True
        await asyncio.sleep(0.05)
    return False
