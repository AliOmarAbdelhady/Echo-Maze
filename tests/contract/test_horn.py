"""
test_horn.py
~~~~~~~~~~~~
Contract for POST /api/horn {"on": bool} (protocol v2.4 CMD_HORN, hold-to-sound). The apps send on=true when the
button goes down and again every ~150 ms while it is held, and on=false on release. The horn is not motion: it is
accepted while DISARMED and while ARMED. Bad bodies are 400.
"""
from __future__ import annotations
import httpx
import pytest


@pytest.mark.asyncio
async def test_horn_press_hold_release_while_disarmed(client: httpx.AsyncClient, disarm_and_wait):
    await disarm_and_wait(client)
    for _ in range(3):  # press + two hold repeats
        r = await client.post("/api/horn", json={"on": True})
        assert r.status_code == 200, r.text
        assert r.json()["status"] == "OK" and r.json()["horn"] is True
    r = await client.post("/api/horn", json={"on": False})
    assert r.status_code == 200, r.text
    assert r.json()["horn"] is False
    st = (await client.get("/api/status")).json()
    assert st["armed"] is False and st["pwm_l"] == 0 and st["pwm_r"] == 0   # the horn never arms or drives


@pytest.mark.asyncio
async def test_horn_works_while_armed(client: httpx.AsyncClient, arm_and_wait, disarm_and_wait):
    await arm_and_wait(client)
    try:
        assert (await client.post("/api/horn", json={"on": True})).status_code == 200
        assert (await client.post("/api/horn", json={"on": False})).status_code == 200
    finally:
        # The bridge is session-scoped: leaving it ARMED lets later files' teleop move the fake robot
        # (pose_known flips to False in test_manual_pose_known).
        await disarm_and_wait(client)


@pytest.mark.asyncio
@pytest.mark.parametrize("body", [{}, {"on": "yes"}, {"on": 1}, {"on": None}])
async def test_horn_bad_body_is_400(client: httpx.AsyncClient, body):
    r = await client.post("/api/horn", json=body)
    assert r.status_code == 400, r.text
