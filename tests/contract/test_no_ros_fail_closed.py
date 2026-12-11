"""
test_no_ros_fail_closed.py
~~~~~~~~~~~~~~~~~~~~~~~~~~
Hermetic contract for the NO-ROS case. The UI bridge is started standalone (no ROS node attached,
:18097, own process). Real-control commands must FAIL CLOSED: HTTP 503 with a clear detail, no
optimistic state change, and no motion possible. This never weakens the 503 behaviour; it pins it.
Independent of ECHOMAZE_CONTRACT_MODE (always starts its own server).
"""
from __future__ import annotations
import httpx
import pytest

pytestmark = pytest.mark.asyncio


@pytest.fixture
async def nr(no_ros_url):
    async with httpx.AsyncClient(base_url=no_ros_url, timeout=10.0) as c:
        yield c


async def _status(nr):
    return (await nr.get("/api/status")).json()


@pytest.mark.parametrize("endpoint,word", [("/api/arm", "ARM"), ("/api/disarm", "DISARM"), ("/api/estop", "ESTOP")])
async def test_no_ros_command_is_503_with_clear_detail(nr, endpoint, word):
    r = await nr.post(endpoint)
    assert r.status_code == 503, r.text
    detail = r.json()["detail"]
    assert "ROS node absent" in detail and word in detail and "delivered" in detail.lower(), detail


async def test_no_ros_horn_is_503_with_clear_detail(nr):
    r = await nr.post("/api/horn", json={"on": True})
    assert r.status_code == 503, r.text
    detail = r.json()["detail"]
    assert "ROS node absent" in detail and "HORN" in detail and "delivered" in detail.lower(), detail


async def test_no_ros_arm_has_no_optimistic_state_change(nr):
    r = await nr.post("/api/arm")
    assert r.status_code == 503
    st = await _status(nr)
    assert st["armed"] is False and st["robot_state"] == "DISARMED"


async def test_no_ros_estop_reports_local_inhibit_but_never_success(nr):
    r = await nr.post("/api/estop")
    assert r.status_code == 503  # never a 200 "estopped" claim without delivery
    st = await _status(nr)
    assert st["armed"] is False


async def test_no_ros_motion_is_impossible(nr):
    """Without ARM nothing may drive: teleop must not produce non-zero outputs, autonomy needs ARM."""
    await nr.post("/api/arm")  # 503, stays disarmed
    t = await nr.post("/ws/teleop", json={"vx": 0.35, "wz": 0.0, "ttl_ms": 3000})
    st = await _status(nr)
    assert st["armed"] is False
    if t.status_code < 300:  # if the request is tolerated, it must have produced no motion
        assert st.get("pwm_l", 0) == 0 and st.get("pwm_r", 0) == 0, st
    else:
        assert 400 <= t.status_code < 500 or t.status_code == 503, t.text
    a = await nr.post("/api/autonomy/start", json={"mode": "ESCAPE"})
    assert a.status_code == 503 and "not connected" in a.json()["detail"]
    st = await _status(nr)
    assert st["armed"] is False and st.get("pwm_l", 0) == 0 and st.get("pwm_r", 0) == 0


async def test_no_ros_realign_is_503_and_changes_nothing(nr):
    before = (await nr.get("/api/autonomy")).json()["pose"]
    r = await nr.post("/api/brain/realign", json={"start_row": 1, "start_col": 1, "start_heading": 2})
    assert r.status_code == 503 and "ROS node absent" in r.json()["detail"]
    assert (await nr.get("/api/autonomy")).json()["pose"] == before
