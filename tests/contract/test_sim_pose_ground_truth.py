"""
test_sim_pose_ground_truth.py
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
The Recover flow's "Use simulator position" must read Gazebo GROUND TRUTH, never
/odom (fixer #8, design decision 2026-11-18). /odom is the Gazebo DiffDrive
plugin's wheel-integrated odometry and was measured 2.37 m off after heavy
manual braking (matrix s_mix_run1_212958 forensics) - the button handed the
owner a lying position exactly when manual driving had made the belief stale.

The fake robot publishes BOTH sources with distinct values: the truth
(0.365, 0.73) facing North on /sim/ground_truth_pose (the sim_truth_relay
stream of Gazebo's pose publisher, frame "echomaze_robot") plus the /clock heartbeat,
and the same pose +2.37 m drifted on /odom. If the bridge ever regresses to the odom source, every assertion below
fails (the drifted x=2.735 maps to col 8 = outside the fake's 8x8 grid, while
the truth maps to cell (2,1) N inside).
"""
from __future__ import annotations

import asyncio

import httpx


async def _get_sim_pose(client: httpx.AsyncClient) -> dict:
    r = await client.get("/api/sim/pose")
    assert r.status_code == 200, r.text
    return r.json()


async def _wait_available(client: httpx.AsyncClient, timeout: float = 6.0) -> dict:
    """The fake publishes at 10 Hz; the bridge should have truth within a second."""
    deadline = asyncio.get_event_loop().time() + timeout
    last = {}
    while asyncio.get_event_loop().time() < deadline:
        last = await _get_sim_pose(client)
        if last.get("available"):
            return last
        await asyncio.sleep(0.1)
    pytest_fail = AssertionError(f"/api/sim/pose never became available: {last}")
    raise pytest_fail


async def test_sim_pose_reads_tf_ground_truth_not_odom(client: httpx.AsyncClient):
    d = await _wait_available(client)
    # The /tf truth: (x=0.365, y=0.73) yaw=90deg on the fake's 8x8 x 0.35 m grid.
    assert (d["row"], d["col"], d["heading"], d["heading_label"]) == (2, 1, 0, "N"), d
    assert d["inside_maze"] is True, d
    assert abs(d["x"] - 0.365) < 1e-6 and abs(d["y"] - 0.73) < 1e-6, d
    # The drifted /odom x=2.735 would map to col 8 = OUTSIDE the 8x8 grid; if the
    # bridge ever served the odom pose these two assertions flip and fail here.
    assert d["col"] == 1 and d["inside_maze"] is True, d
    assert abs(d["yaw_deg"] - 90.0) < 0.01, d
    assert 0 <= d["age_ms"] < 1500, d  # fresh, not a frozen sample
