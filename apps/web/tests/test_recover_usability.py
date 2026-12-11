"""(The Recover dialog was removed on 2026-12-09: the owner places the car by tapping its square.)

Owner item 8 (2026-11-18 owner test: after a stop, PLACE ROBOT defaulted to
(0,0) while the car stood elsewhere -> escape failed): the Recover flow must
(1) PREFILL the position form with the last known pose,
(2) offer "Use simulator position" when the stack has Gazebo ground truth
    (sim stacks only; /api/sim/pose answers available:false on a real robot),
(3) demand an explicit confirmation when the entered cell disagrees with the
    last known cell - one click arms the warning, the second places.

Also covers the /api/sim/pose endpoint contract itself (stale/absent truth is
"unavailable", never an error, and the yaw->heading / metre->cell conversion).
"""
from __future__ import annotations

import math
import time

import pytest
from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401  (pytest fixture re-export)


@pytest.fixture()
def bridge_state(live_stack):
    """Snapshot + restore every field this module touches (global state)."""
    bridge = live_stack["bridge"]
    assert bridge is not None
    fields = ("pose_row", "pose_col", "pose_heading", "maze_rows", "maze_cols",
              "cell_size_m", "sim_pose", "robot_state", "armed", "state_hold", "pose_known")
    saved = {f: getattr(bridge.state, f, None) for f in fields}
    yield bridge.state
    for f, v in saved.items():
        setattr(bridge.state, f, v)


def test_sim_pose_endpoint_contract(live_stack, bridge_state):
    """available:false (never 5xx) without/stale truth; correct conversion with."""
    import httpx
    base = live_stack["gateway_url"]

    bridge_state.sim_pose = None
    r = httpx.get(f"{base}/api/sim/pose", timeout=3)
    assert r.status_code == 200
    assert r.json()["available"] is False

    # Freshness = the sim /clock heartbeat (fixer #8): the ground-truth publisher is
    # change-driven, so a parked robot's last pose stays arbitrarily old but VALID
    # while the clock is fresh; a stale clock (paused sim) must not serve it.
    bridge_state.sim_pose = {"t": time.time() - 10.0, "x": 0.0, "y": 0.0, "yaw": 0.0}
    bridge_state.sim_clock_t = time.time()
    r = httpx.get(f"{base}/api/sim/pose", timeout=3)
    assert r.status_code == 200
    assert r.json()["available"] is True  # old pose + fresh clock = robot did not move

    bridge_state.sim_clock_t = time.time() - 10.0
    r = httpx.get(f"{base}/api/sim/pose", timeout=3)
    assert r.status_code == 200
    assert r.json()["available"] is False  # clock stale: sim paused
    bridge_state.sim_clock_t = time.time()

    bridge_state.maze_rows, bridge_state.maze_cols, bridge_state.cell_size_m = 4, 4, 0.365
    # cell centres at k*pitch (gen_maze_world.get_cell_center); yaw 90 deg = north
    bridge_state.sim_pose = {"t": time.time(), "x": 0.73, "y": 0.365,
                             "yaw": math.radians(90.0)}
    bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)
    d = httpx.get(f"{base}/api/sim/pose", timeout=3).json()
    assert d["available"] is True
    assert (d["row"], d["col"], d["heading"], d["heading_label"]) == (1, 2, 0, "N")
    assert d["inside_maze"] is True
    # east (yaw 0): heading 1 = E
    bridge_state.sim_pose = {"t": time.time(), "x": 0.0, "y": 0.0, "yaw": 0.0}
    bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)
    d = httpx.get(f"{base}/api/sim/pose", timeout=3).json()
    assert (d["row"], d["col"], d["heading"], d["heading_label"]) == (0, 0, 1, "E")
    # clearly outside the 4x4 grid: inside_maze False, still available
    bridge_state.sim_pose = {"t": time.time(), "x": 2.0, "y": 0.0, "yaw": 0.0}
    bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)
    d = httpx.get(f"{base}/api/sim/pose", timeout=3).json()
    assert d["available"] is True and d["inside_maze"] is False


