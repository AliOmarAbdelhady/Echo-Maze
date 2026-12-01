"""Owner item 8 (2026-11-18 owner test: after a stop, PLACE ROBOT defaulted to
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


def _open_recover(page):
    page.get_by_test_id("btn-estop").click()
    expect(page.get_by_test_id("robot-state-pill")).to_contain_text("FAULT_ESTOP", timeout=5000)
    page.get_by_test_id("btn-recover").click()
    return page.get_by_test_id("recover-confirm-btn")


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


def test_recover_prefills_last_known_pose_and_sim_position(live_stack, bridge_state):
    """The form opens with the LAST KNOWN cell; the sim button fills Gazebo truth."""
    fake = live_stack["bridge"].state.ros_node
    snap_realigns = len(fake.realigns)
    # Last known belief pose: (1, 2) facing E; grid 4x4, pitch 365 mm.
    bridge_state.pose_row, bridge_state.pose_col, bridge_state.pose_heading = 1, 2, 1
    bridge_state.maze_rows, bridge_state.maze_cols, bridge_state.cell_size_m = 4, 4, 0.365
    # Gazebo truth: robot actually at (2, 1) facing N (the belief is stale/wrong).
    bridge_state.sim_pose = {"t": time.time(), "x": 0.365, "y": 0.73,
                             "yaw": math.radians(90.0)}
    bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1366, "height": 900})
        page.goto(live_stack["web_url"], wait_until="domcontentloaded")
        expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")
        page.wait_for_timeout(1200)  # one autonomy poll so robotCell = (1,2)
        bridge_state.sim_pose = {"t": time.time(), "x": 0.365, "y": 0.73,
                                 "yaw": math.radians(90.0)}  # refresh: /api/sim/pose is stale after 3 s
        bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)

        confirm = _open_recover(page)
        expect(confirm).to_be_visible(timeout=8000)

        # (1) prefill = last known pose
        assert page.locator('[data-testid="recover-panel"] input[type="number"]').nth(0).input_value() == "1"
        assert page.locator('[data-testid="recover-panel"] input[type="number"]').nth(1).input_value() == "2"

        # (2) sim button shows the truth and fills the form with it
        sim_btn = page.get_by_test_id("recover-use-sim-pos")
        expect(sim_btn).to_be_visible(timeout=5000)
        sim_btn.click()
        assert page.locator('[data-testid="recover-panel"] input[type="number"]').nth(0).input_value() == "2"
        assert page.locator('[data-testid="recover-panel"] input[type="number"]').nth(1).input_value() == "1"

        # the entered (2,1) differs from last known (1,2): first click only warns
        confirm.click()
        expect(page.get_by_test_id("recover-mismatch-warning")).to_be_visible()
        assert len(fake.realigns) == snap_realigns  # no realign yet
        # second click places the truth cell
        confirm.click()
        expect(page.get_by_test_id("robot-state-pill")).to_have_text("ARMED", timeout=15000)
        assert fake.realigns[-1] == (2, 1, 0)
        browser.close()


def test_recover_mismatch_blocks_blind_realign(live_stack, bridge_state):
    """Typing a different cell without confirming twice must NOT realign."""
    fake = live_stack["bridge"].state.ros_node
    snap_realigns = len(fake.realigns)
    bridge_state.pose_row, bridge_state.pose_col, bridge_state.pose_heading = 0, 0, 0
    bridge_state.sim_pose = None  # real robot: no sim button at all

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1366, "height": 900})
        page.goto(live_stack["web_url"], wait_until="domcontentloaded")
        expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")
        page.wait_for_timeout(1200)

        confirm = _open_recover(page)
        expect(confirm).to_be_visible(timeout=8000)
        assert page.get_by_test_id("recover-use-sim-pos").count() == 0

        row_input = page.locator('[data-testid="recover-panel"] input[type="number"]').nth(0)
        row_input.fill("2")

        confirm.click()
        expect(page.get_by_test_id("recover-mismatch-warning")).to_be_visible()
        assert len(fake.realigns) == snap_realigns
        # editing the cell again re-arms the guard: the earlier confirmation
        # must NOT carry over to the new cell (2 -> 3). If the stale flag had
        # survived, this click would have realigned blindly (assert below).
        row_input.fill("3")
        confirm.click()
        expect(page.get_by_test_id("recover-mismatch-warning")).to_contain_text(
            "Placing at (3, 0)", timeout=5000)
        assert len(fake.realigns) == snap_realigns
        # the explicit second click is what places the robot
        confirm.click()
        expect(page.get_by_test_id("robot-state-pill")).to_have_text("ARMED", timeout=15000)
        assert fake.realigns[-1] == (3, 0, 0)
        browser.close()


def test_recover_after_manual_driving_does_not_prefill_stale_cell(live_stack, bridge_state):
    """pose_known=false (manual driving invalidated the brain's belief): the panel must
    NOT prefill the stale cell - it opens EMPTY with the 'Position unknown after manual
    driving' notice and a disabled confirm; the simulator button fills the truth and
    enables placement (design decision 2026-11-18; the owner was prefilled (0,0) while
    the car really stood at (3,0))."""
    fake = live_stack["bridge"].state.ros_node
    snap_realigns = len(fake.realigns)
    # Stale belief (0,0) N; the car REALLY is at (2,1) facing N (Gazebo truth).
    bridge_state.pose_row, bridge_state.pose_col, bridge_state.pose_heading = 0, 0, 0
    bridge_state.pose_known = False
    bridge_state.maze_rows, bridge_state.maze_cols, bridge_state.cell_size_m = 4, 4, 0.365
    bridge_state.sim_pose = {"t": time.time(), "x": 0.365, "y": 0.73,
                             "yaw": math.radians(90.0)}
    bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1366, "height": 900})
        page.goto(live_stack["web_url"], wait_until="domcontentloaded")
        expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")
        page.wait_for_timeout(1200)  # one autonomy poll carries pose_known=false
        bridge_state.sim_pose = {"t": time.time(), "x": 0.365, "y": 0.73,
                                 "yaw": math.radians(90.0)}  # refresh: /api/sim/pose is stale after 3 s
        bridge_state.sim_clock_t = time.time()  # fresh sim heartbeat (clock-based freshness)

        confirm = _open_recover(page)
        expect(confirm).to_be_visible(timeout=8000)

        # (1) the stale cell is NOT prefilled: the form opens empty
        expect(page.get_by_test_id("recover-pose-unknown")).to_be_visible()
        assert page.get_by_test_id("recover-row-empty").is_visible()
        assert page.get_by_test_id("recover-col-empty").is_visible()
        assert confirm.is_disabled()

        # (2) no mismatch confirm is demanded (nothing trusted to mismatch against):
        # the simulator position alone places the truth cell in ONE click.
        sim_btn = page.get_by_test_id("recover-use-sim-pos")
        expect(sim_btn).to_be_visible(timeout=5000)
        sim_btn.click()
        assert not confirm.is_disabled()
        confirm.click()
        expect(page.get_by_test_id("robot-state-pill")).to_have_text("ARMED", timeout=15000)
        assert fake.realigns[-1] == (2, 1, 0)      # the TRUTH cell, not the stale (0,0)
        assert len(fake.realigns) == snap_realigns + 1
        browser.close()
