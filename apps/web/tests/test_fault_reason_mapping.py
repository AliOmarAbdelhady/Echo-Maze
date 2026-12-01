"""Unit tests for the fault_reason -> plain-language mapping (statusMapping.ts).

User-visible bug (visual check, 2026-11-18): the banner said
"not sure where it is" for fault_reason 'no exit found: every border edge is a
wall'. Every distinct reason the brain can emit must get its OWN correct
sentence; unknown reasons must surface the raw technical text, never a wrong
generic guess.

The inventory below mirrors echomaze_brain (brain_node.py + core/navigator.py)
as of 2026-11-18; dynamic reasons carry representative measured numbers.
Part 1 evaluates the pure function in the browser (Vite-served module).
Part 2 checks the live banner wiring through the fake bridge.
Part 3 checks the manual blocked-ahead notice after an A->B-style arrival.
Part 4 checks the Recover bounded ARM retry against a flaky fake bridge.
"""
from __future__ import annotations

import time

import pytest
from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401  (pytest fixture re-export)

# (fault_reason, expected banner headline)
REASON_INVENTORY = [
    ("E-STOP latched: press DISARM, then PLACE ROBOT, then ARM", "Emergency Stop Active"),
    ("no exit found: every border edge is a wall", "No Exit Found"),
    ("goal unreachable with known walls", "Target Unreachable"),
    ("link lost", "Connection Lost"),
    ("escape not confirmed: side sonars do not read open outside the maze", "Exit Not Confirmed"),
    ("arrival not confirmed: observed walls contradict the map at the goal cell", "Arrival Not Confirmed"),
    ("pose lost: no cell is consistent with recent observations", "Position Lost"),
    ("pose lost: observations contradict the map", "Position Lost"),
    ("position uncertain: front-range travel is ambiguous after FWD", "Position Uncertain"),
    ("position uncertain: front-range travel disagrees with FWD (ruler 300 mm)", "Position Uncertain"),
    ("position uncertain: no front range", "Position Uncertain"),
    ("position uncertain: front range inconsistent after FWD (map open >300 mm, front reads 42 mm)", "Position Uncertain"),
    ("position uncertain: failed FWD travel 535 mm contradicts the map front bands (post-failure reading 0 mm)", "Position Uncertain"),
    ("position uncertain: failed FWD travel ambiguous (190 mm, 0.52 cells)", "Position Uncertain"),
    ("position uncertain: failed FWD (map front bands) crosses an edge the map knows is a wall", "Position Uncertain"),
    ("position uncertain: failed FWD advanced 1 cell(s) (travelled 400 mm) beyond the known grid", "Position Uncertain"),
    ("brain first observed the robot already ARMED; DISARM and place the robot (/brain/realign) or restart echomaze_brain while DISARMED with start_heading matching the direction faced at ARM", "Position Reference Invalid"),
    ("heading frame reset by fresh DISARMED->ARM; DISARM and place the robot (/brain/realign) or restart echomaze_brain with start_heading matching the direction faced at ARM", "Position Reference Reset"),
    ("waiting for DISARMED state before first ARM", "Waiting for First Arm"),
    ("no CELL_OBS after primitive (sensor/link)", "Sensors Not Responding"),
    ("no fresh CELL_OBS to confirm exit / re-sense", "Sensors Not Responding"),
    ("no fresh observation after failed primitive", "Sensors Not Responding"),
    ("FWD_CELL blocked repeatedly (obstacle within stopping distance)", "Path Blocked"),
    ("FWD_CELL failed twice (obstacle blocked)", "Move Failed Twice"),
    ("FWD_CELL failed twice (obstacle blocked); position ambiguous", "Move Failed Twice"),
    ("TURN_180 failed twice (timeout)", "Move Failed Twice"),
]

UNKNOWN_REASON = "totally novel fault xyz-123"


class _BridgeStateSnapshot:
    """The fake bridge's state dict is MODULE-GLOBAL and shared by every test
    module in one pytest process; restore exactly what a test touched so later
    modules (e.g. test_web_cockpit_e2e) start from the fixture's clean state."""

    FIELDS = (
        "autonomy_mode", "autonomy_stage", "autonomy_fault_reason",
        "robot_state", "armed", "front_range_mm", "state_hold",
    )

    def __init__(self, bridge):
        self.bridge = bridge
        if bridge is None:
            self.saved = None
            return
        self.saved = {f: getattr(bridge.state, f, None) for f in self.FIELDS}

    def restore(self):
        if not self.saved:
            return
        for f, v in self.saved.items():
            setattr(self.bridge.state, f, v)


class _FailedArmFuture:
    """Future-like object mirroring a firmware ARM rejection (success=False)."""

    success = False
    message = "ERR_BAD_STATE"

    def result(self):
        return self

    def done(self):
        return True


def _describe(page, reason: str) -> dict:
    return page.evaluate(
        """async (reason) => {
            const m = await import('/src/statusMapping.ts');
            const w = m.describeFaultReason(reason);
            return { headline: w.headline, description: w.description, nextAction: w.nextAction };
        }""",
        reason,
    )


def test_every_brain_fault_reason_maps_to_its_own_sentence(live_stack):
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        page.goto(live_stack["web_url"], wait_until="domcontentloaded")
        expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")

        for reason, expected_headline in REASON_INVENTORY:
            w = _describe(page, reason)
            assert w["headline"] == expected_headline, f"{reason!r} -> {w['headline']!r} (want {expected_headline!r})"
            assert w["description"].strip(), f"{reason!r}: empty description"
            assert w["nextAction"].strip(), f"{reason!r}: empty nextAction"
            # the old wrong generic sentence must be gone
            assert "not sure where it is" not in w["description"].lower(), reason

        # unknown reasons surface the raw technical text, never an invented story
        w = _describe(page, UNKNOWN_REASON)
        assert w["headline"] == "Robot Faulted"
        assert UNKNOWN_REASON in w["description"]
        assert "not sure where it is" not in w["description"].lower()
        # and getFriendlyStatus routes fault_reason through the same mapping
        routed = page.evaluate(
            """async (reason) => {
                const m = await import('/src/statusMapping.ts');
                const s = m.getFriendlyStatus({ robotState: 'ARMED', mode: 'ESCAPE', stage: 'FAULT', faultReason: reason });
                return { headline: s.headline, description: s.description };
            }""",
            "no exit found: every border edge is a wall",
        )
        assert routed["headline"] == "No Exit Found"
        assert "wall" in routed["description"].lower()
        browser.close()


def test_banner_shows_no_exit_found_not_lost_position(live_stack):
    bridge = live_stack["bridge"]
    assert bridge is not None, "needs the self-managed fake bridge"
    snap = _BridgeStateSnapshot(bridge)
    bridge.state.autonomy_mode = "ESCAPE"
    bridge.state.autonomy_stage = "FAULT"
    bridge.state.autonomy_fault_reason = "no exit found: every border edge is a wall"
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page(viewport={"width": 1366, "height": 900})
            page.goto(live_stack["web_url"], wait_until="domcontentloaded")
            expect(page.get_by_test_id("status-banner-title")).to_contain_text("No Exit Found", timeout=8000)
            msg = page.get_by_test_id("status-banner-msg").inner_text().lower()
            assert "not sure where it is" not in msg
            assert "wall" in msg
            browser.close()
    finally:
        snap.restore()


def test_manual_forward_notice_when_wall_ahead(live_stack):
    """After an A->B-style arrival (~40 mm from the wall ahead), forward is
    refused by the firmware's motion-time obstacle stop. The web must SAY so
    instead of silently doing nothing (bug d web half)."""
    bridge = live_stack["bridge"]
    assert bridge is not None
    snap = _BridgeStateSnapshot(bridge)
    bridge.state.front_range_mm = 40
    bridge.state.robot_state = "ARMED"
    bridge.state.armed = True
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page(viewport={"width": 1366, "height": 900})
            page.goto(live_stack["web_url"], wait_until="domcontentloaded")
            expect(page.get_by_test_id("robot-state-pill")).to_contain_text("ARMED", timeout=8000)
            time.sleep(0.6)  # let at least one 20 Hz ws frame with range_mm=40 land in page state
            page.keyboard.press("ArrowUp")
            notice = page.get_by_test_id("manual-block-notice")
            expect(notice).to_be_visible(timeout=3000)
            expect(notice).to_contain_text("Forward is refused")
            expect(notice).to_contain_text("40")
            browser.close()
    finally:
        snap.restore()


def test_recover_retries_arm_until_confirmed(live_stack):
    """Recover waits for the CONFIRMED robot state at each step and retries a
    rejected ARM within bounds (bug c web half): a bridge whose first two ARM
    attempts fail must still recover to ARMED."""
    bridge = live_stack["bridge"]
    assert bridge is not None
    fake = bridge.state.ros_node
    original_call_arm = fake.call_arm
    failures = {"left": 2}

    def flaky_call_arm():
        if failures["left"] > 0:
            failures["left"] -= 1
            fake._telemetry("DISARMED")
            return _FailedArmFuture()
        return original_call_arm()

    snap = _BridgeStateSnapshot(bridge)
    fake.call_arm = flaky_call_arm
    try:
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page(viewport={"width": 1366, "height": 900})
            page.goto(live_stack["web_url"], wait_until="domcontentloaded")
            expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")

            # open Recover from an E-STOP-latched state
            page.get_by_test_id("btn-estop").click()
            expect(page.get_by_test_id("robot-state-pill")).to_contain_text("FAULT_ESTOP", timeout=5000)
            page.get_by_test_id("btn-recover").click()
            confirm = page.get_by_test_id("recover-confirm-btn")
            expect(confirm).to_be_visible(timeout=8000)
            confirm.click()

            # two refused ARMs, then success: the pill must end ARMED anyway
            expect(page.get_by_test_id("robot-state-pill")).to_have_text("ARMED", timeout=15000)
            browser.close()
    finally:
        fake.call_arm = original_call_arm
        snap.restore()
