"""Honest manual-wheels display (design decision, 2026-11-18).

During the live wedge hold (wedge_20261118-183656 browser_after_hold.png) the HUD
showed 'PWM (L/R) 255 / 255' and the banner said 'Driving Manually - driving
active' while forward was REFUSED and the motors were 0. The website must show
what the motors ACTUALLY do: the firmware-APPLIED PWM (bridge /manual_wheels ->
ui_bridge pwm_source='firmware_applied') or a clear 'forward blocked' state.
Never the requested value shown as if applied.

Mobile parity note: apps/mobile is NOT touched by the web worker; the mobile
worker mirrors the same fields (pwm_source, manual_blocked) - see the final
report's field-change list.
"""
from __future__ import annotations

import time

from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401  (pytest fixture re-export)


def _goto(page, live_stack):
    page.goto(live_stack["web_url"], wait_until="domcontentloaded")
    expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")


def test_hud_shows_applied_zero_and_blocked_state_while_forward_refused(live_stack):
    st = live_stack["bridge"].state
    st.armed = True
    st.robot_state = "ARMED"
    st.pwm_l = 255                      # requested by the held key...
    st.pwm_r = 255
    st.pwm_applied = {"l": 0, "r": 0, "blocked": "obstacle", "age_ms": 210.0}

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        _goto(page, live_stack)

        # HUD: firmware-applied 0/0 with a visible blocked marker - the requested
        # 255/255 must never appear as if applied.
        hud = page.get_by_test_id("pwm-applied-blocked")
        expect(hud).to_contain_text("0 / 0")
        expect(hud).to_contain_text("FORWARD BLOCKED")
        expect(page.get_by_test_id("pwm-applied")).to_have_count(0)

        # Banner + live notice while the forward key is held: 'blocked', not
        # 'driving active'.
        page.keyboard.down("ArrowUp")
        try:
            expect(page.get_by_test_id("manual-blocked-live")).to_be_visible()
            expect(page.get_by_test_id("manual-blocked-live")).to_contain_text("blocked")
            expect(page.locator("text=Forward Blocked").first).to_be_visible()
            expect(page.get_by_text("driving active")).to_have_count(0)
        finally:
            page.keyboard.up("ArrowUp")
        browser.close()


def test_hud_shows_requested_fallback_without_manual_wheels_bridge(live_stack):
    st = live_stack["bridge"].state
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        _goto(page, live_stack)
        # Set the state AFTER the page settles: the previous test's closing browser
        # can emit one last teleop stop (ArrowKeyController.detach) that would
        # otherwise zero pwm_l mid-test (measured: stray POST ~1 s after close).
        time.sleep(1.0)
        st.armed = True
        st.robot_state = "ARMED"
        st.pwm_applied = None               # pre-topic bridge: explicit fallback
        st.pwm_l = 120
        st.pwm_r = 120
        hud = page.get_by_test_id("pwm-applied")
        expect(hud).to_contain_text("120 / 120", timeout=8000)
        # the '(req)' marker lives in the tile LABEL (fallback = requested values shown)
        label = page.locator("span", has_text="PWM APPLIED").first
        expect(label).to_contain_text("(req)")
        browser.close()


def test_status_mapping_blocked_overrides_driving_active(live_stack):
    """Pure mapping check in the browser: blocked wins over 'driving active'."""
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        _goto(page, live_stack)
        out = page.evaluate(
            """async () => {
                const m = await import('/src/statusMapping.ts');
                const blocked = m.getFriendlyStatus({
                    robotState: 'ARMED', mode: 'MANUAL', stage: 'IDLE',
                    keysActive: true, manualBlocked: 'obstacle',
                });
                const driving = m.getFriendlyStatus({
                    robotState: 'ARMED', mode: 'MANUAL', stage: 'IDLE',
                    keysActive: true, manualBlocked: '',
                });
                return {
                    blocked: { headline: blocked.headline, severity: blocked.severity },
                    driving: { headline: driving.headline, severity: driving.severity },
                };
            }"""
        )
        assert out["blocked"]["headline"] == "Forward Blocked"
        assert out["blocked"]["severity"] == "warning"
        assert out["driving"]["headline"] == "Driving Manually"
        assert out["driving"]["severity"] == "success"
        browser.close()


def test_blocked_dpad_hold_shows_forward_blocked_banner(live_stack):
    st = live_stack["bridge"].state
    fields = ("armed", "robot_state", "pwm_applied", "autonomy_mode", "autonomy_stage")
    saved = {key: getattr(st, key) for key in fields}
    try:
        st.armed = True
        st.robot_state = "ARMED"
        st.autonomy_mode = "MANUAL"
        st.autonomy_stage = "IDLE"
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page()
            _goto(page, live_stack)
            up = page.get_by_test_id("dpad-up")
            up.scroll_into_view_if_needed()
            box = up.bounding_box()
            page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)
            page.mouse.down()
            try:
                st.pwm_applied = {"l": 0, "r": 0, "blocked": "obstacle", "age_ms": 100.0}
                expect(page.get_by_test_id("status-banner-title")).to_have_text("Forward Blocked")
                expect(page.get_by_test_id("pwm-applied-blocked")).to_contain_text("0 / 0")
            finally:
                page.mouse.up()
            expect(page.get_by_test_id("status-banner-title")).not_to_have_text("Forward Blocked")
            browser.close()
    finally:
        for key, value in saved.items():
            setattr(st, key, value)
