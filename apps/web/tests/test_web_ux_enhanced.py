"""Tests for enhanced Web UX:
1. Brain stage / fault_reason / robot_state -> plain-language status mapping + Details toggle
2. E-STOP guidance without ARM/DISARM/Recover buttons (owner decision 2026-12-09)
3. Disabled-reason tooltips
4. D-pad press-and-hold and release semantics
"""
import json
import time
from playwright.sync_api import expect
from test_web_cockpit_e2e import live_stack  # noqa: F401
from test_web_modes_e2e import web, Page, moving  # noqa: F401


def test_status_banner_stage_and_fault_mapping(web):
    """Test plain-language mapping for initial open, arming, faults, and details toggle."""
    # 1. First open: Disarmed
    banner_title = web.page.get_by_test_id("status-banner-title")
    banner_msg = web.page.get_by_test_id("status-banner-msg")
    banner_next = web.page.get_by_test_id("status-banner-next")
    
    expect(banner_title).to_contain_text("Place the car")
    expect(banner_msg).to_contain_text("Tap the square where the car stands")
    expect(banner_next).to_contain_text("Next step:")

    # 2. Armed state
    web.arm()
    expect(banner_title).to_contain_text("Ready — Choose a Mode")
    expect(banner_msg).to_contain_text("Motors armed and ready")

    # 3. Details toggle: expands and collapses raw technical telemetry
    details_toggle = web.page.get_by_test_id("status-details-toggle")
    details_content = web.page.get_by_test_id("status-details-content")
    
    expect(details_content).not_to_be_visible()
    details_toggle.click()
    expect(details_content).to_be_visible()
    expect(web.page.get_by_test_id("autonomy-status")).to_be_visible()
    details_toggle.click()
    expect(details_content).not_to_be_visible()


def test_estop_guidance_needs_no_arm_or_recover_button(web):
    """E-STOP stays latched; the banner says how to continue, and there is no ARM, DISARM or Recover button."""
    web.arm()
    web.page.get_by_test_id("btn-estop").click()
    expect(web.page.get_by_test_id("robot-state-pill")).to_contain_text("FAULT_ESTOP")
    expect(web.page.get_by_test_id("status-banner-msg")).to_contain_text("Emergency stop is on. The motors are off.")
    expect(web.page.get_by_test_id("status-banner-next")).to_contain_text("Tap a mission to continue from here")
    for gone in ("btn-arm", "recover-modal"):
        expect(web.page.get_by_test_id(gone)).to_have_count(0)


def test_disabled_reason_tooltips(web):
    """Buttons explain WHY they are disabled on hover/title."""
    # When disarmed:
    autonomous_btn = web.page.get_by_test_id("btn-autonomous")
    escape_btn = web.page.get_by_test_id("btn-escape")
    manual_btn = web.page.get_by_test_id("btn-manual")

    expect(autonomous_btn).to_have_attribute("title", "Pick a target cell on the map first")
    expect(escape_btn).to_have_attribute("title", "Place the car first (Step 2)")
    expect(manual_btn).to_have_attribute("title", "Place the car first (Step 2)")

    # When armed:
    web.arm()
    expect(autonomous_btn).to_have_attribute("title", "Pick a target cell on the map first")
    expect(escape_btn).to_have_attribute("title", "Click to begin autonomous maze escape")


def test_dpad_hold_and_release(web):
    """Test that pressing and holding a D-pad button drives, and releasing stops immediately."""
    web.arm()
    dpad_up = web.page.get_by_test_id("dpad-up")

    # Pointer down starts motion
    box = dpad_up.bounding_box()
    web.page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)
    web.page.mouse.down()

    f = web.wait_for(lambda f: f["pwm_l"] > 0 and f["pwm_r"] > 0, msg="forward PWM on D-pad pointer down")
    assert f["pwm_l"] > 0

    # Hold for 300ms
    web.page.wait_for_timeout(300)
    assert web.frames[-1]["pwm_l"] > 0

    # Pointer up stops motion immediately
    web.page.mouse.up()
    web.wait_for(lambda f: not moving(f), timeout=2.0, msg="stop after D-pad pointer up")
    assert web.teleop[-1]["vx"] == 0 and web.teleop[-1]["wz"] == 0
