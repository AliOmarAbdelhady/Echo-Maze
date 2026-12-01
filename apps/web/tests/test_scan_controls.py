"""Offline browser coverage for Scan control requests and honest stage banners."""

import pytest
from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401 - reuse isolated fixture


@pytest.fixture(autouse=True)
def _restore_autonomy_state(live_stack):
    """bridge.state is a process-wide singleton shared across test modules.

    These tests drive SCAN_INCOMPLETE / fault reasons / ARMED robot state into
    the bridge; without a reset the later test_web_cockpit_e2e module inherits
    them (a latched fault refuses its ARM click, and a leftover ARMED state
    makes its get_by_role("ARM MOTORS") substring-match the DISARM MOTORS
    button and click it). Restore a clean DISARMED / MANUAL / IDLE state
    after every test here.
    """
    bridge = live_stack["bridge"]
    if bridge is None:  # external stack: nothing to restore
        yield
        return
    yield
    bridge.apply_robot_state("DISARMED")
    bridge.apply_brain_state({"mode": "MANUAL", "stage": "IDLE", "fault_reason": "", "scan": None})


def _progress(coverage, frontier, *, reason=None):
    complete = not frontier
    return {
        "coverage_pct": coverage, "frontier_count": frontier, "reachable_cells": 4,
        "surveyed_cells": 4 - frontier, "known_edges": 12, "wall_edges": 6,
        "unreachable_cells": 12 if complete else None,
        "unreachable_edges": 28 if complete else None,
        "reason": reason,
    }


def _state(stage, scan):
    return {
        "mode": "SCAN", "stage": stage, "scan": scan,
        "pose": {"row": 0, "col": 0, "heading": 0, "inside_maze": True, "pose_known": True},
    }


def test_scan_start_pause_resume_and_complete(live_stack):
    bridge = live_stack["bridge"]
    bridge.apply_robot_state("ARMED")
    calls = []
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()

        def handle_start(route):
            request = route.request.post_data_json
            calls.append(request)
            stage = "SCANNING" if request["mode"] == "SCAN" else "NAVIGATING"
            body = _state(stage, _progress(50, 2))
            body["mode"] = request["mode"]
            body["goal"] = request.get("goal_cell")
            bridge.apply_brain_state(body)
            route.fulfill(json={"status": "ACCEPTED", **body})

        def handle_stop(route):
            calls.append("stop")
            state = _state("SCAN_STOPPING", _progress(50, 2))
            bridge.apply_brain_state(state)
            route.fulfill(status=202, json={"status": "ACCEPTED", **state})

        page.route("**/api/autonomy/start", handle_start)
        page.route("**/api/autonomy/stop", handle_stop)
        page.goto(live_stack["web_url"])
        start = page.get_by_test_id("btn-scan")
        stop = page.get_by_test_id("btn-stop-scan")
        progress = page.get_by_test_id("scan-progress")
        title = page.get_by_test_id("status-banner-title")

        expect(page.get_by_text("Maps the maze and records the exit without leaving.")).to_be_visible(timeout=2500)
        expect(start).to_have_text("Start scan")
        start.click()
        expect(stop).to_have_text("Stop scanning")
        expect(progress).to_contain_text("50")
        expect(progress).to_contain_text("2")
        stop.click()

        expect(start).to_be_disabled()
        expect(title).to_contain_text("Stopping")
        bridge.apply_brain_state(_state("SCAN_PAUSED", _progress(50, 2)))
        expect(start).to_have_text("Resume scan")
        expect(start).to_be_enabled()
        start.click()

        bridge.apply_brain_state(_state("SCANNING", _progress(100, 0)))
        expect(progress).to_contain_text("100")
        expect(title).not_to_contain_text("Scan complete")
        bridge.apply_brain_state(_state("SCAN_COMPLETE", _progress(100, 0)))
        expect(title).to_contain_text("Scan complete")
        expect(page.get_by_test_id("status-banner-msg")).to_contain_text("6 walls")
        assert calls == [{"mode": "SCAN"}, "stop", {"mode": "SCAN"}]
        for name in ("btn-escape", "btn-autonomous", "btn-manual", "btn-arm", "btn-estop"):
            expect(page.get_by_test_id(name)).to_be_visible()
        browser.close()


def test_incomplete_scan_shows_the_reason_without_completion(live_stack):
    bridge = live_stack["bridge"]
    bridge.apply_robot_state("ARMED")
    bridge.apply_brain_state(
        _state("SCAN_INCOMPLETE", _progress(50, 2, reason="position uncertain: no unique rear anchor")),
    )
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        page.goto(live_stack["web_url"])
        expect(page.get_by_test_id("status-banner-title")).to_contain_text("Scan incomplete", timeout=2500)
        expect(page.get_by_test_id("status-banner-msg")).to_contain_text("no unique rear anchor")
        expect(page.get_by_test_id("scan-progress")).to_contain_text("50")
        browser.close()
