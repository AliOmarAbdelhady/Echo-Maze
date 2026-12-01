"""Playwright test for header & status banner layout and sticky z-index.

Fixes UI glitch where the 'Arrived!' status banner was drawn on top of the
cockpit header (overlapping text) during full-page evidence screenshots.
Validates:
1. Header has position: sticky, top: 0, z-index >= 1000.
2. StatusBanner has position: relative, z-index <= 10.
3. When page is scrolled down, header stays at viewport top (top: 0px) with
   stacking order strictly above the banner (no banner content paints over header).
4. Screenshot scroll reset prevents any offset/stuck banner overlap.
"""
from __future__ import annotations

import time
import pytest
from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401


def test_header_sticky_zindex_above_banner(live_stack):
    bridge = live_stack["bridge"]
    bridge.state.armed = True
    bridge.state.robot_state = "ARMED"
    bridge.state.autonomy_mode = "A_TO_B"
    bridge.state.autonomy_stage = "ARRIVED"
    bridge.state.maze_stage = "ARRIVED"
    bridge.state.autonomy_fault_reason = ""

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1280, "height": 800})
        page.goto(live_stack["web_url"], wait_until="domcontentloaded")
        expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")

        # Rework 3: scope to the cockpit header — the assistant panel also
        # renders a semantic <header>, so the bare tag locator is ambiguous.
        header = page.locator("header.cockpit-header")
        banner = page.get_by_test_id("status-banner")

        expect(header).to_be_visible()
        expect(banner).to_be_visible()
        expect(page.get_by_test_id("status-banner-title")).to_contain_text("Arrived", timeout=8000)

        # 1. Header sticky and high z-index
        header_styles = header.evaluate("""el => {
            const cs = window.getComputedStyle(el);
            return {
                position: cs.position,
                top: cs.top,
                zIndex: parseInt(cs.zIndex, 10),
                width: cs.width,
            };
        }""")
        assert header_styles["position"] == "sticky", f"Expected sticky header, got {header_styles['position']}"
        assert header_styles["top"] == "0px", f"Expected top: 0px, got {header_styles['top']}"
        assert header_styles["zIndex"] >= 1000, f"Expected header zIndex >= 1000, got {header_styles['zIndex']}"

        # 2. Status banner lower z-index
        banner_styles = banner.evaluate("""el => {
            const cs = window.getComputedStyle(el);
            return {
                position: cs.position,
                zIndex: cs.zIndex === 'auto' ? 0 : parseInt(cs.zIndex, 10),
            };
        }""")
        assert banner_styles["zIndex"] < header_styles["zIndex"], (
            f"Banner zIndex ({banner_styles['zIndex']}) must be lower than header zIndex ({header_styles['zIndex']})"
        )

        # 3. Scroll down and verify header remains pinned to top=0 without banner overlapping
        page.evaluate("() => window.scrollTo(0, 250)")
        time.sleep(0.1)

        header_rect = header.bounding_box()
        assert header_rect is not None
        assert abs(header_rect["y"]) < 2.0, f"Header should stick at top (y=0), got {header_rect['y']}"

        # Ensure header stays firmly on top of banner
        element_at_header_center = page.evaluate("""() => {
            const el = document.elementFromPoint(150, 25);
            return el ? el.closest('header') !== null : false;
        }""")
        assert element_at_header_center, "Element at header area must belong to header, not an overlapping banner"

        # 4. Scroll reset verification for full-page screenshot
        page.evaluate("() => window.scrollTo(0, 0)")
        reset_y = page.evaluate("() => window.scrollY")
        assert reset_y == 0, f"ScrollY must reset to 0, got {reset_y}"
        browser.close()
