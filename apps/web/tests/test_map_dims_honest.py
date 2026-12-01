"""Map must show the REAL maze size (design item (e), 2026-11-18).

The live wedge screenshot (wedge_20261118-183656/browser_after_hold.png) showed
a 'large empty grid': the canvas drew a decorative 40 px background grid across
the whole 700x500 canvas while the actual 4x4 maze bounds was a 73 px hairline
rectangle. The map data path was already correct (brain /maze/state rows/cols ->
ui_bridge /api/autonomy -> mazeDims); the rendering made the real size
unreadable. Fix: true cell-pitch grid INSIDE the maze bounds + a prominent
bounds rect + a DOM chip exposing rows x cols x pitch.

These tests prove any maze shape reaching the brain flows visibly to the map
(non-square 5x7, 4x4 default demo, live updates when the brain re-publishes).
"""
from __future__ import annotations

import pytest
from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401  (pytest fixture re-export)


@pytest.fixture(autouse=True)
def _restore_default_maze_dims(live_stack):
    """bridge.state is a process-wide singleton shared across test modules.

    These tests set non-default maze dims (5x7); later modules (e.g.
    test_web_modes_e2e._click_cell) click cells at positions computed for the
    8x8/0.35 DEFAULTS. Reset on teardown or the bleed breaks them.
    """
    st = live_stack["bridge"].state
    if st is None:                      # external stack: nothing to restore
        yield
        return
    saved = (st.maze_rows, st.maze_cols, st.cell_size_m)
    yield
    st.maze_rows, st.maze_cols, st.cell_size_m = saved


def _goto(page, live_stack):
    page.goto(live_stack["web_url"], wait_until="domcontentloaded")
    expect(page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")


def test_map_chip_shows_non_square_maze_size_and_real_pitch(live_stack):
    st = live_stack["bridge"].state
    st.maze_rows = 5
    st.maze_cols = 7
    st.cell_size_m = 0.365

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        _goto(page, live_stack)

        chip = page.get_by_test_id("maze-dims")
        expect(chip).to_contain_text("Maze 5x7", timeout=8000)
        expect(chip).to_contain_text("0.365 m")
        browser.close()


def test_map_chip_tracks_brain_rePublish_and_robot_cell(live_stack):
    st = live_stack["bridge"].state
    st.maze_rows = 4
    st.maze_cols = 4
    st.cell_size_m = 0.365
    st.pose_row = 2
    st.pose_col = 3
    st.pose_inside_maze = True

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page()
        _goto(page, live_stack)

        # 4x4 demo maze: chip shows the real size (not the 8x8 pre-brain default)
        chip = page.get_by_test_id("maze-dims")
        expect(chip).to_contain_text("Maze 4x4", timeout=8000)
        # pose reached the map layer: the chip reports the robot's belief cell
        # (2,3) driven from the same /api/autonomy payload.
        expect(page.get_by_test_id("maze-robot-cell")).to_contain_text("(2,3)", timeout=8000)
        browser.close()


def test_map_and_status_label_provisional_robot_cell(live_stack):
    bridge = live_stack["bridge"]
    st = bridge.state
    saved = (st.pose_row, st.pose_col, st.pose_known, st.pose_inside_maze)
    try:
        bridge.apply_brain_state({"pose": {"row": 2, "col": 3, "pose_provisional": True}})
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page()
            _goto(page, live_stack)

            for testid in ("maze-robot-cell", "robot-cell"):
                expect(page.get_by_test_id(testid)).to_contain_text("Position estimated")

            bridge.apply_brain_state({"pose": {"row": 2, "col": 3, "pose_provisional": False}})
            for testid in ("maze-robot-cell", "robot-cell"):
                expect(page.get_by_test_id(testid)).not_to_contain_text("Position estimated")
            browser.close()
    finally:
        st.pose_row, st.pose_col, st.pose_known, st.pose_inside_maze = saved
        bridge.apply_brain_state({"pose": {"pose_provisional": False, "pose_known": saved[2]}})


@pytest.mark.parametrize("rows,cols,width", [(4, 4, 1440), (4, 4, 390), (5, 7, 390),
                                            (16, 3, 390), (3, 16, 390), (16, 16, 390)])
def test_map_fits_viewport_and_targets_far_corner(live_stack, rows, cols, width):
    import os
    from pathlib import Path

    bridge = live_stack["bridge"]
    state = bridge.state
    fields = ("map_payload", "pose_row", "pose_col", "pose_heading", "pose_inside_maze",
              "autonomy_mode", "autonomy_stage", "autonomy_goal", "maze_active")
    saved = {key: getattr(state, key) for key in fields}
    try:
        bridge.apply_brain_state({
            "mode": "MANUAL", "stage": "IDLE",
            "maze": {"rows": rows, "cols": cols, "cell_size_m": 0.365},
            "pose": {"row": 1, "col": 1, "heading": 0, "inside_maze": True},
        })
        # Feed the normal occupancy grid shape. Its border and an internal wall
        # exercise the renderer alongside the independently selectable grid.
        grid_width, grid_height = 7 * cols + 1, 7 * rows + 1
        data = [0] * (grid_width * grid_height)
        for y in range(grid_height):
            for x in range(grid_width):
                if x in (0, grid_width - 1) or y in (0, grid_height - 1) or (x == 14 and 0 < y < 14):
                    data[y * grid_width + x] = 100
        state.map_payload = {"width": grid_width, "height": grid_height, "data": data,
                             "resolution": 0.365 / 7, "origin": {"x": 0, "y": 0},
                             "stats": {"occupied_cells": data.count(100)}}
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page(viewport={"width": width, "height": 900},
                                    is_mobile=width < 500, has_touch=width < 500)
            _goto(page, live_stack)
            expect(page.get_by_test_id("maze-dims")).to_contain_text(f"Maze {rows}x{cols}")
            canvas = page.get_by_test_id("maze-map")
            expect(page.get_by_test_id("maze-map-count")).to_contain_text(str(data.count(100)))
            box = canvas.bounding_box()
            phase = os.environ.get("ECHOMAZE_MAP_EVIDENCE")
            if phase == "before":
                canvas.click(position={"x": (350 + (cols - 0.5) * 18.25) * box["width"] / 700,
                                       "y": (250 - (rows - 0.5) * 18.25) * box["height"] / 500})
                out = Path("logs/soak/map-fit")
                out.mkdir(parents=True, exist_ok=True)
                canvas.screenshot(path=out / f"before-{rows}x{cols}-{width}.png")

            fit = canvas.evaluate("""el => ({width: el.width, height: el.height,
                left: Number(el.dataset.mapLeft), bottom: Number(el.dataset.mapBottom),
                cell: Number(el.dataset.mapCellPx)})""")
            assert fit["cell"] > 0
            assert fit["left"] >= 0 and fit["left"] + cols * fit["cell"] <= fit["width"]
            assert fit["bottom"] <= fit["height"] and fit["bottom"] - rows * fit["cell"] >= 0
            assert max(cols * fit["cell"] / fit["width"], rows * fit["cell"] / fit["height"]) >= 0.85
            assert fit["cell"] * box["width"] / fit["width"] >= 13
            wall_color = canvas.evaluate("""el => {
                const ctx = el.getContext('2d');
                const cell = Number(el.dataset.mapCellPx);
                return [...ctx.getImageData(Math.floor(Number(el.dataset.mapLeft) + 2 * cell),
                    Math.floor(Number(el.dataset.mapBottom) - 0.5 * cell), 1, 1).data];
            }""")
            assert wall_color[0] > wall_color[1] + 55

            position = {"x": (fit["left"] + (cols - 0.5) * fit["cell"]) * box["width"] / fit["width"],
                        "y": (fit["bottom"] - (rows - 0.5) * fit["cell"]) * box["height"] / fit["height"]}
            if width < 500:
                canvas.tap(position=position)
            else:
                canvas.click(position=position)
            page.get_by_test_id("status-details-toggle").click()
            expect(page.get_by_test_id("selected-cell")).to_have_text(f"B: ({rows-1},{cols-1})")
            if phase == "after":
                out = Path("logs/soak/map-fit")
                out.mkdir(parents=True, exist_ok=True)
                canvas.screenshot(path=out / f"after-{rows}x{cols}-{width}.png")
            browser.close()
    finally:
        for key, value in saved.items():
            setattr(state, key, value)


def test_mode_cards_follow_escape_and_a_to_b_stages(live_stack):
    bridge = live_stack["bridge"]
    state = bridge.state
    saved = (state.autonomy_mode, state.autonomy_stage, state.autonomy_goal,
             state.armed, state.robot_state)
    try:
        state.armed = True
        state.robot_state = "ARMED"
        bridge.apply_brain_state({"mode": "ESCAPE", "stage": "ESCAPING"})
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True)
            page = browser.new_page()
            _goto(page, live_stack)
            escape = page.get_by_test_id("btn-escape")
            expect(escape).to_have_text("ESCAPE RUNNING")
            bridge.apply_brain_state({"mode": "ESCAPE", "stage": "ESCAPED"})
            expect(page.get_by_test_id("status-banner-title")).to_contain_text("Escaped")
            expect(escape).to_have_text("ESCAPED")
            expect(escape).to_be_disabled()
            expect(page.get_by_test_id("card-escape")).not_to_contain_text("ACTIVE")

            bridge.apply_brain_state({"mode": "A_TO_B", "stage": "NAVIGATING", "goal": {"row": 1, "col": 1}})
            expect(page.get_by_test_id("card-autonomous")).to_contain_text("Driving to B")
            bridge.apply_brain_state({"mode": "A_TO_B", "stage": "ARRIVED", "goal": {"row": 1, "col": 1}})
            expect(page.get_by_test_id("card-autonomous")).to_contain_text("Arrived at B")
            expect(page.get_by_test_id("card-autonomous")).not_to_contain_text("Driving to B")
            browser.close()
    finally:
        (state.autonomy_mode, state.autonomy_stage, state.autonomy_goal,
         state.armed, state.robot_state) = saved
