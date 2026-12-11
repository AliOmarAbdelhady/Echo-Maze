"""Playwright: arrow-key teleop (hold/release/blur, no stuck motion) and map click-to-go / Escape.

Shares the live_stack fixture with test_web_cockpit_e2e.py (own UI bridge on :8080 + Vite,
or ECHOMAZE_WEB_BASE_URL / ECHOMAZE_GATEWAY_BASE_URL for an externally managed stack).
"""
from __future__ import annotations

import json
import time

import pytest
from playwright.sync_api import expect, sync_playwright

from test_web_cockpit_e2e import live_stack  # noqa: F401  (pytest fixture re-export)


class Page:
    """Browser page + captured telemetry frames and /ws/teleop POSTs."""

    def __init__(self, pw, url, gateway=None):
        self.gateway = gateway
        self.browser = pw.chromium.launch(headless=True)
        self.page = self.browser.new_page(viewport={"width": 1366, "height": 900})
        self.frames: list[dict] = []
        self.teleop: list[dict] = []

        def on_ws(ws):
            if "/ws/telemetry" in ws.url:
                ws.on("framereceived", self._on_frame)

        def on_request(req):
            if req.url.endswith("/ws/teleop") and req.method == "POST":
                try:
                    self.teleop.append({"t": time.monotonic(), **json.loads(req.post_data or "{}")})
                except ValueError:
                    pass

        self.page.on("websocket", on_ws)
        self.page.on("request", on_request)
        self.page.goto(url, wait_until="domcontentloaded")
        expect(self.page.get_by_test_id("connection-status-pill")).to_contain_text("UI BRIDGE CONNECTED")

    def _on_frame(self, payload):
        payload = payload.decode() if isinstance(payload, bytes) else payload
        try:
            self.frames.append(json.loads(payload))
        except ValueError:
            pass

    def wait_for(self, pred, timeout=3.0, msg="condition"):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.frames and pred(self.frames[-1]):
                return self.frames[-1]
            self.page.wait_for_timeout(25)
        raise AssertionError(f"timeout waiting for {msg}; last frame={self.frames[-1] if self.frames else None}")

    def arm(self):
        """No ARM button since 2026-12-09 (missions arm the car); tests arm through the gateway API."""
        _post(self.gateway, "/api/arm")
        expect(self.page.get_by_text("ARMED", exact=True)).to_be_visible(timeout=3000)

    def close(self):
        self.browser.close()


def _post(base, path, body=None):
    import urllib.request

    req = urllib.request.Request(
        base + path, data=json.dumps(body or {}).encode(), headers={"Content-Type": "application/json"}, method="POST"
    )
    try:
        urllib.request.urlopen(req, timeout=3).read()
    except Exception:
        pass


@pytest.fixture
def web(live_stack):  # noqa: F811
    base = live_stack["gateway_url"]
    _post(base, "/api/autonomy/start", {"mode": "MANUAL"})
    _post(base, "/api/disarm")
    with sync_playwright() as pw:
        w = Page(pw, live_stack["web_url"], base)
        w.page.mouse.click(5, 5)  # focus the page body (not an input)
        yield w
        w.close()
    _post(base, "/api/autonomy/start", {"mode": "MANUAL"})
    _post(base, "/api/disarm")


def moving(f):
    return f.get("pwm_l", 0) != 0 or f.get("pwm_r", 0) != 0


def test_arrow_up_hold_moves_and_keyup_stops(web):
    web.arm()
    web.page.keyboard.down("ArrowUp")
    web.wait_for(lambda f: f["pwm_l"] > 0 and f["pwm_r"] > 0, msg="forward PWM after keydown")
    # hold well past the 300 ms TTL and the 2 s lease: auto-repeat + refresh must keep it moving
    for _ in range(10):
        web.page.keyboard.down("ArrowUp")  # repeat event
        web.page.wait_for_timeout(300)
        assert web.frames[-1]["pwm_l"] > 0, "motion lapsed while the key is still held"
    web.page.keyboard.up("ArrowUp")
    t_up = time.monotonic()
    web.wait_for(lambda f: not moving(f), timeout=1.0, msg="stop after keyup")
    assert web.teleop[-1]["vx"] == 0 and web.teleop[-1]["wz"] == 0, "keyup must send an explicit zero"
    n = len(web.teleop)
    web.page.wait_for_timeout(1200)
    assert not moving(web.frames[-1]), "stuck-key motion after release"
    assert all(c["vx"] == 0 and c["wz"] == 0 for c in web.teleop[n:]), "motion command sent after release"
    assert time.monotonic() - t_up < 6


def test_left_right_turn_and_combination(web):
    web.arm()
    web.page.keyboard.down("ArrowLeft")
    f = web.wait_for(lambda f: moving(f), msg="left turn")
    assert f["pwm_r"] > f["pwm_l"], f"ArrowLeft must turn left (right wheel faster): {f}"
    web.page.keyboard.up("ArrowLeft")
    web.wait_for(lambda f: not moving(f), msg="stop")
    web.page.keyboard.down("ArrowRight")
    f = web.wait_for(lambda f: moving(f), msg="right turn")
    assert f["pwm_l"] > f["pwm_r"]
    # ArrowUp + ArrowRight together = forward arc; releasing one keeps the other
    web.page.keyboard.down("ArrowUp")
    web.wait_for(lambda f: f["pwm_l"] > 0 and f["pwm_r"] > 0 and f["pwm_l"] > f["pwm_r"], msg="forward arc")
    web.page.keyboard.up("ArrowRight")
    web.wait_for(lambda f: f["pwm_l"] == f["pwm_r"] and f["pwm_l"] > 0, msg="straight after releasing right")
    web.page.keyboard.up("ArrowUp")
    web.wait_for(lambda f: not moving(f), msg="stop")


def test_window_blur_and_hidden_tab_stop_immediately(web):
    web.arm()
    web.page.keyboard.down("ArrowDown")
    web.wait_for(lambda f: f["pwm_l"] < 0, msg="reverse")
    n = len(web.teleop)
    web.page.evaluate("window.dispatchEvent(new Event('blur'))")
    web.wait_for(lambda f: not moving(f), timeout=1.0, msg="stop on blur")
    assert any(c["vx"] == 0 and c["wz"] == 0 for c in web.teleop[n:]), "blur must send an explicit zero"
    # key still 'down' in the OS sense: a later repeat after blur must not restart motion until a fresh keydown
    web.page.keyboard.up("ArrowDown")
    web.page.wait_for_timeout(500)
    assert not moving(web.frames[-1])

    web.page.keyboard.down("ArrowUp")
    web.wait_for(lambda f: f["pwm_l"] > 0, msg="forward")
    n = len(web.teleop)
    web.page.evaluate(
        "Object.defineProperty(document,'hidden',{value:true,configurable:true});"
        "document.dispatchEvent(new Event('visibilitychange'))"
    )
    web.wait_for(lambda f: not moving(f), timeout=1.0, msg="stop when tab hidden")
    assert any(c["vx"] == 0 and c["wz"] == 0 for c in web.teleop[n:])
    web.page.evaluate("Object.defineProperty(document,'hidden',{value:false,configurable:true})")
    web.page.keyboard.up("ArrowUp")


def test_arrow_keys_ignored_while_typing_in_a_field(web):
    web.arm()
    web.page.evaluate(
        "const i=document.createElement('input');i.id='probe';document.body.appendChild(i);i.focus();"
    )
    web.page.keyboard.down("ArrowUp")
    web.page.wait_for_timeout(500)
    assert not moving(web.frames[-1]), "arrow keys in a text field must not drive the robot"
    web.page.keyboard.up("ArrowUp")


def _click_cell(web, row, col, rows=8, cols=8, cell_m=0.35):
    canvas = web.page.get_by_test_id("maze-map")
    box = canvas.bounding_box()
    view = canvas.evaluate("""el => ({
        width: el.width, height: el.height, left: Number(el.dataset.mapLeft),
        bottom: Number(el.dataset.mapBottom), cell: Number(el.dataset.mapCellPx)
    })""")
    x = (view["left"] + (col + 0.5) * view["cell"]) * box["width"] / view["width"]
    y = (view["bottom"] - (row + 0.5) * view["cell"]) * box["height"] / view["height"]
    canvas.click(position={"x": x, "y": y})


def test_click_cell_b_then_autonomous_drives_robot_there(web):
    web.arm()
    _click_cell(web, 3, 4)
    expect(web.page.get_by_test_id("selected-cell")).to_contain_text("(3,4)")
    web.page.get_by_test_id("btn-autonomous").click()
    expect(web.page.get_by_test_id("autonomy-status")).to_contain_text("A_TO_B")
    expect(web.page.get_by_test_id("autonomy-status")).to_contain_text("ARRIVED", timeout=60000)
    expect(web.page.get_by_test_id("robot-cell")).to_contain_text("(3,4)")
    f = web.wait_for(lambda f: abs(f["x"] - 4.5 * 0.35) < 0.2 and abs(f["y"] - 3.5 * 0.35) < 0.2, timeout=5,
                     msg="live pose in telemetry")
    assert f["pose"]["row"] == 3 and f["pose"]["col"] == 4


def test_autonomous_button_disabled_until_a_cell_is_selected(web):
    expect(web.page.get_by_test_id("btn-autonomous")).to_be_disabled()
    _click_cell(web, 1, 1)
    expect(web.page.get_by_test_id("btn-autonomous")).to_be_enabled()


def test_autonomous_when_disarmed_shows_clear_error(web):
    _click_cell(web, 2, 2)
    web.page.get_by_test_id("btn-autonomous").click()
    expect(web.page.get_by_test_id("autonomy-error")).to_contain_text("ARM")


def test_escape_button_and_manual_override(web):
    web.arm()
    web.page.get_by_test_id("btn-escape").click()
    expect(web.page.get_by_test_id("autonomy-status")).to_contain_text("ESCAPE")
    # a manual keypress takes over from the autonomous mode
    web.page.keyboard.down("ArrowUp")
    expect(web.page.get_by_test_id("autonomy-status")).to_contain_text("MANUAL", timeout=5000)
    web.page.keyboard.up("ArrowUp")
    web.page.get_by_test_id("btn-escape").click()
    expect(web.page.get_by_test_id("autonomy-status")).to_contain_text("ESCAPED", timeout=60000)


def test_dpad_left_turns_left_like_arrow_left(web):
    web.arm()
    web.page.get_by_role("button", name="◀").click()
    f = web.wait_for(lambda f: moving(f), msg="dpad left")
    assert web.teleop[-1]["wz"] > 0, "D-pad left must be +wz (CCW)"
    assert f["pwm_r"] > f["pwm_l"]
    web.page.get_by_role("button", name="▶").click()
    f = web.wait_for(lambda f: moving(f) and f["pwm_l"] > f["pwm_r"], msg="dpad right")
    assert web.teleop[-1]["wz"] < 0

def test_maze_toggle_http_failure_rolls_back_and_shows_error(web):
    """EHA-APPS-005 regression: HTTP error on /ws/maze must roll back optimistic state and surface error."""
    def handle_route(route):
        route.fulfill(
            status=503,
            content_type="application/json",
            body=json.dumps({"detail": "Autonomy bridge service unavailable"}),
        )

    web.page.route("**/ws/maze", handle_route)
    btn = web.page.get_by_test_id("btn-maze-toggle")
    expect(btn).to_contain_text("START MAZE")

    btn.click()
    expect(web.page.get_by_test_id("autonomy-error")).to_contain_text("Autonomy bridge service unavailable")
    # State must roll back: button must not say ABORT MAZE
    expect(btn).to_contain_text("START MAZE")
    web.page.unroute("**/ws/maze")


def test_maze_toggle_network_failure_rolls_back_and_shows_error(web):
    """EHA-APPS-005 regression: Network dropout on /ws/maze must roll back optimistic state and surface error."""
    web.page.route("**/ws/maze", lambda route: route.abort())
    btn = web.page.get_by_test_id("btn-maze-toggle")
    expect(btn).to_contain_text("START MAZE")

    btn.click()
    expect(web.page.get_by_test_id("autonomy-error")).to_contain_text("Cannot reach gateway for maze toggle")
    # State must roll back: button must not say ABORT MAZE
    expect(btn).to_contain_text("START MAZE")
    web.page.unroute("**/ws/maze")


def test_place_robot_panel_posts_realign_and_shows_result(web):
    """Tap-to-place: tap a square, tap again to turn the car; cell + facing go to POST /api/brain/realign."""
    seen = []

    def handle(route):
        seen.append(json.loads(route.request.post_data or "{}"))
        route.fulfill(status=200, content_type="application/json",
                      body=json.dumps({"status": "OK", "message": "placed at (2,1) facing S; pick a mission"}))

    web.page.route("**/api/brain/realign", handle)
    expect(web.page.get_by_test_id("place-robot")).to_be_visible()
    expect(web.page.get_by_test_id("btn-place-robot")).to_be_disabled()   # nothing tapped yet
    for _ in range(3):                                   # pick (facing N), then N -> E -> S
        web.page.get_by_test_id("place-cell-2-1").click()
    expect(web.page.get_by_test_id("place-cell-2-1")).to_have_text("↓")
    web.page.get_by_test_id("btn-place-robot").click()
    expect(web.page.get_by_test_id("place-robot-msg")).to_contain_text("placed at (2,1) facing S")
    assert seen == [{"start_row": 2, "start_col": 1, "start_heading": 2}]
    web.page.unroute("**/api/brain/realign")


def test_place_robot_refusal_and_network_failure_are_surfaced(web):
    web.page.get_by_test_id("place-cell-0-0").click()
    web.page.route("**/api/brain/realign", lambda r: r.fulfill(
        status=409, content_type="application/json", body=json.dumps({"detail": "realign refused: robot is ARMED; DISARM first"})))
    web.page.get_by_test_id("btn-place-robot").click()
    expect(web.page.get_by_test_id("autonomy-error")).to_contain_text("DISARM first")
    expect(web.page.get_by_test_id("place-robot-msg")).to_have_count(0)
    web.page.unroute("**/api/brain/realign")
    web.page.route("**/api/brain/realign", lambda r: r.abort())
    web.page.get_by_test_id("btn-place-robot").click()
    expect(web.page.get_by_test_id("autonomy-error")).to_contain_text("Cannot reach gateway to place the robot")
    web.page.unroute("**/api/brain/realign")


def test_place_robot_panel_stays_available_while_armed(web):
    """The gateway stops and disarms the car before placing it, so the grid is always offered."""
    web.arm()
    expect(web.page.get_by_test_id("place-robot")).to_be_visible()
    expect(web.page.get_by_test_id("btn-arm")).to_have_count(0)


def test_a_to_b_refusal_is_announced_after_previous_arrival(web):
    web.arm()
    _click_cell(web, 1, 0)
    button = web.page.get_by_test_id("btn-autonomous")
    button.click()
    expect(web.page.get_by_test_id("autonomy-status")).to_contain_text("ARRIVED", timeout=60000)

    def refuse(route):
        route.fulfill(status=409, json={"detail": "Position uncertain. Place the robot before driving."})

    web.page.route("**/api/autonomy/start", refuse)
    _click_cell(web, 2, 0)
    button.click()
    alert = web.page.get_by_test_id("autonomy-error")
    expect(alert).to_have_attribute("role", "alert")
    expect(alert).to_contain_text("Position uncertain. Place the robot before driving.")


def test_soak_driver_can_press_dpad_below_viewport(web):
    from tests.browser_soak.browser_driver import EchoMazeBrowserDriver

    web.arm()
    web.page.set_viewport_size({"width": 900, "height": 540})
    web.page.evaluate("window.scrollTo(0, 0)")
    dpad = web.page.get_by_test_id("dpad-down")
    assert dpad.bounding_box()["y"] > 540
    driver = EchoMazeBrowserDriver()
    driver.page = web.page
    driver.dpad_press_and_hold("down", duration_sec=0.5)
    assert any(frame["pwm_l"] < 0 and frame["pwm_r"] < 0 for frame in web.frames)
