"""Playwright acceptance; set ECHOMAZE_WEB_BASE_URL to reuse an existing live stack."""
from __future__ import annotations

import os
import json
import re
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path
from urllib.parse import parse_qsl, urlencode, urlsplit, urlunsplit

import pytest
import uvicorn
from playwright.sync_api import expect, sync_playwright

ROOT = Path(__file__).resolve().parents[3]
UI_BRIDGE = ROOT / "ros2_ws/src/echomaze_ui_bridge"
# Self-managed bridge port: defaults to an alternate port so test runs never collide with the real :8080 stack.
UI_PORT = int(os.environ.get("ECHOMAZE_UI_PORT", "18080"))


def _free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _wait_http(url: str, process: subprocess.Popen | None = None) -> None:
    import urllib.request

    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if process and process.poll() is not None:
            raise RuntimeError(f"Vite exited early with code {process.returncode}")
        try:
            with urllib.request.urlopen(url, timeout=0.4):
                return
        except Exception:
            time.sleep(0.1)
    raise RuntimeError(f"Timed out waiting for {url}")


def _web_url_with_gateway(web_url: str, gateway_url: str) -> str:
    parts = urlsplit(web_url)
    query = dict(parse_qsl(parts.query))
    query["gateway"] = gateway_url
    return urlunsplit((parts.scheme, parts.netloc, parts.path, urlencode(query), parts.fragment))


def _post_json(url: str, body=None):
    request = urllib.request.Request(url, data=json.dumps(body or {}).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(request, timeout=3) as response:
        return json.loads(response.read() or b"null")


def _get_json(url: str):
    with urllib.request.urlopen(url, timeout=2) as response:
        return json.loads(response.read())


@pytest.fixture(scope="module")
def live_stack():
    """Use the production UI bridge app at :8080 and a local Vite dev server."""
    external_web_url = os.environ.get("ECHOMAZE_WEB_BASE_URL")
    gateway_url = os.environ.get("ECHOMAZE_GATEWAY_BASE_URL", f"http://127.0.0.1:{UI_PORT}")
    if external_web_url:
        yield {
            "bridge": None,
            "external": True,
            "gateway_url": gateway_url,
            "web_url": _web_url_with_gateway(external_web_url, gateway_url),
        }
        return

    sys.path.insert(0, str(UI_BRIDGE))
    import echomaze_ui_bridge.server as bridge

    from fake_ros_node import FakeUiRosNode
    bridge.state.ros_node = FakeUiRosNode(bridge)   # the real bridge fails closed without a ROS node
    bridge.state.armed = False
    bridge.state.maze_active = False
    bridge.state.maze_stage = "IDLE"
    bridge.state.maze_sim_task = None
    bridge.state.map_payload = None
    bridge.state.battery_mv = 7813
    bridge.state.battery_pct = 73.0
    bridge.state.front_range_mm = 231
    bridge.state.left_range_mm = 422
    bridge.state.right_range_mm = 533

    backend = None
    backend_thread = None

    def start_backend():
        nonlocal backend, backend_thread
        with socket.socket() as probe:
            if probe.connect_ex(("127.0.0.1", UI_PORT)) == 0:
                raise RuntimeError(f"Port {UI_PORT} is already occupied; refusing to test against an unknown backend")
        backend = uvicorn.Server(uvicorn.Config(bridge.app, host="127.0.0.1", port=UI_PORT, log_level="info"))
        backend_thread = threading.Thread(target=backend.run, daemon=True)
        backend_thread.start()
        _wait_http(f"http://127.0.0.1:{UI_PORT}/api/status")
        deadline = time.monotonic() + 5
        while not backend.started and backend_thread.is_alive() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not backend.started:
            raise RuntimeError(f"The requested UI bridge did not bind port {UI_PORT}")

    start_backend()
    web_port = _free_port()
    vite = subprocess.Popen(
        ["pnpm", "--filter", "@rc-car/web", "exec", "vite", "--host", "127.0.0.1", "--port", str(web_port)],
        cwd=ROOT,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    _wait_http(f"http://127.0.0.1:{web_port}", vite)

    yield {
        "bridge": bridge,
        "external": False,
        "gateway_url": f"http://127.0.0.1:{UI_PORT}",
        "start_backend": start_backend,
        "stop_backend": lambda: (setattr(backend, "should_exit", True), backend_thread.join(timeout=4)),
        "web_url": f"http://127.0.0.1:{web_port}?gateway=http://127.0.0.1:{UI_PORT}",
    }

    vite.terminate()
    vite.wait(timeout=5)
    bridge.state.ros_node = None
    backend.should_exit = True
    backend_thread.join(timeout=4)


def test_web_ui_bridge_controls_telemetry_maze_and_reconnect(live_stack):
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1366, "height": 900})
        telemetry_frames = []
        maze_stages = []

        def on_frame(payload):
            payload = payload.decode() if isinstance(payload, bytes) else payload
            try:
                telemetry_frames.append(json.loads(payload))
            except (TypeError, ValueError):
                pass

        def on_websocket(websocket):
            if "/ws/telemetry" in websocket.url:
                websocket.on("framereceived", on_frame)
            elif "/ws/maze" in websocket.url:
                def on_maze_frame(payload):
                    payload = payload.decode() if isinstance(payload, bytes) else payload
                    try:
                        frame = json.loads(payload)
                        stage = frame.get("stage", frame.get("state"))
                        if stage:
                            maze_stages.append(stage)
                    except (TypeError, ValueError):
                        pass
                websocket.on("framereceived", on_maze_frame)

        page.on("websocket", on_websocket)
        page.goto(live_stack["web_url"], wait_until="domcontentloaded")

        connection = page.get_by_test_id("connection-status-pill")
        expect(connection).to_contain_text("UI BRIDGE CONNECTED")
        if live_stack["external"]:
            expect(page.get_by_test_id("battery-voltage")).to_contain_text(re.compile(r"\d+ mV"))
            for sensor in ("sonar-front", "sonar-left", "sonar-right"):
                expect(page.get_by_test_id(sensor)).to_contain_text(re.compile(r"\d+ mm"))
        else:
            expect(page.get_by_test_id("battery-voltage")).to_contain_text("7813 mV")
            expect(page.get_by_test_id("sonar-front")).to_contain_text("231 mm")
            expect(page.get_by_test_id("sonar-left")).to_contain_text("422 mm")
            expect(page.get_by_test_id("sonar-right")).to_contain_text("533 mm")
        assert page.get_by_test_id("maze-map").is_visible()
        deadline = time.monotonic() + 3
        while not telemetry_frames and time.monotonic() < deadline:
            page.wait_for_timeout(25)
        assert telemetry_frames, "No live telemetry frames reached the browser"
        live_frame = telemetry_frames[-1]
        assert isinstance(live_frame.get("battery_mv"), int)
        assert all(isinstance(live_frame.get(key), int) for key in ("range_mm", "left_range_mm", "right_range_mm"))
        assert str(live_frame["battery_mv"]) in page.get_by_test_id("battery-voltage").text_content()
        assert str(live_frame["range_mm"]) in page.get_by_test_id("sonar-front").text_content()
        assert str(live_frame["left_range_mm"]) in page.get_by_test_id("sonar-left").text_content()
        assert str(live_frame["right_range_mm"]) in page.get_by_test_id("sonar-right").text_content()

        assert page.get_by_test_id("btn-arm").count() == 0     # no ARM button since 2026-12-09
        _post_json(f"{live_stack['gateway_url']}/api/arm")
        expect(page.get_by_text("ARMED", exact=True)).to_be_visible(timeout=3000)

        page.get_by_test_id("btn-acquire-lease").click()
        expect(page.get_by_test_id("teleop-lease-status")).to_contain_text("LEASE HELD")
        page.get_by_role("button", name="▲").click()
        deadline = time.monotonic() + 1.0
        while not any(frame.get("pwm_l", 0) != 0 for frame in telemetry_frames) and time.monotonic() < deadline:
            page.wait_for_timeout(25)
        assert any(frame.get("pwm_l", 0) != 0 for frame in telemetry_frames), f"teleop command did not reach live telemetry; recent frames={telemetry_frames[-5:]}"
        if not live_stack["external"]:
            assert live_stack["bridge"].state.armed is True
        deadline = time.monotonic() + 1.0
        while (not telemetry_frames or telemetry_frames[-1].get("pwm_l", 0) != 0) and time.monotonic() < deadline:
            page.wait_for_timeout(25)
        assert telemetry_frames[-1].get("pwm_l", 0) == 0, "teleop TTL did not stop motors"
        deadline = time.monotonic() + 3.0
        while _get_json(f"{live_stack['gateway_url']}/api/teleop/lease") is not None and time.monotonic() < deadline:
            page.wait_for_timeout(50)
        assert _get_json(f"{live_stack['gateway_url']}/api/teleop/lease") is None, "teleop lease did not expire"
        expect(page.get_by_test_id("teleop-lease-status")).to_contain_text("LEASE EXPIRED")
        _post_json(f"{live_stack['gateway_url']}/api/disarm")
        expect(page.get_by_text("DISARMED", exact=True)).to_be_visible(timeout=3000)

        page.get_by_test_id("btn-maze-toggle").click()
        expect(page.get_by_test_id("maze-map-count")).not_to_have_text("MAP OCCUPIED: 0", timeout=3000)
        expect(page.get_by_test_id("maze-status")).to_contain_text("STAGE: SOLVED", timeout=4000)
        assert "SPEED_RUN" in maze_stages, f"maze progression never broadcast SPEED_RUN; received stages={maze_stages}"
        assert maze_stages.index("SPEED_RUN") < maze_stages.index("SOLVED"), f"unexpected maze stage order: {maze_stages}"
        expect(page.get_by_test_id("maze-solved-badge")).to_be_visible()

        _post_json(f"{live_stack['gateway_url']}/api/arm")
        expect(page.get_by_text("ARMED", exact=True)).to_be_visible(timeout=3000)
        estop_frame_start = len(telemetry_frames)
        with page.expect_response("**/api/estop") as estop_response:
            page.get_by_test_id("btn-estop").click()
        assert estop_response.value.status == 200
        expect(page.get_by_text(re.compile(r"DISARMED|FAULT_ESTOP"))).to_be_visible(timeout=3000)
        deadline = time.monotonic() + 2
        while not any(frame.get("state") in ("DISARMED", "FAULT_ESTOP") and frame.get("pwm_l", 0) == 0 for frame in telemetry_frames[estop_frame_start:]) and time.monotonic() < deadline:
            page.wait_for_timeout(25)
        assert any(frame.get("state") in ("DISARMED", "FAULT_ESTOP") and frame.get("pwm_l", 0) == 0 for frame in telemetry_frames[estop_frame_start:])
        if not live_stack["external"]:
            assert live_stack["bridge"].state.armed is False

        if not live_stack["external"]:
            live_stack["stop_backend"]()
            expect(connection).to_contain_text("OFFLINE", timeout=4000)
            live_stack["start_backend"]()
            expect(connection).to_contain_text("UI BRIDGE CONNECTED", timeout=5000)
        browser.close()
