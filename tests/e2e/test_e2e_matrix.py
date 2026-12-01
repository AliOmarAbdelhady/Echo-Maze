from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import httpx
import pytest
from websockets.sync.client import connect as ws_connect

from conftest import OdomWatcher, arm_and_wait, ROOT, assert_solved_against_oracle, component_restart, maze_state, ros_command, scenario_timeout, start_maze, trigger_solve


SEEDS = (11, 23, 37, 51, 79)


@pytest.mark.parametrize("stack", [(size, seed, 0.0) for size in (4, 8) for seed in SEEDS], indirect=True)
@scenario_timeout(900)
def test_s1_explore_to_goal_arrives_on_ground_truth(stack):
    """Ten cold starts: 4x4 and 8x8, each with five distinct seeds; stages EXPLORING -> COMPLETED."""
    state = stack["maze"]
    assert state["metadata"]["rows"] == state["metadata"]["cols"] == stack["size"]
    assert state["metadata"]["seed"] == stack["seed"]
    solved = trigger_solve(timeout=720)
    assert_solved_against_oracle(solved, state)


@pytest.mark.parametrize("stack", [(8, 106, 0.55)], indirect=True)
@scenario_timeout(900)
def test_s2_loop_maze_solve(stack):
    maze = stack["maze"]
    nodes = maze["metadata"]["rows"] * maze["metadata"]["cols"]
    edges = sum(not maze["cells"][r][c][side] for r in range(8) for c in range(8) for side in ("north", "east"))
    assert edges >= nodes, f"generator did not produce a cycle: vertices={nodes}, edges={edges}"
    solved = trigger_solve(timeout=720)
    assert_solved_against_oracle(solved, maze)


@pytest.mark.parametrize("stack", [(8, 7, 0.0)], indirect=True)
@scenario_timeout(900)
def test_s3_dead_end_heavy_maze_solve(stack):
    maze = stack["maze"]["cells"]
    degrees = []
    for r, row in enumerate(maze):
        for c, cell in enumerate(row):
            degree = sum(not cell[side] for side in ("north", "east", "south", "west"))
            if (r, c) not in (tuple(stack["maze"]["metadata"]["start_cell"]), *map(tuple, stack["maze"]["metadata"]["goal_cells"])):
                degrees.append(degree)
    dead_ends = sum(degree == 1 for degree in degrees)
    assert dead_ends >= 8, f"maze is not dead-end-heavy: {dead_ends} cul-de-sacs"
    solved = trigger_solve(timeout=720)
    assert_solved_against_oracle(solved, stack["maze"])


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(90)
def test_s4_link_drop_stops_motion_within_watchdog_and_reconnects(stack, api, component_restart):
    arm_and_wait()
    watcher = OdomWatcher()
    try:
        start_maze()
        watcher.wait_velocity(lambda vx: abs(vx) > 0.02, 8, "Gazebo ground truth never observed the requested motion")

        bridge_pid = int((ROOT / "logs/e2e-pids/echomaze_bridge.pid").read_text())
        lost_at = time.monotonic()
        os.killpg(bridge_pid, signal.SIGKILL)  # hard link drop: SIGTERM lets the bridge keep heartbeating ~0.9 s
        stopped_at = watcher.wait_velocity(lambda vx: abs(vx) < 0.02, 0.35,
                                           "Gazebo ground-truth velocity did not reach zero within 350 ms of link loss")
        stopped_at = stopped_at["t"]
        assert stopped_at - lost_at <= 0.35
        component_restart("echomaze_bridge", [str(ROOT / "ros2_ws/install/echomaze_bridge/lib/echomaze_bridge/bridge_node"), "--ros-args", "-p", "host:=127.0.0.1", "-p", "port:=5000"])
        deadline = time.monotonic() + 45
        stage = None
        while time.monotonic() < deadline:
            try:
                stage = maze_state(timeout=8).get("stage")
            except (AssertionError, json.JSONDecodeError):
                pass
            if stage in ("COMPLETED", "FAULT", "IDLE"):
                break
            time.sleep(0.5)
        assert stage in ("COMPLETED", "FAULT", "IDLE"), f"run hung after link restoration: {stage!r}"
        if stage != "COMPLETED":
            watcher.wait_velocity(lambda vx: abs(vx) < 0.02, 2, "robot kept moving after the run aborted")
    finally:
        watcher.close()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(90)
def test_s5_bridge_and_ui_bridge_restart(stack, api, component_restart):
    component_restart("echomaze_bridge", [str(ROOT / "ros2_ws/install/echomaze_bridge/lib/echomaze_bridge/bridge_node"), "--ros-args", "-p", "host:=127.0.0.1", "-p", "port:=5000"])
    component_restart("ui_bridge", [str(ROOT / "ros2_ws/install/echomaze_ui_bridge/lib/echomaze_ui_bridge/ui_bridge_node")])
    response = api.get("/api/status")
    assert response.status_code == 200 and response.json()["source"] == "SIMULATION"


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(45)
def test_s6_battery_sag_disarms(stack, api):
    watcher = OdomWatcher()      # blocks until /odom flows, so arm + lease are fresh below
    try:
        arm_and_wait()
        grant = api.post("/api/teleop/acquire", json={"client_id": "e2e", "duration_ms": 5000})
        assert grant.status_code == 200 and grant.json()["granted"], grant.text
        with ws_connect("ws://127.0.0.1:8080/ws/teleop", open_timeout=3) as ws:
            ws.send(json.dumps({"vx": 0.4, "wz": 0.0, "client_id": "e2e", "ttl_ms": 1500}))
            time.sleep(0.3)  # keep the socket open so the server processes the frame before disconnect
        watcher.wait_velocity(lambda vx: abs(vx) > 0.02, 8, "Gazebo did not start moving before battery sag")
        changed = ros_command("ros2", "param", "set", "/sim_adapter_node", "battery_mv", "6900")
        assert changed.returncode == 0, "sim_adapter battery injection is unavailable: " + changed.stdout + changed.stderr
        watcher.wait_velocity(lambda vx: abs(vx) < 0.02, 8, "Gazebo ground truth kept moving after battery cutoff")
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and api.get("/api/status").json().get("armed"):
            time.sleep(0.1)
        assert api.get("/api/status").json().get("armed") is False, "firmware telemetry did not expose battery disarm"
    finally:
        watcher.close()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(900)
def test_s7_sonar_noise_and_dropout_injection(stack):
    names = ros_command("ros2", "param", "list", "/sim_adapter_node")
    assert names.returncode == 0, names.stdout + names.stderr
    listed = set(names.stdout.split())
    required = {f"sonar.{s}.{f}" for s in ("front", "left", "right") for f in ("noise_sigma_m", "dropout_probability")}
    assert required.issubset(listed), f"sim_adapter lacks sonar fault controls: missing {sorted(required - listed)}"
    for name in sorted(required):
        value = "0.02" if name.endswith("noise_sigma_m") else "0.25"
        result = ros_command("ros2", "param", "set", "/sim_adapter_node", name, value)
        assert result.returncode == 0 and "Set parameter successful" in result.stdout, result.stdout + result.stderr
    solved = trigger_solve(timeout=720)
    assert_solved_against_oracle(solved, stack["maze"])


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(45)
def test_s8_estop_http_api_latches_estop_fault(stack, api):
    watcher = OdomWatcher()      # blocks until /odom flows, so arm + lease are fresh below
    try:
        arm_and_wait()
        grant = api.post("/api/teleop/acquire", json={"client_id": "e2e", "duration_ms": 5000})
        assert grant.status_code == 200 and grant.json()["granted"], grant.text
        with ws_connect("ws://127.0.0.1:8080/ws/teleop", open_timeout=3) as ws:
            ws.send(json.dumps({"vx": 0.4, "wz": 0.0, "client_id": "e2e", "ttl_ms": 1500}))
            time.sleep(0.3)  # keep the socket open so the server processes the frame before disconnect
        watcher.wait_velocity(lambda vx: abs(vx) > 0.02, 8, "Gazebo did not start moving before ESTOP")
        response = api.post("/api/estop")
        assert response.status_code == 200, f"POST /api/estop must issue protocol ESTOP; got {response.status_code}: {response.text}"
        stopped = watcher.wait_velocity(lambda vx: abs(vx) < 0.02, 3, "Gazebo ground truth kept moving after ESTOP")
        assert abs(stopped["vx"]) < 0.02
    finally:
        watcher.close()
    assert response.json().get("status") == "OK"
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        with ws_connect("ws://127.0.0.1:8080/ws/telemetry", open_timeout=2) as ws:
            state = json.loads(ws.recv(timeout=2))
        if state.get("state") == "FAULT_ESTOP" and state.get("pwm_l") == 0 and state.get("pwm_r") == 0:
            return
    pytest.fail("ESTOP did not latch a safe firmware state")


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(45)
def test_s9_teleop_websocket_and_lease_expiry(stack, api):
    watcher = OdomWatcher()      # blocks until /odom flows, so arm + lease are fresh below
    try:
        arm_and_wait()
        grant = api.post("/api/teleop/acquire", json={"client_id": "e2e", "duration_ms": 300})
        assert grant.status_code == 200 and grant.json()["granted"], grant.text
        with ws_connect("ws://127.0.0.1:8080/ws/teleop", open_timeout=3) as ws:
            ws.send(json.dumps({"vx": 0.4, "wz": 0.0, "client_id": "e2e", "ttl_ms": 300}))
            time.sleep(0.3)  # keep the socket open so the server processes the frame before disconnect
        watcher.wait_velocity(lambda vx: abs(vx) > 0.02, 8, "teleop did not move the Gazebo plant during active lease")
        time.sleep(0.45)
        watcher.wait_velocity(lambda vx: abs(vx) < 0.02, 2, "Gazebo ground truth kept moving after lease expiry")
    finally:
        watcher.close()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(120)
def test_s10_contract_suite_against_live_stack(stack):
    contract_pytest = ROOT / "tests/contract/.venv/bin/pytest"
    env = {k: v for k, v in os.environ.items() if k in ("PATH", "HOME", "LANG")}  # clean env: no ROS PYTHONPATH/plugin autoload-off (needs pytest-asyncio)
    env.update(ECHOMAZE_BASE_URL=stack["base_url"], ECHOMAZE_AUTO_START="0")
    result = subprocess.run([str(contract_pytest), str(ROOT / "tests/contract"), "-q"], cwd=ROOT,
                            env=env, text=True, capture_output=True, timeout=100)
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(900)
def test_s11_tcp_50_to_200ms_jitter_proxy_still_solves(stack, component_restart):
    proxy_log = (ROOT / "logs/tcp-jitter-proxy.log").open("ab")
    proxy = subprocess.Popen([sys.executable, str(ROOT / "tests/e2e/tcp_jitter_proxy.py"),
                              "--listen-port", "5002", "--target-port", "5000",
                              "--min-delay", "50", "--max-delay", "200"],
                             cwd=ROOT, stdout=proxy_log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            with socket.socket() as probe:
                if probe.connect_ex(("127.0.0.1", 5002)) == 0:
                    break
            time.sleep(0.1)
        else:
            pytest.fail("TCP latency proxy did not bind its listener")
        component_restart("echomaze_bridge", [str(ROOT / "ros2_ws/install/echomaze_bridge/lib/echomaze_bridge/bridge_node"), "--ros-args", "-p", "host:=127.0.0.1", "-p", "port:=5002"], timeout=45)
        solved = trigger_solve(timeout=720)
        assert_solved_against_oracle(solved, stack["maze"])
    finally:
        os.killpg(proxy.pid, signal.SIGTERM)
        proxy.wait(timeout=3)
        proxy_log.close()
