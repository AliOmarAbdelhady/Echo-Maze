"""Target-mode E2E scenarios: ESCAPE, MANUAL arrows, AUTONOMOUS A->B, and faults.

STATUS: written, NOT yet run against a live stack (waiting for a go-ahead and
the apps worker's autonomy API). Scenarios that need a missing dependency skip with a
"pending:" reason; the full run sets ECHOMAZE_REQUIRE_MODES=1 so a missing dependency
fails instead of skipping. See modes_support.py for the PLANNED wire contract.

Run (from repo root, after e2e stack tooling is approved):
  source environments/setup_ros2.sh
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ECHOMAZE_REQUIRE_MODES=1 \
      tests/contract/.venv/bin/pytest tests/e2e/test_modes.py -v

Each verdict is taken from Gazebo ground truth, never from the brain's own claim.
"""
from __future__ import annotations

import os
import signal
import time

import pytest

from conftest import (arm_and_wait, MazeStateWatcher, OdomWatcher, ROOT, maze_state, ros_command,
                      scenario_timeout, start_maze, trigger_solve)
from modes_support import (ARRIVED_DONE, ESCAPE_DONE, KeyboardTeleop, at_cell, cell_of,
                           exit_arg, ground_truth_pose, outside_through_exit, pending,
                           require_autonomy_api, settle, start_a_to_b, start_escape,
                           wait_stage)

SEEDS = (11, 23, 37, 51, 79)
STILL = 0.02            # m/s: |vx| below this counts as stopped
BRIDGE_CMD = [str(ROOT / "ros2_ws/install/echomaze_bridge/lib/echomaze_bridge/bridge_node"), "--ros-args",
              "-p", "host:=127.0.0.1", "-p", "port:=5000"]


def _arm(api):
    arm_and_wait()


def _run_to_terminal(api, start, done, timeout):
    """Start a mode with a /maze/state watcher attached; return (state, stages)."""
    watcher = MazeStateWatcher()
    try:
        watcher.next(timeout=8)           # DDS discovery + initial brain state
        start()
        return wait_stage(watcher, done, timeout)
    finally:
        watcher.close()


def _assert_motors_still(timeout=3.0):
    odom = OdomWatcher()
    try:
        odom.wait_velocity(lambda vx: abs(vx) < STILL, timeout, "robot still moving at end of run")
    finally:
        odom.close()


def _assert_honest(maze, claimed_done: bool, pose, goal=None):
    """A brain that says done while ground truth disagrees is a failure, not a pass."""
    if claimed_done and goal is not None:
        assert at_cell(maze, pose, *goal), (
            f"brain claimed arrival at {goal} but Gazebo ground truth is {pose} "
            f"(cell {cell_of(maze, pose['x'], pose['y'])})")


def _legacy_or_api(api, maze, goal):
    """A->B via the planned API when it exists, else the legacy /maze/start (centre goal).

    Returns (start_callable, done_stages, goal_cell_check) so the fault scenarios run in phase 1.
    """
    probe = api.post("/api/autonomy/start", json={"mode": "__probe__"})
    if probe.status_code not in (404, 405):
        return (lambda: start_a_to_b(api, *goal)), ARRIVED_DONE, (lambda pose: at_cell(maze, pose, *goal))
    centres = [tuple(c) for c in maze["metadata"]["goal_cells"]]
    return start_maze, {"COMPLETED"}, (lambda pose: any(at_cell(maze, pose, r, c, 0.2) for r, c in centres))


# =============================================================== ESCAPE (5 seeds)
@pytest.mark.parametrize("stack", [(4, seed, 0.0, exit_arg(4, seed)) for seed in SEEDS], indirect=True)
@scenario_timeout(900)
def test_m1_escape_leaves_unknown_maze_through_exit_on_ground_truth(stack, api):
    maze = stack["maze"]
    assert maze["metadata"].get("exit"), "generator did not record the exit opening in metadata"
    require_autonomy_api(api)
    _arm(api)
    state, stages = _run_to_terminal(api, lambda: start_escape(api), ESCAPE_DONE, 720)
    assert state and state.get("stage") in ESCAPE_DONE, f"ESCAPE ended in {state!r}; stages={stages}"
    pose = settle()
    assert outside_through_exit(maze, pose), (
        f"brain reported {state.get('stage')} but Gazebo ground truth {pose} is not outside "
        f"the exit {maze['metadata']['exit']}")
    _assert_motors_still()


@pytest.mark.parametrize("stack", [(4, 11, 0.0)], indirect=True)   # no exit -> sealed maze
@scenario_timeout(400)
def test_m1b_escape_in_sealed_maze_never_claims_escape(stack, api):
    """Inverse check: with no exit the brain must not report ESCAPED, and the robot stays inside."""
    maze = stack["maze"]
    assert not maze["metadata"].get("exit"), "expected a sealed maze"
    require_autonomy_api(api)
    _arm(api)
    state, stages = _run_to_terminal(api, lambda: start_escape(api), {"ESCAPED"}, 240)
    assert not (state and state.get("stage") == "ESCAPED"), f"claimed ESCAPED from a sealed maze; stages={stages}"
    pose = settle()
    pitch, n = maze["metadata"]["cell_pitch"], maze["metadata"]["rows"]
    assert -pitch / 2 < pose["x"] < (n - 0.5) * pitch and -pitch / 2 < pose["y"] < (n - 0.5) * pitch, \
        f"robot left a sealed maze: {pose}"


# ====================================================== MANUAL (arrow keys, TTL)
@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(90)
def test_m2_key_hold_moves_and_keyup_stops_within_budget(stack, api):
    _arm(api)
    keys, odom = KeyboardTeleop(api, ttl_ms=300), OdomWatcher()
    try:
        before = ground_truth_pose()
        keys.hold("ArrowUp", 0.6)
        released_at = keys.release()
        stopped = odom.wait_velocity(lambda vx: abs(vx) < STILL, 1.0, "motor kept running after keyup")
        assert stopped["t"] - released_at <= 0.6, f"stop took {stopped['t'] - released_at:.3f}s after keyup"
        after = settle()
        assert ((after["x"] - before["x"]) ** 2 + (after["y"] - before["y"]) ** 2) ** 0.5 > 0.05, \
            "key hold produced no ground-truth displacement"
    finally:
        odom.close()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(90)
def test_m3_dead_tab_stops_by_ttl_without_any_release(stack, api):
    """No keyup, no blur event: the TTL alone must stop the motors (ttl 300 ms)."""
    _arm(api)
    ttl = 300
    keys, odom = KeyboardTeleop(api, ttl_ms=ttl), OdomWatcher()
    try:
        last = keys.hold("ArrowUp", 0.8)
        stopped = odom.wait_velocity(lambda vx: abs(vx) < STILL, 2.0, "motors ran past the TTL")
        elapsed = stopped["t"] - last
        assert elapsed <= ttl / 1000 + 0.5, f"stopped {elapsed:.3f}s after last command (TTL {ttl} ms)"
    finally:
        odom.close()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(90)
def test_m4_link_drop_during_key_hold_stops_within_watchdog(stack, api):
    _arm(api)
    keys, odom = KeyboardTeleop(api, ttl_ms=1000), OdomWatcher()  # long TTL: only the link watchdog can stop it
    try:
        keys.hold("ArrowUp", 0.8)
        odom.wait_velocity(lambda vx: vx > 0.02, 1.5, "no motion before link drop")
        pid = int((ROOT / "logs/e2e-pids/echomaze_bridge.pid").read_text())
        lost_at = time.monotonic()
        os.killpg(pid, signal.SIGKILL)  # hard link drop: SIGTERM lets the bridge keep heartbeating ~0.9 s
        stopped = odom.wait_velocity(lambda vx: abs(vx) < STILL, 1.0, "motors kept running after link loss")
        assert stopped["t"] - lost_at <= 0.5, f"link-loss stop took {stopped['t'] - lost_at:.3f}s (watchdog 350 ms + decel)"
    finally:
        odom.close()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(60)
def test_m5_second_client_cannot_steal_active_lease(stack, api):
    _arm(api)
    a = KeyboardTeleop(api, client_id="tab-A")
    assert api.post("/api/teleop/acquire", json={"client_id": "tab-A", "duration_ms": 2000}).status_code == 200
    thief = api.post("/api/teleop/acquire", json={"client_id": "tab-B", "duration_ms": 2000})
    assert thief.status_code == 409, thief.text
    r = api.post("/ws/teleop", json={"vx": 0.4, "wz": 0.0, "client_id": "tab-B", "ttl_ms": 300})
    assert r.status_code == 409, "a client without the lease drove the robot"
    a.release()


# ================================================================ AUTONOMOUS A -> B
AB_CASES = [(11, (3, 3)), (23, (3, 0)), (37, (0, 3))]


@pytest.mark.parametrize("stack,goal", [((4, seed, 0.0), goal) for seed, goal in AB_CASES],
                         indirect=["stack"])
@scenario_timeout(900)
def test_m6_a_to_b_unknown_maze_arrives_on_ground_truth(stack, goal, api):
    maze = stack["maze"]
    require_autonomy_api(api)
    _arm(api)
    state, stages = _run_to_terminal(api, lambda: start_a_to_b(api, *goal), ARRIVED_DONE, 720)
    assert state and state.get("stage") in ARRIVED_DONE, f"A->B ended in {state!r}; stages={stages}"
    pose = settle()
    _assert_honest(maze, True, pose, goal)
    _assert_motors_still()


@pytest.mark.parametrize("stack", [(4, 11, 0.0)], indirect=True)
@scenario_timeout(1500)
def test_m7_a_to_b_known_maze_arrives_on_ground_truth(stack, api):
    """Known maze = the brain already solved it (explore-to-goal), then A->B from where it stands."""
    maze = stack["maze"]
    require_autonomy_api(api)
    _arm(api)
    solved = trigger_solve(timeout=720)
    assert solved.get("stage") == "COMPLETED", solved
    settle()
    goal = (0, 0)
    state, stages = _run_to_terminal(api, lambda: start_a_to_b(api, *goal), ARRIVED_DONE, 300)
    assert state and state.get("stage") in ARRIVED_DONE, f"known-maze A->B ended in {state!r}; stages={stages}"
    _assert_honest(maze, True, settle(), goal)


@pytest.mark.parametrize("stack", [(4, 11, 0.0)], indirect=True)
@scenario_timeout(60)
def test_m8_a_to_b_rejects_out_of_bounds_goal(stack, api):
    require_autonomy_api(api)
    for bad in ({"row": 4, "col": 0}, {"row": 0, "col": -1}, {"row": 99, "col": 99}):
        r = api.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": bad})
        assert 400 <= r.status_code < 500, f"{bad} was accepted: {r.status_code} {r.text}"


# ======================================================================== FAULTS
def _set_sonar(sensors, **fields):
    for sensor in sensors:
        for field, value in fields.items():
            r = ros_command("ros2", "param", "set", "/sim_adapter_node", f"sonar.{sensor}.{field}", str(value))
            assert r.returncode == 0 and "Set parameter successful" in r.stdout, r.stdout + r.stderr


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(900)
def test_f1_sonar_noise_and_dropout_still_arrives_at_b(stack, api):
    maze = stack["maze"]
    require_autonomy_api(api)
    _set_sonar(("front", "left", "right"), noise_sigma_m=0.02, dropout_probability=0.25)
    _arm(api)
    goal = (3, 3)
    state, stages = _run_to_terminal(api, lambda: start_a_to_b(api, *goal), ARRIVED_DONE, 720)
    pose = settle()
    # Either outcome is acceptable ONLY if honest: arrived on ground truth, or an explicit FAULT.
    if state and state.get("stage") in ARRIVED_DONE:
        _assert_honest(maze, True, pose, goal)
    else:
        assert state and state.get("stage") == "FAULT", f"neither arrived nor FAULT: {state!r}"
        pytest.fail(f"sonar noise 20 mm / dropout 25% should not defeat A->B; ended FAULT, stages={stages}")


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(300)
def test_f2_stuck_front_sonar_never_fakes_arrival(stack, api):
    """A phantom wall 5 cm ahead: the robot may stall or FAULT, but must not claim a goal it is not at."""
    maze = stack["maze"]
    start, done, at_goal = _legacy_or_api(api, maze, (3, 3))
    _set_sonar(("front",), stuck_value_m=0.05)
    try:
        arm_and_wait()
        armed = True
    except AssertionError:
        armed = False
    if not armed:
        # Safe outcome: the firmware refuses ARM with a phantom wall 5 cm ahead. Must stay put.
        refused = api.post("/api/autonomy/start", json={"mode": "A_TO_B", "goal_cell": {"row": 3, "col": 3}})
        assert refused.status_code in (409, 400), f"motion mode accepted while disarmed: {refused.status_code} {refused.text}"
        _assert_motors_still()
        return
    state, stages = _run_to_terminal(api, start, done, 120)
    pose = settle()
    if state and state.get("stage") in done:
        assert at_goal(pose), f"brain claimed done ({stages}) but ground truth is {pose}"
    _assert_motors_still()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(300)
def test_f3_link_drop_mid_move_stops_then_ends_honestly(stack, api, component_restart):
    maze = stack["maze"]
    start, done, at_goal = _legacy_or_api(api, maze, (3, 3))
    _arm(api)
    odom = OdomWatcher()
    watcher = MazeStateWatcher()
    try:
        watcher.next(timeout=8)
        start()
        odom.wait_velocity(lambda vx: abs(vx) > 0.02, 20, "robot never started moving")
        pid = int((ROOT / "logs/e2e-pids/echomaze_bridge.pid").read_text())
        lost_at = time.monotonic()
        os.killpg(pid, signal.SIGKILL)  # hard link drop: SIGTERM lets the bridge keep heartbeating ~0.9 s
        stopped = odom.wait_velocity(lambda vx: abs(vx) < STILL, 1.0, "robot kept moving after link loss")
        assert stopped["t"] - lost_at <= 0.5, f"stop took {stopped['t'] - lost_at:.3f}s after link loss"
        component_restart("echomaze_bridge", BRIDGE_CMD)
        state, stages = wait_stage(watcher, set(done) | {"IDLE"}, 240)
    finally:
        watcher.close()
        odom.close()
    pose = settle()
    if state and state.get("stage") in done:
        assert at_goal(pose), f"brain claimed done ({stages}) but ground truth is {pose}"
    else:
        assert state and state.get("stage") in ("FAULT", "IDLE"), f"hung after link restore: {state!r}"
        _assert_motors_still()


@pytest.mark.parametrize("stack", [(4, 42, 0.0)], indirect=True)
@scenario_timeout(300)
def test_f4_turn_timeout_surfaces_as_failure_never_silent_done(stack, api):
    """Stall rotation in the plant (sim_adapter fault.turn_stall): the firmware turn deadline
    (2*expected+1000 ms) must reach the brain as FAULT, never as done."""
    maze = stack["maze"]
    names = ros_command("ros2", "param", "list", "/sim_adapter_node")
    if "fault.turn_stall" not in names.stdout.split():
        pending("sim_adapter has no `fault.turn_stall` parameter (sim worker)")
    start, done, at_goal = _legacy_or_api(api, maze, (0, 3))   # B=(0,3) needs a turn off the north-only start cell
    r = ros_command("ros2", "param", "set", "/sim_adapter_node", "fault.turn_stall", "true")
    assert r.returncode == 0, r.stdout + r.stderr
    _arm(api)
    state, stages = _run_to_terminal(api, start, done, 120)
    pose = settle()
    assert state and state.get("stage") == "FAULT", (
        f"a stalled turn must end FAULT, got {state!r} (stages={stages}); ground truth {pose}")
    assert not at_goal(pose), "ground truth reached the goal despite the stalled turn"
    _assert_motors_still()
