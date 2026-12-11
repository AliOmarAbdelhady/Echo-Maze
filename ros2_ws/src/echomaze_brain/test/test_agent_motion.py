"""/agent/motion (AI agent step b, 2026-11-23): the assistant's cell-accurate motion service.

The handler wraps _execute_primitive_detail (the only motor path) and keeps the belief pose truthful with the
Navigator's travel bookkeeping. Every call below goes over ROS through the real service: the shared Harness of
test_brain_node_modes spins the brain and a fake bridge on a MultiThreadedExecutor, the way the stack does.
"""
import json
import threading
import time

import pytest
import rclpy
from std_msgs.msg import String

from echomaze_interfaces.srv import AgentMotion, Realign
from echomaze_brain.brain_node import (
    AGENT_BACK_CELL, AGENT_FWD_CELL, AGENT_HALT, AGENT_TURN_180, AGENT_TURN_L90, AGENT_TURN_R90,
    EchoMazeBrainNode,
)
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import Direction, WallState

from test_brain_node_modes import make  # noqa: F401  (fixture)

FWD, LEFT, RIGHT, ABOUT, STOP = 1, 2, 3, 4, 5      # what the fake bridge executes


def open_grid(rows, cols):
    """Ground truth: every interior edge OPEN (the outer border is a wall)."""
    gt = MazeMap(rows, cols)
    for r in range(rows):
        for c in range(cols):
            if r + 1 < rows:
                gt.set_wall(r, c, Direction.NORTH, WallState.OPEN)
            if c + 1 < cols:
                gt.set_wall(r, c, Direction.EAST, WallState.OPEN)
    return gt


def _request(code, param=0):
    req = AgentMotion.Request()
    req.primitive_type, req.param = int(code), int(param)
    return req


def _client(h):
    if getattr(h, "agent_cli", None) is None:
        h.agent_cli = h.cli_node.create_client(AgentMotion, "/agent/motion")
        assert h.agent_cli.wait_for_service(timeout_sec=5.0), "the brain does not advertise /agent/motion"
    return h.agent_cli


def ask(h, code, param=0, timeout_s=40.0):
    """/agent/motion over ROS, sent the way the ui_bridge client sends it."""
    fut = _client(h).call_async(_request(code, param))
    _until(lambda: fut.done(), timeout_s, "/agent/motion did not answer in time")
    return fut.result()


def _until(pred, timeout_s, message="condition not reached in time"):
    end = time.time() + timeout_s
    while time.time() < end:
        if pred():
            return
        time.sleep(0.02)
    raise AssertionError(message)


def _wait_published(h, want, timeout_s=5.0):
    end = time.time() + timeout_s
    while time.time() < end:
        if h.states and want(h.states[-1]):
            return h.states[-1]
        time.sleep(0.05)
    last = h.states[-1].get("pose") if h.states else None
    raise AssertionError(f"no /maze/state satisfied the expectation (last pose: {last})")


def pose_of(h):
    p = h.brain._belief_pose
    return (p.r, p.c, p.heading)


# ---------------------------------------------------------------- refusals: nothing moves, nothing changes

@pytest.mark.parametrize("code,param,why", [
    (FWD, 0, "forward takes 1 to 3 cells"),
    (FWD, 4, "forward takes 1 to 3 cells"),
    (AGENT_BACK_CELL, 2, "move_back takes exactly 1 cell"),
    (AGENT_BACK_CELL, 0, "move_back takes exactly 1 cell"),
    (LEFT, 1, "a turn takes no cell count"),
    (RIGHT, 2, "a turn takes no cell count"),
    (ABOUT, 1, "a turn takes no cell count"),
    (6, 0, "unknown primitive type 6"),      # RECENTRE is the brain's own; the agent cannot order it
    (99, 0, "unknown primitive type 99"),
])
def test_bad_request_is_refused_without_touching_the_motors(make, code, param, why):
    h = make(open_grid(4, 4), 4, 4)
    before = pose_of(h)
    for _ in range(2):                       # repeatable: a refusal must leave no half-changed state behind
        r = ask(h, code, param)
        assert r.success is False and why in r.message and r.ticks_traveled == 0
    assert h.fake.executed == [] and pose_of(h) == before and h.brain._manual_pose_valid is True


@pytest.mark.parametrize("states,why", [
    (("DISARMED",), "not ARMED: robot state is DISARMED"),
    ((), "not ARMED: robot state is unknown"),
])
def test_refused_unless_the_firmware_state_is_armed(make, states, why):
    h = make(open_grid(4, 4), 4, 4, initial_states=states)
    for code, param in ((FWD, 1), (LEFT, 0), (ABOUT, 0), (AGENT_BACK_CELL, 1)):
        r = ask(h, code, param)
        assert r.success is False and why in r.message
    assert h.fake.executed == []


@pytest.mark.parametrize("stage", ["EXPLORING", "ESCAPING", "NAVIGATING", "RETURNING", "SPEED_RUN", "SCANNING"])
def test_refused_while_a_mode_owns_the_motors(make, stage):
    h = make(open_grid(4, 4), 4, 4)
    before = pose_of(h)
    for running, st in ((True, stage), (True, "IDLE"), (False, stage)):
        h.brain._running, h.brain.stage = running, st
        try:
            r = ask(h, FWD, 1)
        finally:
            h.brain._running, h.brain.stage = False, "IDLE"
        assert r.success is False and "autonomy is running" in r.message and st in r.message, (running, st, r.message)
    assert h.fake.executed == [] and pose_of(h) == before


def test_refused_while_escape_is_really_driving(make):
    h = make(generate_perfect_maze(6, 6, seed=41), 6, 6)
    assert h.call("ESCAPE").success
    r = ask(h, FWD, 1)
    assert r.success is False and "autonomy is running" in r.message and "ESCAPING" in r.message
    assert h.call("MANUAL").success          # the way out: stop the mode first, then drive
    time.sleep(0.3)
    assert ask(h, LEFT).success is True


def test_refused_while_a_scan_stop_is_in_progress(make):
    h = make(open_grid(4, 4), 4, 4)
    h.brain.nav_mode, h.brain.stage = "SCAN", "SCAN_STOPPING"
    r = ask(h, FWD, 1)
    assert r.success is False and "scan stop in progress" in r.message
    assert h.fake.executed == []


def test_refused_when_the_cell_pitch_is_unknown(tmp_path, monkeypatch):
    meta = tmp_path / "meta.json"
    meta.write_text(json.dumps({"metadata": {
        "rows": 4, "cols": 4, "start_cell": [0, 0], "start_heading": "N", "goal_cells": [[3, 3]]}}))
    rclpy.init()
    try:
        node = EchoMazeBrainNode(start_heading=0, maze_metadata=str(meta))
        assert node._pitch_error
        for s in ("DISARMED", "ARMED"):
            node._on_robot_state(String(data=s))
        monkeypatch.setattr(node, "_execute_primitive_detail",
                            lambda *a, **k: pytest.fail("a primitive was sent although the pitch is unknown"))
        ok, message, ticks = node._agent_motion(AGENT_FWD_CELL, 1)
        assert ok is False and "cell pitch is not established" in message and ticks == 0
        node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("states", [("DISARMED", "ARMED"), ("ARMED",)])   # ARM cycle without realign / born ARMED
def test_refused_while_the_heading_frame_is_invalid(make, states):
    h = make(open_grid(4, 4), 4, 4, initial_states=states)
    if states == ("DISARMED", "ARMED"):
        for s in ("DISARMED", "ARMED"):
            h.brain._on_robot_state(String(data=s))
    assert h.brain._heading_frame_valid is False
    r = ask(h, FWD, 1)
    assert r.success is False and "heading frame invalid" in r.message
    assert "DISARMED" not in r.message and "not armed" not in r.message   # the gateway must not read this as "disarmed"
    assert h.fake.executed == []


def test_forward_may_not_leave_the_maze(make):
    h = make(open_grid(4, 4), 4, 4)
    assert ask(h, FWD, 3).success is True            # (0,0) -> (3,0): the last row
    r = ask(h, FWD, 1)
    assert r.success is False and "would leave the maze" in r.message
    assert h.fake.executed == [FWD] and pose_of(h) == (3, 0, Direction.NORTH)


def test_move_back_needs_a_certain_pose_and_a_known_open_edge_behind(make):
    h = make(open_grid(4, 4), 4, 4)
    assert ask(h, FWD, 1).success is True            # (1,0) facing N: (0,0) is behind
    r = ask(h, AGENT_BACK_CELL, 1)
    assert r.success is False and "not known open" in r.message      # an unscanned map knows nothing about the edge behind
    h.brain.maze_map.set_wall(1, 0, Direction.SOUTH, WallState.WALL, confidence=1.0)
    r = ask(h, AGENT_BACK_CELL, 1)
    assert r.success is False and "not known open" in r.message
    h.brain.maze_map.set_wall(1, 0, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    h.brain._manual_pose_valid = False               # manual driving invalidated the belief
    r = ask(h, AGENT_BACK_CELL, 1)
    assert r.success is False and "not certain" in r.message
    assert h.fake.executed == [FWD] and pose_of(h) == (1, 0, Direction.NORTH)


# ---------------------------------------------------------------- pose bookkeeping

def test_pose_bookkeeping_fwd_turn_and_180(make):
    h = make(open_grid(5, 5), 5, 5)
    b = h.brain
    assert ask(h, FWD, 1).success is True
    assert pose_of(h) == (1, 0, Direction.NORTH) and h.fake.true.as_tuple() == pose_of(h)
    assert b._manual_pose_valid is True
    assert b._manual_ref_pose.as_tuple() == (1, 0, Direction.NORTH)       # the manual dead-reckon restarts here
    assert b._manual_disp_mm == 0.0 and b._manual_rot_deg == 0.0
    assert ask(h, FWD, 2).success is True
    assert pose_of(h) == (3, 0, Direction.NORTH)
    for code, heading in ((LEFT, Direction.WEST), (RIGHT, Direction.NORTH), (ABOUT, Direction.SOUTH),
                          (ABOUT, Direction.NORTH), (RIGHT, Direction.EAST), (LEFT, Direction.NORTH)):
        assert ask(h, code).success is True
        assert pose_of(h) == (3, 0, heading)                              # a turn moves nothing, only the heading
    assert h.fake.true.as_tuple() == pose_of(h)
    assert h.fake.executed == [FWD, FWD, LEFT, RIGHT, ABOUT, ABOUT, RIGHT, LEFT]
    assert b._manual_pose_valid is True
    st = _wait_published(h, lambda s: (s["pose"]["row"], s["pose"]["col"], s["pose"]["heading"]) == (3, 0, 0))
    assert st["pose"]["pose_known"] is True and st["pose"]["pose_provisional"] is False


def test_move_back_is_turn_fwd_turn_and_keeps_the_heading(make):
    h = make(open_grid(4, 4), 4, 4)
    assert ask(h, FWD, 1).success is True                                # (1,0) facing N
    h.brain.maze_map.set_wall(1, 0, Direction.SOUTH, WallState.OPEN)     # scanned: the edge behind is open
    r = ask(h, AGENT_BACK_CELL, 1)
    assert r.success is True and "reversed 1 cell" in r.message
    assert pose_of(h) == (0, 0, Direction.NORTH) == h.fake.true.as_tuple()
    assert h.fake.executed == [FWD, ABOUT, FWD, ABOUT]
    assert h.brain._manual_pose_valid is True


def test_a_finished_navigator_keeps_publishing_the_agent_folded_pose(make):
    """After ARRIVED the Navigator object lives on and /maze/state publishes ITS pose: an agent move must fold
    into it too, or the UI shows the old cell and 'switch to manual' copies the stale pose back."""
    h = make(generate_perfect_maze(4, 4, seed=21), 4, 4)
    assert h.call("A_TO_B", 3, 3).success
    assert h.wait_stage({"ARRIVED", "FAULT"})["stage"] == "ARRIVED"
    assert h.brain.navigator is not None
    r, c, heading = pose_of(h)
    want = (r, c, heading.turn_left())
    assert ask(h, LEFT).success is True
    assert pose_of(h) == want and h.brain.navigator.pose.as_tuple() == want
    _wait_published(h, lambda s: (s["pose"]["row"], s["pose"]["col"], s["pose"]["heading"]) == (r, c, int(want[2])))
    assert h.call("MANUAL").success
    assert pose_of(h) == want


# ---------------------------------------------------------------- travel bookkeeping

def test_no_move_when_the_front_sonar_telemetry_is_silent(make):
    """Found by this suite: a request 20 ms after start-up sampled a stream that had not produced a reading yet,
    the ruler check was skipped and the pose advanced on DONE alone. Without the at-rest reading: no move."""
    h = make(open_grid(4, 4), 4, 4)
    h.fake.range_timer.cancel()
    time.sleep(1.2)                                        # let the last reading go stale
    r = ask(h, FWD, 1, timeout_s=10.0)
    assert r.success is False and "telemetry is silent" in r.message, r.message
    assert h.fake.executed == [] and pose_of(h) == (0, 0, Direction.NORTH)
    assert h.brain._manual_pose_valid is True
    assert ask(h, RIGHT).success is True                   # a turn needs no ruler (now facing E: forward stays inside)
    h.brain.front_require_samples = False                  # the explicit bench opt-out the Navigator also has
    assert ask(h, FWD, 1, timeout_s=10.0).success is True
    assert h.fake.executed == [RIGHT, FWD]


def test_unverified_travel_leaves_the_pose_provisional(make):
    """Firmware reports DONE but the robot never moved (fwd_actual). The front ruler disagrees (MISMATCH k=0)
    and the unscanned map has no wall to corroborate either cell: R30b's withheld correction. The belief
    advances as the best estimate and is NOT trusted from then on."""
    h = make(open_grid(4, 4), 4, 4)
    h.fake.fwd_actual = {1: 0}
    r = ask(h, FWD, 1)
    assert r.success is False and "unverified" in r.message and "withheld" in r.message, r.message
    assert pose_of(h) == (1, 0, Direction.NORTH) and h.fake.true.as_tuple() == (0, 0, Direction.NORTH)
    assert h.brain._manual_pose_valid is False and h.brain.travel_unverified == 1
    st = _wait_published(h, lambda s: s["pose"]["pose_known"] is False)
    assert st["pose"]["row"] == 1
    # No pose-certainty shortcut: a later move the ruler agrees with does not buy the trust back ...
    r = ask(h, FWD, 1)                                  # this one really moves
    assert r.success is True and "still unverified" in r.message, r.message
    assert h.brain._manual_pose_valid is False
    # ... neither does moving back, and autonomy must re-anchor by sonar signature or refuse.
    assert ask(h, AGENT_BACK_CELL, 1).success is False
    r = h.call("A_TO_B", 3, 3)
    assert r.success is False and "position unknown" in r.message, r.message
    assert h.brain.stage == "IDLE" and h.brain._manual_pose_valid is False


def test_map_anchored_ruler_mismatch_corrects_the_belief(make):
    """The same lying DONE, but the map knows the walls: 'did not move' fits the ruler while the commanded
    finish does not -> the Navigator's anchored CORRECT path (STOP, measure again, correct)."""
    h = make(open_grid(4, 4), 4, 4)
    h.fake.gt.set_wall(1, 0, Direction.NORTH, WallState.WALL)          # the truth: a wall one cell ahead
    m = h.brain.maze_map
    m.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    m.set_wall(1, 0, Direction.NORTH, WallState.WALL)                  # and the brain has scanned it
    h.fake.fwd_actual = {1: 0}
    r = ask(h, FWD, 1)
    assert r.success is False and "position corrected" in r.message, r.message
    assert pose_of(h) == (0, 0, Direction.NORTH) == h.fake.true.as_tuple()
    assert h.brain._manual_pose_valid is True and h.brain.travel_corrections == 1
    assert h.fake.executed == [FWD, STOP]                               # the correction was measured twice


def test_done_without_advance_against_a_wall_keeps_the_starting_cell(make):
    h = make(open_grid(4, 4), 4, 4)
    h.fake.gt.set_wall(0, 0, Direction.NORTH, WallState.WALL)          # the car noses a wall
    h.fake.fwd_actual = {1: 0}
    r = ask(h, FWD, 1)
    assert r.success is False and "did not advance" in r.message, r.message
    assert pose_of(h) == (0, 0, Direction.NORTH) and h.brain._manual_pose_valid is True
    assert h.fake.executed == [FWD]


def test_blocked_fwd_is_placed_by_the_ruler_and_stays_trusted(make):
    h = make(open_grid(4, 4), 4, 4, fail_types={FWD}, fail_reason=1)   # firmware: OBSTACLE_BLOCKED
    r = ask(h, FWD, 1)
    assert r.success is False and "blocked by an obstacle" in r.message, r.message
    assert "travelled 0 of 1" in r.message
    assert pose_of(h) == (0, 0, Direction.NORTH) and h.brain._manual_pose_valid is True


def test_failed_turn_leaves_the_heading_uncertain(make):
    h = make(open_grid(4, 4), 4, 4, fail_types={LEFT}, fail_reason=2)   # firmware: TIMEOUT mid-turn
    r = ask(h, LEFT)
    assert r.success is False and "timed out" in r.message and "heading is now uncertain" in r.message, r.message
    assert pose_of(h) == (0, 0, Direction.NORTH)                       # the old pose: best estimate only
    assert h.brain._manual_pose_valid is False


# ---------------------------------------------------------------- HALT, STOP, concurrency

def test_halt_sends_stop_when_armed_and_idle(make):
    h = make(open_grid(4, 4), 4, 4)
    r = ask(h, AGENT_HALT)
    assert r.success is True and h.fake.executed == [STOP]


def test_halt_is_a_no_op_when_the_motors_are_off_and_stops_the_mode_when_autonomy_owns_them(make):
    h = make(open_grid(4, 4), 4, 4, initial_states=("DISARMED",))
    r = ask(h, AGENT_HALT)
    assert r.success is True and "nothing to halt" in r.message
    for s in ("ARMED",):
        h.brain._on_robot_state(String(data=s))
    h.brain._running, h.brain.stage = True, "ESCAPING"
    try:
        r = ask(h, AGENT_HALT)
        # R32 BUG-3: the plain stop takes the mode's own stop path (the in-flight primitive is
        # cancelled into a firmware STOP preempt); it used to be a silent success that moved nothing.
        assert r.success is True and "stopped" in r.message.lower()
        assert h.brain._running is False and h.brain.stage == "IDLE" and h.brain.nav_mode == "MANUAL"
    finally:
        h.brain._running, h.brain.stage = False, "IDLE"
    assert h.fake.executed == []        # never a second primitive next to the mode's own cancel


def test_one_agent_motion_at_a_time_and_halt_never_waits_for_it(make):
    h = make(open_grid(4, 4), 4, 4)
    h.fake.hang_fwd = True                                   # a FWD whose DONE takes 6 s
    fut = _client(h).call_async(_request(FWD, 1))
    _until(lambda: FWD in h.fake.executed, 5.0, "the FWD never reached the fake bridge")
    t0 = time.time()
    r = ask(h, LEFT)
    assert r.success is False and "already executing" in r.message and LEFT not in h.fake.executed
    r = ask(h, AGENT_HALT, timeout_s=5.0)
    assert time.time() - t0 < 4.0, "HALT waited for the running motion"
    assert r.success is True and "halted" in r.message        # the STOP went out while the FWD was still running
    assert h.fake.executed[-1] == STOP
    _until(lambda: fut.done(), 12.0, "the FWD call never returned")
    assert fut.result().success is True and "stop arrived" in fut.result().message
    assert ask(h, LEFT).success is True                      # and the service is free again


def test_a_stop_during_the_at_rest_ruler_cancels_the_move(make, monkeypatch):
    h = make(open_grid(4, 4), 4, 4)
    b = h.brain
    real = b._pre_fwd_samples

    def stopped_samples():
        samples = real()
        b._next_request_id()          # meanwhile another dispatcher (the autonomy loop's STOP) sent its primitive
        return samples

    monkeypatch.setattr(b, "_pre_fwd_samples", stopped_samples)
    r = ask(h, FWD, 1)
    assert r.success is False and "stopped before the move started" in r.message
    assert h.fake.executed == [] and pose_of(h) == (0, 0, Direction.NORTH)


def test_autonomy_cannot_start_while_an_agent_motion_is_in_flight(make):
    h = make(open_grid(4, 4), 4, 4)
    h.fake.hang_fwd = True
    fut = _client(h).call_async(_request(FWD, 1))
    _until(lambda: FWD in h.fake.executed, 5.0)
    r = h.call("SCAN")
    assert r.success is False and "agent motion is still executing" in r.message, r.message
    assert h.brain.navigator is None
    _until(lambda: fut.done(), 12.0)
    assert h.call("SCAN").success is True                   # and it starts normally once the move is over
    h.call("SCAN_STOP")


def test_realign_during_a_move_keeps_the_owner_s_placement(make, monkeypatch):
    h = make(open_grid(4, 4), 4, 4)
    b = h.brain
    entered, release = threading.Event(), threading.Event()

    def stalled(prim, param, **_):
        entered.set()
        release.wait(5.0)
        return False, "LINK_LOST", 0                        # the owner DISARMed mid-move

    monkeypatch.setattr(b, "_execute_primitive_detail", stalled)
    fut = _client(h).call_async(_request(FWD, 1))
    assert entered.wait(5.0)
    b._on_robot_state(String(data="DISARMED"))
    req = Realign.Request()
    req.start_row, req.start_col, req.start_heading = 2, 1, int(Direction.EAST)
    assert b._handle_realign(req, Realign.Response()).success
    release.set()
    _until(lambda: fut.done(), 5.0)
    r = fut.result()
    assert r.success is False and "re-placed" in r.message, r.message
    assert pose_of(h) == (2, 1, Direction.EAST) and b._manual_pose_valid is True


def test_primitives_never_run_under_the_brain_lock(make, monkeypatch):
    """validate under self._lock -> primitive outside it -> fold under it, for every request type."""
    h = make(open_grid(4, 4), 4, 4)
    b = h.brain
    seen = {"primitive": [], "validate": [], "fold": []}
    primitive, validate, rebase = b._execute_primitive_detail, b._agent_refusal, b._manual_pose_rebase

    def spy_primitive(prim, param, **kw):
        seen["primitive"].append(b._lock.locked())
        return primitive(prim, param, **kw)

    def spy_validate(code, param):
        seen["validate"].append(b._lock.locked())
        return validate(code, param)

    def spy_rebase(pose, keep_invalid=False):
        seen["fold"].append(b._lock.locked())
        return rebase(pose, keep_invalid)

    monkeypatch.setattr(b, "_execute_primitive_detail", spy_primitive)
    monkeypatch.setattr(b, "_agent_refusal", spy_validate)
    monkeypatch.setattr(b, "_manual_pose_rebase", spy_rebase)

    assert ask(h, FWD, 1).success is True                   # (1,0) N
    assert ask(h, LEFT).success is True
    assert ask(h, RIGHT).success is True                    # (1,0) N again: (0,0) is behind
    b.maze_map.set_wall(1, 0, Direction.SOUTH, WallState.OPEN)
    assert ask(h, AGENT_BACK_CELL, 1).success is True       # (0,0) N
    assert ask(h, AGENT_HALT).success is True

    assert h.fake.executed == [FWD, LEFT, RIGHT, ABOUT, FWD, ABOUT, STOP]
    assert len(seen["primitive"]) == len(h.fake.executed) and not any(seen["primitive"]), seen["primitive"]
    # Each motion is validated before and after acquiring the execution mutex:
    # stable refusal semantics first, then a TOCTOU-safe state recheck.
    assert len(seen["validate"]) == 8 and all(seen["validate"])      # HALT has no refusal path
    assert len(seen["fold"]) == 4 and all(seen["fold"])              # one per motion request


# ---------------------------------------------------------------- an uncertain heading (2026-11-23)

def test_a_failed_turn_blocks_every_autonomous_mode_until_the_robot_is_placed(make, monkeypatch):
    """A turn that did not complete leaves the facing unknown (no yaw evidence of how far the pivot got). The reply
    says so and names the fix; no autonomous mode may start, because the start-up re-anchor only tests sonar
    signatures against the STALE heading and would confirm a cell the robot does not really face."""
    from echomaze_interfaces.srv import Realign
    from std_srvs.srv import Trigger

    h = make(open_grid(4, 4), 4, 4, fail_types={LEFT}, fail_reason=2)   # firmware: TIMEOUT mid-turn
    b = h.brain
    r = ask(h, LEFT)
    assert r.success is False and "turn did not complete (timed out)" in r.message, r.message
    assert "heading is now uncertain" in r.message and "Place the car" in r.message, r.message
    assert b._heading_uncertain is True and b._manual_pose_valid is False
    assert (b._decision_log[-1]["action"], b._decision_log[-1]["outcome"]) == ("TURN_L90", "HEADING_UNCERTAIN")
    monkeypatch.setattr(b, "_reanchor_pose", lambda: pytest.fail("the re-anchor was consulted on an uncertain heading"))

    for mode, row, col in (("SCAN", 0, 0), ("ESCAPE", 0, 0), ("A_TO_B", 2, 2)):
        res = h.call(mode, row, col)
        assert res.success is False and "heading is uncertain" in res.message, res.message
        last = b._decision_log[-1]
        assert last["outcome"] == "REFUSED" and "heading is uncertain" in last["why"] and "Place the car" in last["why"]
    response = b._handle_start(Trigger.Request(), Trigger.Response())   # /maze/start goes through the same gate
    assert response.success is False and "heading is uncertain" in response.message
    assert b.navigator is None and b.stage == "IDLE" and h.fake.executed == [LEFT]

    # A later successful turn is a relative move from an unknown facing: it cannot buy the trust back, and says so.
    h.fake.fail_types.clear()
    r = ask(h, RIGHT)
    assert r.success is True and "still unverified" in r.message, r.message
    assert "now believed at" in r.message and "now at" not in r.message.replace("now believed at", "")
    assert b._heading_uncertain is True and b._manual_pose_valid is False and h.call("SCAN").success is False
    r = ask(h, FWD, 1)
    assert r.success is True and "heading is still uncertain" in r.message, r.message
    assert b._heading_uncertain is True and h.call("ESCAPE").success is False

    # Recover - the owner places the robot - is the way out.
    req = Realign.Request()
    req.start_row, req.start_col, req.start_heading = 0, 0, int(Direction.EAST)
    b._on_robot_state(String(data="DISARMED"))
    assert b._handle_realign(req, Realign.Response()).success
    assert b._heading_uncertain is False and b._manual_pose_valid is True
    assert (b._decision_log[-1]["action"], b._decision_log[-1]["outcome"]) == ("RECOVER", "ROBOT_PLACED")
    b._on_robot_state(String(data="ARMED"))
    assert h.call("SCAN").success is True
    h.call("SCAN_STOP")


def test_a_turn_that_never_started_leaves_the_heading_certain(make, monkeypatch):
    """Refused before dispatch (no drive link): nothing moved, so there is nothing to stop trusting."""
    h = make(open_grid(4, 4), 4, 4)
    monkeypatch.setattr(h.brain.action_client, "wait_for_server", lambda timeout_sec: False)
    r = ask(h, LEFT)
    assert r.success is False and "drive link unavailable" in r.message, r.message
    assert h.brain._heading_uncertain is False and h.brain._manual_pose_valid is True and h.fake.executed == []
    assert h.call("A_TO_B", 3, 3).success is True


def test_the_reverse_composite_names_an_uncertain_heading_when_its_first_turn_fails(make):
    h = make(open_grid(4, 4), 4, 4, fail_types={ABOUT}, fail_reason=3)   # firmware: STALLED mid about-face
    assert ask(h, FWD, 1).success is True                                # (1,0) facing N: (0,0) is behind
    h.brain.maze_map.set_wall(1, 0, Direction.SOUTH, WallState.OPEN)
    r = ask(h, AGENT_BACK_CELL, 1)
    assert r.success is False and "could not turn around (stalled)" in r.message, r.message
    assert "heading is now uncertain" in r.message and h.fake.executed == [FWD, ABOUT]
    assert h.brain._heading_uncertain is True and h.call("A_TO_B", 3, 3).success is False
