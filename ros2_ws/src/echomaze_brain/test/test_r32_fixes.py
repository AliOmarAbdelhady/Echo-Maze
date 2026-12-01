"""R32 regressions (R31 an internal test report §3, BUG-2 + BUG-3, 2026-11-23).

BUG-3: a plain stop during ANY motion must park cleanly - the in-flight primitive's goal is
       cancelled (the bridge turns the cancel into a firmware STOP preempt: motors zero now,
       robot stays ARMED, the primitive ends FAILED(DISARMED_ABORT)), the mode folds to MANUAL
       (a scan parks through SCAN_STOPPING), no FAULT is latched, and the pose goes provisional
       because a move was cut. E-STOP stays a separate latching path.
BUG-2: no entry path into manual may re-trust a provisional pose - the published
       pose_provisional stays True and pose_known stays False until a real re-anchor (or an
       accepted Markov confirmation) re-trusts the belief.

Everything runs over ROS against the shared Harness of test_brain_node_modes (a fake bridge
action server), the way the stack does.
"""
import time
from threading import Event

import pytest
from rclpy.action import CancelResponse

from echomaze_interfaces.action import ExecutePrimitive
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.navigator import NavStatus
from echomaze_brain.core.types import Direction, WallState
from echomaze_brain.brain_node import Primitive

from test_brain_node_modes import make  # noqa: F401  (fixture)

FWD, LEFT, RIGHT, ABOUT, STOP = 1, 2, 3, 4, 5      # what the fake bridge executes
DISARMED_ABORT = 4                                 # PrimitiveFailReason: the STOP-preempt verdict


def maze_with_exit(seed=22):
    gt = generate_perfect_maze(4, 4, seed=seed)
    gt.set_wall(3, 3, Direction.NORTH, WallState.OPEN)
    return gt


def _until(pred, timeout_s, message="condition not reached in time"):
    end = time.time() + timeout_s
    while time.time() < end:
        if pred():
            return
        time.sleep(0.02)
    raise AssertionError(message)


def _wait_published(h, want, timeout_s=8.0):
    end = time.time() + timeout_s
    while time.time() < end:
        if h.states and want(h.states[-1]):
            return h.states[-1]
        time.sleep(0.05)
    last = h.states[-1] if h.states else None
    raise AssertionError(f"no /maze/state satisfied the expectation (last: {last})")


def _block_first_fwd_until_cancelled(h):
    """The R31 EN step-11 shape: an autonomy FWD hangs mid-move; cancelling its goal must preempt
    it (FAILED(DISARMED_ABORT)) exactly like the real bridge's cancel -> wire STOP -> firmware
    preempt. Later FWDs execute normally (the robot may re-plan after re-anchoring)."""
    started, cancelled = Event(), Event()
    execute = h.fake._exec

    def blocked(goal):
        if goal.request.primitive_type == FWD and not cancelled.is_set() and not started.is_set():
            started.set()
            deadline = time.monotonic() + 10
            while not goal.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.005)
            res = ExecutePrimitive.Result()
            res.request_id = goal.request.request_id
            res.primitive_type = FWD
            if goal.is_cancel_requested:
                res.success, res.reason = False, DISARMED_ABORT
                goal.canceled()
                cancelled.set()
            else:                       # nobody stopped it within 10 s: fail like a timeout
                res.success, res.reason = False, 2
                goal.abort()
            return res
        return execute(goal)

    h.fake.server.register_cancel_callback(lambda _: CancelResponse.ACCEPT)
    h.fake.server.register_execute_callback(blocked)
    return started, cancelled


def _assert_clean_manual_park(h, cancelled):
    """The plain-stop contract: parked, MANUAL, ARMED, no fault, provisional because a move was cut."""
    assert cancelled.wait(5), "the in-flight primitive's goal was never cancelled"
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["stage"] == "IDLE", st
    assert st["pose"]["pose_provisional"] is True, st      # a move was cut: honest provisional
    assert st["pose"]["pose_known"] is False, st
    with h.brain._lock:
        assert h.brain.stage == "IDLE" and h.brain.fault_reason == ""
        assert h.brain.navigator is None
        assert h.brain._manual_pose_valid is False         # the belief was NOT re-trusted
    assert h.brain._fw_state == "ARMED", "a plain stop must not leave the ARMED state"
    # parked: after the preemption only STOP primitives may follow
    _until(lambda: STOP in h.fake.executed[-3:], 5, "no parking STOP after the preemption")
    n = len(h.fake.executed)
    time.sleep(1.2)
    tail = h.fake.executed[n:]
    assert all(p == STOP for p in tail), f"motion after the park: {tail}"


def test_agent_halt_during_escape_fwd_parks_cleanly(make):
    """BUG-3, the exact R31 EN step-11 chain: 'stop' while the escape's FWD is mid-primitive."""
    h = make(maze_with_exit(), 4, 4)
    started, cancelled = _block_first_fwd_until_cancelled(h)
    assert h.call("ESCAPE").success
    assert started.wait(10), "the escape never dispatched a FWD"
    from test_agent_motion import ask
    r = ask(h, STOP)                       # /agent/motion HALT = the plain-stop fast path's call
    assert r.success is True, r.message
    _assert_clean_manual_park(h, cancelled)


def test_set_mode_manual_during_escape_fwd_parks_cleanly(make):
    """BUG-3 via the other entry: /autonomy/set MANUAL mid-primitive."""
    h = make(maze_with_exit(seed=23), 4, 4)
    started, cancelled = _block_first_fwd_until_cancelled(h)
    assert h.call("ESCAPE").success
    assert started.wait(10), "the escape never dispatched a FWD"
    assert h.call("MANUAL").success
    _assert_clean_manual_park(h, cancelled)


def test_maze_stop_during_a_to_b_fwd_parks_cleanly(make):
    """BUG-3 via /maze/stop (the STOP button path) mid-primitive."""
    from std_srvs.srv import Trigger
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)
    started, cancelled = _block_first_fwd_until_cancelled(h)
    assert h.call("A_TO_B", 3, 3).success
    assert started.wait(10), "A_TO_B never dispatched a FWD"
    cli = h.cli_node.create_client(Trigger, "/maze/stop")
    assert cli.wait_for_service(timeout_sec=5.0)
    fut = cli.call_async(Trigger.Request())
    _until(lambda: fut.done(), 5, "/maze/stop did not answer")
    assert fut.result().success
    _assert_clean_manual_park(h, cancelled)


def test_release_keeps_the_pose_untrusted_while_a_move_is_in_flight(make):
    """BUG-2's re-trust race, unit level: the teardown release must not trust a pose whose move
    has not reported back yet (R31: the release ran before the FWD's failure verdict landed)."""
    h = make(maze_with_exit(), 4, 4)
    assert h.call("ESCAPE").success
    _until(lambda: h.brain.stage == "ESCAPING" and h.brain.navigator is not None, 8)
    with h.brain._lock:
        nav = h.brain.navigator
        h.brain._motion_active = True          # a primitive is executing right now
        h.brain._motion_prim = Primitive.FWD_CELL
        try:
            h.brain._release_navigator_pose()
            assert h.brain._manual_pose_valid is False
        finally:
            h.brain._motion_active = False
            h.brain._motion_prim = None
            h.brain.navigator = nav            # restore: the harness teardown does not care, honesty does
        # a resting STOP in flight is not a cut risk: the pose may stay trusted
        h.brain._manual_pose_valid = True
        h.brain._motion_active = True
        h.brain._motion_prim = Primitive.HALT
        try:
            h.brain._release_navigator_pose()
            assert h.brain._manual_pose_valid is True
        finally:
            h.brain._motion_active = False
            h.brain._motion_prim = None


def _force_provisional(h):
    _until(lambda: h.brain.navigator is not None and h.brain._running, 8, "the mode never started")
    with h.brain._lock:
        assert h.brain.navigator is not None
        h.brain.navigator.pose_provisional = True     # a run left the pose provisional


@pytest.mark.parametrize("mode,goal", [("ESCAPE", (0, 0)), ("A_TO_B", (3, 3))])
def test_manual_switch_keeps_a_provisional_run_pose_provisional(make, mode, goal):
    """BUG-2 entry paths from ESCAPE and A_TO_B: 'switch to manual' must not re-trust."""
    h = make(maze_with_exit(seed=41) if mode == "ESCAPE" else generate_perfect_maze(4, 4, seed=41), 4, 4)
    assert h.call(mode, *goal).success
    _force_provisional(h)
    assert h.call("MANUAL").success
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["pose"]["pose_provisional"] is True, st
    assert st["pose"]["pose_known"] is False, st
    assert h.brain._manual_pose_valid is False


def test_manual_switch_after_scan_pause_keeps_provisional(make):
    """BUG-2 entry path from SCAN: pause (the navigator stays, provisional published), then MANUAL
    (the navigator is dropped) - the published provisional must NOT flip to False on the drop.
    The provisional state is pinned AFTER the pause's own re-localisation ran, so the switch is
    the only thing under test (R31 12a failed exactly here)."""
    gt = generate_perfect_maze(3, 3, seed=51)
    h = make(gt, 3, 3)
    assert h.call("SCAN").success
    assert h.call("SCAN_STOP").success
    paused = _wait_published(h, lambda s: s.get("stage") == "SCAN_PAUSED", timeout_s=20)
    with h.brain._lock:
        assert h.brain.navigator is not None
        h.brain.navigator.pose_provisional = True     # the paused scan left the pose untrusted
        h.brain._manual_pose_valid = False
    assert h.call("MANUAL").success
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["pose"]["pose_provisional"] is True, st
    assert st["pose"]["pose_known"] is False, st
    assert h.brain._manual_pose_valid is False
    assert h.brain.navigator is None


def test_manual_switch_after_fault_keeps_provisional(make):
    """BUG-2 entry path from FAULT (the R31 chain: the fault left the pose provisional)."""
    h = make(maze_with_exit(seed=61), 4, 4)
    assert h.call("ESCAPE").success
    _until(lambda: h.brain.navigator is not None and h.brain._running, 8)
    with h.brain._lock:
        h.brain.navigator.pose_provisional = True
        h.brain.navigator.status = NavStatus.FAULT
        h.brain.navigator.fault_reason = "test: forced fault with a provisional pose"
    faulted = _wait_published(h, lambda s: s.get("stage") == "FAULT", timeout_s=15)
    assert faulted["pose"]["pose_provisional"] is True, faulted
    assert h.call("MANUAL").success
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["pose"]["pose_provisional"] is True, st
    assert st["pose"]["pose_known"] is False, st


def test_manual_switch_after_arrived_keeps_a_provisional_end_pose(make):
    """BUG-2 entry path from DONE: an arrival that ended provisional stays provisional in manual."""
    h = make(generate_perfect_maze(4, 4, seed=71), 4, 4)
    assert h.call("A_TO_B", 3, 3).success
    _until(lambda: h.brain.navigator is not None and h.brain._running, 8)
    with h.brain._lock:
        h.brain.navigator.pose_provisional = True
        h.brain.navigator.status = NavStatus.ARRIVED      # finishes with the provisional latch on
    _wait_published(h, lambda s: s.get("stage") == "ARRIVED", timeout_s=15)
    assert h.call("MANUAL").success
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["pose"]["pose_provisional"] is True, st
    assert h.brain._manual_pose_valid is False


def test_manual_switch_after_verified_arrival_stays_trusted(make):
    """Honesty cuts both ways: a verified arrival (nothing cut) keeps a trusted pose in manual.
    The arrival is forced (not explored) so the test does not depend on the fake maze run's luck."""
    h = make(generate_perfect_maze(4, 4, seed=72), 4, 4)
    assert h.call("A_TO_B", 3, 3).success
    _until(lambda: h.brain.navigator is not None and h.brain._running, 8)
    with h.brain._lock:
        h.brain.navigator.pose_provisional = False
        h.brain.navigator.status = NavStatus.ARRIVED
        h.brain._manual_pose_valid = True
    arrived = _wait_published(h, lambda s: s.get("stage") == "ARRIVED", timeout_s=15)
    assert arrived["pose"]["pose_provisional"] is False, arrived
    assert h.call("MANUAL").success
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["pose"]["pose_provisional"] is False, st
    assert st["pose"]["pose_known"] is True, st


def test_manual_switch_after_uncertain_agent_turn_keeps_provisional(make):
    """BUG-2 entry path from agent motion: a failed agent turn leaves the heading uncertain and
    the belief untrusted; switching to manual afterwards must not re-trust it."""
    from test_agent_motion import ask
    h = make(generate_perfect_maze(4, 4, seed=81), 4, 4, fail_types=(LEFT,), fail_reason=5)
    r = ask(h, LEFT)
    assert r.success is False and "heading" in r.message.lower(), r.message
    assert h.brain._manual_pose_valid is False
    assert h.call("MANUAL").success
    st = _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert st["pose"]["pose_provisional"] is True, st
    assert st["pose"]["pose_known"] is False, st


def test_estop_still_latches_separately(make):
    """The rule that must not move: FAULT_ESTOP latches only through the E-STOP path, and a plain
    stop never produces it (the R31 symptom)."""
    h = make(maze_with_exit(seed=91), 4, 4)
    started, cancelled = _block_first_fwd_until_cancelled(h)
    assert h.call("ESCAPE").success
    assert started.wait(10)
    from test_agent_motion import ask
    assert ask(h, STOP).success
    assert cancelled.wait(5)
    _wait_published(h, lambda s: s["mode"] == "MANUAL")
    assert h.brain._fw_state == "ARMED" and h.brain.stage == "IDLE"
    # the E-STOP path itself still latches (robot-state driven, as in the stack)
    from std_msgs.msg import String
    h.brain._on_robot_state(String(data="FAULT_ESTOP"))
    assert h.brain._fw_state == "FAULT_ESTOP"
    assert h.brain.stage in ("IDLE", "FAULT")   # latched state observed; recovery is DISARM->ARM
