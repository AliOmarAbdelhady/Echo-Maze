"""
Scenario ROS-Level Test Suite for EchoMaze Brain
Path: ros2_ws/src/echomaze_brain/test/test_scenario_brain_ros.py

Validates ROS 2 lifecycle, action server cancellation, fault latches,
heartbeat dropouts, and profile switching.
Requires ROS 2 environment (run in Docker).

R30c (2026-11-23): the four broken tests were rewritten against the REAL brain contracts
(they previously asserted APIs that never existed: brain.realign(), ExecutePrimitive.Goal.FWD_CELL,
MazeMap.explored_count(), hasattr(brain, 'localizer'/'filter'/'pose_tracker'), and a
MANUAL-during-SCAN pause that the brain refuses by design; one hooked the action callback by
reassigning FakeBridge._exec after the ActionServer had already captured the bound method):
- pause/resume uses SCAN_STOP -> SCAN_PAUSED -> SCAN (map retained),
- emergency stop is MANUAL during A_TO_B (motion commands stop reaching the bridge),
- fault clearing is the /brain/realign service, DISARM-gated, keeping the learned map,
- the Markov contract is the profile parameters + scan-navigator plumbing + recovery engagement.
"""

import time

from std_msgs.msg import String

from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import Direction, WallState
from echomaze_interfaces.srv import Realign

from test_brain_node_modes import make  # isolated brain and fake bridge harness


def _make_3x3_corridor():
    maze = MazeMap(3, 3)
    for r in range(3):
        for c in range(3):
            for d in Direction:
                maze.set_wall(r, c, d, WallState.WALL)
    # Open corridor: (0,0) -> (0,1) -> (0,2)
    maze.set_wall(0, 0, Direction.EAST, WallState.OPEN)
    maze.set_wall(0, 1, Direction.EAST, WallState.OPEN)
    maze.set_wall(0, 1, Direction.WEST, WallState.OPEN)
    maze.set_wall(0, 2, Direction.WEST, WallState.OPEN)
    return maze


def _known_edges(brain):
    stats = brain.maze_map.get_stats()
    return stats["total_edges"] - stats["unknown_edges"]


def _realign(h, row, col, heading):
    """Call the /brain/realign service (the real fault/pose reset path)."""
    cli = h.cli_node.create_client(Realign, "/brain/realign")
    assert cli.wait_for_service(timeout_sec=5.0), "/brain/realign service not available"
    req = Realign.Request()
    req.start_row, req.start_col, req.start_heading = row, col, heading
    fut = cli.call_async(req)
    deadline = time.time() + 5.0
    while not fut.done() and time.time() < deadline:
        time.sleep(0.02)
    assert fut.done(), "/brain/realign service call timed out"
    h.cli_node.destroy_client(cli)
    return fut.result()


def test_pause_resume_mid_scan_retains_map(make):
    """SCAN_STOP pauses a running scan (MANUAL is refused by design mid-scan); the stage must
    pass SCAN_STOPPING -> SCAN_PAUSED, the partially discovered map must survive the pause, and
    resuming SCAN must continue on the SAME map without resetting it."""
    h = make(_make_3x3_corridor(), 3, 3)
    assert h.call("SCAN").success

    st = h.wait_stage({"SCANNING", "SCAN_COMPLETE", "FAULT"}, timeout=10)
    assert st["stage"] == "SCANNING", st      # caught the scan while it is still running

    # Pin the design fact the old test tripped on: MANUAL is not a scan pause.
    refused = h.call("MANUAL")
    assert not refused.success and "Stop scanning" in refused.message, refused.message

    # Let the scan learn at least one edge before pausing (the first confirmed edge lands
    # after two look cycles, well before this maze's scan completes).
    deadline = time.time() + 8.0
    while _known_edges(h.brain) == 0 and time.time() < deadline:
        time.sleep(0.1)
    known_before = _known_edges(h.brain)
    assert known_before > 0, "scan discovered nothing before the pause"

    # The real pause API (the brain refuses MANUAL with "Stop scanning before starting
    # manual control" while SCANNING).
    assert h.call("SCAN_STOP").success
    st_paused = h.wait_stage({"SCAN_PAUSED", "IDLE", "FAULT"}, timeout=10)
    assert st_paused["stage"] == "SCAN_PAUSED", st_paused
    assert _known_edges(h.brain) >= known_before

    # Resume: the scan explorer is reused, so the map keeps (at least) everything learned so far.
    assert h.call("SCAN").success
    st_resumed = h.wait_stage({"SCANNING", "SCAN_COMPLETE", "FAULT"}, timeout=15)
    assert st_resumed["stage"] in ("SCANNING", "SCAN_COMPLETE"), st_resumed
    assert _known_edges(h.brain) >= known_before


def test_emergency_stop_mid_primitive_cancels_action(make):
    """MANUAL during A_TO_B (emergency stop) cancels the active navigation immediately: the
    stage goes IDLE with mode MANUAL and no further MOTION commands (FWD/turns) reach the
    bridge afterwards. (The old version hooked FakeBridge._exec after the ActionServer had
    already captured the bound callback, so its Event could never fire.)"""
    gt = generate_perfect_maze(4, 4, seed=24)
    h = make(gt, 4, 4)

    assert h.call("A_TO_B", 3, 3).success
    deadline = time.time() + 10.0
    while not h.fake.executed and time.time() < deadline:
        time.sleep(0.05)
    assert h.fake.executed, "Primitive failed to start"

    assert h.call("MANUAL").success
    st = h.wait_stage({"IDLE", "DISARMED", "FAULT", "ARRIVED"}, timeout=10)
    assert st["stage"] in ("IDLE", "DISARMED", "FAULT", "ARRIVED"), st
    assert h.states[-1]["mode"] == "MANUAL"

    # Motion commands stop: only the final STOP/HALT (wire code 5) may appear after the e-stop,
    # and the HALT itself must reach the robot (the _stop_pending contract of the MANUAL branch).
    motion_after = [t for t in h.fake.executed if t != 5]
    time.sleep(1.5)
    assert [t for t in h.fake.executed if t != 5] == motion_after, \
        "robot received motion commands after the emergency stop"
    assert 5 in h.fake.executed, "e-stop never sent the HALT (wire code 5) to the robot"


def test_rearm_after_fault_clears_error_latch(make):
    """A latched FAULT is cleared through the REAL path: /brain/realign (accepted while ARMED with a fresh
    gyro heading, owner decision 2026-12-09), which resets stage to IDLE with an empty fault_reason while
    KEEPING the learned map; autonomy is requestable again afterwards."""
    gt = generate_perfect_maze(4, 4, seed=23)
    h = make(gt, 4, 4, fail_types={2, 3, 4})   # every turn fails: bounded retries end in FAULT

    assert h.call("A_TO_B", 0, 3).success
    st_fault = h.wait_stage({"FAULT", "ARRIVED"}, timeout=40)
    assert st_fault["stage"] == "FAULT", st_fault
    assert st_fault.get("fault_reason"), "FAULT must carry a reason"

    known_at_fault = _known_edges(h.brain)

    # Always armed (owner decision 2026-12-09): placing needs a fresh gyro heading, never a DISARM.
    h.brain._latest_yaw = None
    refused = _realign(h, 0, 0, 0)
    assert refused.success is False and "heading" in refused.message

    # Place the robot while ARMED: the latch clears and the learned map survives.
    h.brain._latest_yaw = (time.monotonic(), 0.0)
    placed = _realign(h, 0, 0, 0)
    assert placed.success is True, placed.message
    assert h.brain.stage == "IDLE" and h.brain.fault_reason == ""
    assert _known_edges(h.brain) >= known_at_fault

    # Re-armed autonomy is accepted again on the kept map.
    assert h.call("A_TO_B", 0, 3).success


def test_disarm_rearm_race_conditions(make):
    """Rapid ARM -> DISARM -> ARM transitions do not deadlock the brain node."""
    h = make(_make_3x3_corridor(), 3, 3)

    for _ in range(5):
        h.call("MANUAL")
        time.sleep(0.05)
        h.call("SCAN")
        time.sleep(0.05)

    # Brain should still be alive and responsive
    st = h.wait_stage({"SCANNING", "SCAN_COMPLETE", "IDLE"}, timeout=10)
    assert st["stage"] in ("SCANNING", "SCAN_COMPLETE", "IDLE")


def test_markov_profile_parameters(make):
    """The Markov-recovery contract: the brain declares the profile parameters as ROS
    parameters, plumbs them into the SCAN navigator, and a provisional pose during SCAN
    engages Markov recovery in that navigator. (The old version asserted
    hasattr(brain, 'localizer'/'filter'/'pose_tracker') - attributes the brain never had;
    the Markov localizer lives inside the scan Navigator.)"""
    h = make(_make_3x3_corridor(), 3, 3)
    brain = h.brain

    # 1. The profile parameters are declared on the brain node.
    for name in ("far_echo_k0_two_hypothesis",):
        assert brain.get_parameter(name).value is not None, name
    assert brain.far_echo_k0_two_hypothesis is True

    # 2. Starting a SCAN plumbs them into the navigator that owns the Markov machinery.
    assert h.call("SCAN").success
    st = h.wait_stage({"SCANNING", "SCAN_COMPLETE", "FAULT"}, timeout=10)
    assert st["stage"] in ("SCANNING", "SCAN_COMPLETE"), st
    nav = brain.navigator
    assert nav is not None
    assert nav.far_echo_k0_two_hypothesis == brain.far_echo_k0_two_hypothesis
    assert hasattr(nav, "_markov_localizer") and hasattr(nav, "markov_log")

    # 3. A provisional pose engages Markov recovery. The navigator's markov_log is drained by
    #    the brain's tick (brain_node logs and clears it), so count ENGAGEMENTS with a spy on
    #    the recovery stepper itself: any invocation after the poke is the contract.
    engagements = []
    orig_recovery = nav._step_markov_recovery

    def _count_recovery(obs):
        engagements.append(obs is not None)
        return orig_recovery(obs)

    nav._step_markov_recovery = _count_recovery
    with brain._lock:
        nav.pose_provisional = True
    h.fake._publish()          # fresh CellObs drives the next scan tick
    deadline = time.time() + 5.0
    while time.time() < deadline and not engagements:
        time.sleep(0.05)
    assert engagements, "a provisional pose during SCAN did not engage Markov recovery"
