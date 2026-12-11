"""Post-FWD front-range plausibility check: pure core tests + brain-node tests with a range publisher."""
import math
import threading
import time

import pytest

import test_brain_node_modes as m
from echomaze_brain.core.front_check import (
    FrontCheckParams, FrontVerdict, TravelCheckParams, TravelVerdict, check_front, check_travel, median_front,
)
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.types import Direction, WallState

W, O = True, False
P = FrontCheckParams()


# ---------------------------------------------------------------- core ----------------------------------
def test_defaults_are_the_documented_constants():
    assert (P.front_stop_mm, P.wall_tol_mm, P.open_min_mm, P.samples) == (61.0, 40.0, 300.0, 3)


def test_centred_wall_and_open_are_consistent():
    assert check_front([63, 60, 62], W)[0] == FrontVerdict.CONSISTENT
    assert check_front([21, 22, 20], W)[0] == FrontVerdict.CONSISTENT      # lower edge 61-40
    assert check_front([101, 100, 99], W)[0] == FrontVerdict.CONSISTENT    # upper edge 61+40
    assert check_front([800, 790, 810], O)[0] == FrontVerdict.CONSISTENT
    assert check_front([None, None, None], O)[0] == FrontVerdict.CONSISTENT   # no echo = open


def test_60mm_short_against_a_wall_is_inconsistent():
    v, why = check_front([121, 120, 122], W)       # stopped 60 mm short: wall is 121 mm away
    assert v == FrontVerdict.INCONSISTENT and "121" in why
    assert check_front([None, None, None], W)[0] == FrontVerdict.INCONSISTENT   # wall expected, nothing seen


@pytest.mark.parametrize("short_mm", [60, 100, 140])
def test_stop_up_to_140mm_short_of_a_known_wall_is_caught(short_mm):
    """MOTION.md worst case: DONE up to ~140 mm short of the centre -> wall reads ~61+short (121..201 mm)."""
    reading = 61 + short_mm
    v, why = check_front([reading, reading + 1, reading - 1], W)
    assert v == FrontVerdict.INCONSISTENT and str(reading) in why


def test_unexpected_obstacle_in_the_open_is_inconsistent():
    assert check_front([150, 151, 149], O)[0] == FrontVerdict.INCONSISTENT
    assert check_front([300, 300, 300], O)[0] == FrontVerdict.INCONSISTENT     # must be strictly > 300


def test_noisy_telemetry_uses_the_median():
    assert check_front([61, 500, 62], W)[0] == FrontVerdict.CONSISTENT          # one spike rejected
    assert check_front([150, 700, None], O)[0] == FrontVerdict.CONSISTENT       # one near outlier rejected
    assert check_front([61, 500, 480], W)[0] == FrontVerdict.INCONSISTENT       # majority bad
    assert median_front([None, 5.0, math.nan]) is None                          # majority invalid


def test_no_prediction_is_no_data_and_too_few_samples_is_no_samples():
    assert check_front([61, 61, 61], None)[0] == FrontVerdict.NO_DATA
    assert check_front([61, 61], W)[0] == FrontVerdict.NO_SAMPLES
    assert check_front([], None)[0] == FrontVerdict.NO_SAMPLES


def test_tolerances_are_parameters():
    tight = FrontCheckParams(wall_tol_mm=5.0)
    assert check_front([80, 80, 80], W, tight)[0] == FrontVerdict.INCONSISTENT
    assert check_front([80, 80, 80], W)[0] == FrontVerdict.CONSISTENT


# ------------------------------------------------------- brain node --------------------------------------
RangeBridge = m.FakeBridge   # the shared fake already publishes /range/front


@pytest.fixture
def make(monkeypatch):
    monkeypatch.setattr(m, "FakeBridge", RangeBridge)
    hs = []

    def _make(range_fn=None, params=None, **k):
        gt = generate_perfect_maze(4, 4, seed=5)
        for r in range(3):                       # column 0 open end to end (north), robot starts (0,0) facing N
            gt.set_wall(r, 0, Direction.NORTH, WallState.OPEN)
        h = m.Harness(gt, 4, 4, **k)
        h.fake.range_fn = range_fn
        h.brain.front_settle_s, h.brain.front_timeout_s = 0.1, 1.0
        if params:
            for key, val in params.items():
                setattr(h.brain, key, val)
        hs.append(h)
        return h
    yield _make
    for h in hs:
        h.close()


def seed_known_column(h):
    """Known map (A->B on a known maze): column 0 edges are confidently OPEN, north border is a WALL."""
    for r in range(3):
        h.brain.maze_map.set_wall(r, 0, Direction.NORTH, WallState.OPEN)


def run_to(h, row, col):
    assert h.call("A_TO_B", row, col).success
    return h.wait_stage({"ARRIVED", "FAULT"}, timeout=40)


def test_node_centred_arrives_without_front_fault(make):
    h = make()                                    # ranges follow ground truth: 61 mm at walls
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "ARRIVED", st
    assert h.brain.front_check_failures == 0


@pytest.mark.parametrize("reading", [121.0, 201.0])   # stopped 60 mm / 140 mm short of the wall
def test_node_short_against_wall_faults_with_exact_reason_and_stops(make, reading):
    h = make(range_fn=lambda b: None if b.truth() is None else reading)
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "FAULT", st
    assert st["fault_reason"] == "position uncertain: front range inconsistent after FWD"
    assert h.brain.front_check_failures == 1
    n = len(h.fake.executed)
    time.sleep(1.5)
    assert h.fake.executed[-1] == 5 and len(h.fake.executed) <= n + 1, "no motion after the FAULT (only STOP)"
    assert 5 in h.fake.executed                    # a re-sense STOP was issued before faulting


def test_node_unexpected_obstacle_in_open_faults(make):
    h = make(range_fn=lambda b: 150.0)             # something 150 mm ahead where the map says open/wall
    seed_known_column(h)
    st = run_to(h, 2, 0)                           # (2,0): north edge known OPEN -> reading must be > 300
    assert st["stage"] == "FAULT" and "front range inconsistent" in st["fault_reason"], st


def test_node_transient_inconsistency_recovers_after_stop_resense(make):
    h = make(range_fn=lambda b: 150.0 if 5 not in b.executed else (b.truth()))
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "ARRIVED", st
    assert h.brain.front_check_failures == 0 and 5 in h.fake.executed


def test_node_noisy_telemetry_does_not_fault(make):
    def noisy(b):                                  # every third sample is a 500 mm spike
        return 500.0 if b.sample_no % 3 == 0 else b.truth()
    h = make(range_fn=noisy)
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "ARRIVED", st
    assert h.brain.front_check_failures == 0


def test_node_require_samples_is_the_default(make):
    assert make().brain.front_require_samples is True


def test_node_missing_telemetry_faults_closed_by_default_no_front_range(make):
    h = make()
    h.fake.range_timer.cancel()                    # /range/front goes silent
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "FAULT" and st["fault_reason"] == "position uncertain: no front range", st
    assert 5 in h.fake.executed                    # STOP re-sense happened before the FAULT


def test_node_missing_telemetry_with_unknown_edge_also_faults(make):
    h = make()
    h.fake.range_timer.cancel()
    st = run_to(h, 3, 3)                           # nothing pre-seeded: edges unknown, stream still required
    assert st["stage"] == "FAULT" and st["fault_reason"] == "position uncertain: no front range", st


def test_node_missing_telemetry_can_be_explicitly_opted_out(make):
    h = make(params={"front_require_samples": False})
    h.fake.range_timer.cancel()
    seed_known_column(h)
    assert run_to(h, 3, 0)["stage"] == "ARRIVED"


# ---------------------------------------------------- travel ruler (core) ----------------------------------
T = TravelCheckParams()


def _tr(pre, post, cells=1):
    return check_travel([pre] * 3, [post] * 3, cells, T)


def test_travel_one_cell_is_consistent_within_strict_60mm_margin():
    assert _tr(426, 61)[0] == TravelVerdict.CONSISTENT              # exactly 365 mm
    assert _tr(426, 61 + 50)[0] == TravelVerdict.CONSISTENT         # 315 mm (-50 mm, inside +-60 mm margin)
    assert _tr(426, 61 - 50)[0] == TravelVerdict.CONSISTENT         # 415 mm (+50 mm, inside +-60 mm margin)


def test_travel_204mm_delta_is_rejected_as_mismatch():
    """Batch 4 A2 regression: 204 mm travel delta (56% of cell, e.g. 990 -> 786 mm) must be rejected as MISMATCH."""
    v, k, why = _tr(990, 786)                                       # drove 204 mm
    assert (v, k) == (TravelVerdict.MISMATCH, 1) and "204" in why


def test_travel_unanchored_corridor_echoes_give_no_data():
    """Batch 4 A2 regression: echoes > pitch + 150 mm (515 mm) down open corridors are unanchored."""
    v, k, why = _tr(1150, 785)                                      # drove exactly 365 mm, but echoes > 515 mm
    assert v == TravelVerdict.NO_DATA and "unanchored" in why


def test_travel_two_cells_for_one_command_is_a_mismatch_with_k2():
    v, k, why = _tr(791, 61)                                        # drove 730 mm
    assert (v, k) == (TravelVerdict.MISMATCH, 2) and "730" in why


def test_travel_no_motion_or_backwards():
    assert _tr(426, 426)[:2] == (TravelVerdict.MISMATCH, 0)         # DONE but never moved
    assert _tr(426, 500)[:2] == (TravelVerdict.MISMATCH, -1)        # echo grew: not a forward move


def test_travel_unstable_invalid_or_far_echo_gives_no_statement():
    assert check_travel([426, 426, 426], [61, 200, 61], 1, T)[0] == TravelVerdict.NO_DATA   # spread
    assert check_travel([426, None, 426], [61, 61, 61], 1, T)[0] == TravelVerdict.NO_DATA   # invalid
    assert _tr(4200, 3470)[0] == TravelVerdict.NO_DATA                                        # too far


def test_travel_multi_cell_commands():
    assert _tr(791, 61, cells=2)[0] == TravelVerdict.CONSISTENT      # drove 730 mm
    assert _tr(791, 400, cells=2)[:2] == (TravelVerdict.MISMATCH, 1) # drove 391 mm (~1 cell)


# ------------------------------------------------- travel ruler (brain node) -----------------------------
def test_node_first_fwd_drives_two_cells_belief_is_corrected_and_run_arrives(make):
    """E2E full-20261116-0652: ONE FWD_CELL(1) command, truth ends ~2 cells ahead of the belief."""
    h = make()
    h.fake.fwd_actual = {1: 2}
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "ARRIVED", st
    assert (h.fake.true.r, h.fake.true.c) == (3, 0), "truth and belief agree at the goal"
    assert h.brain.travel_corrections == 1
    assert h.fake.executed.count(1) == 2          # exactly 2 FWD commands: no retry / no duplicate send


def test_node_fwd_done_without_motion_is_corrected_back(make):
    h = make()
    h.fake.fwd_actual = {1: 0}
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "ARRIVED", st
    assert (h.fake.true.r, h.fake.true.c) == (3, 0) and h.brain.travel_corrections == 1


def test_node_unstable_echo_never_corrects_the_belief(make):
    def spiky(b):                                  # every other sample is a spike: not a usable ruler
        # No two spikes agree and each is >= 250 mm off the truth. A constant spike aliased with the brain's
        # >= 60 ms decimation of this 20 Hz stream (front_check_independent_sample_s): every pick landed on an even
        # sample, so the brain saw a perfectly STABLE 900 mm ruler and rightly corrected the belief.
        if b.sample_no % 2:
            return b.truth()
        return (b.truth() or 650.0) + 250.0 + 100.0 * ((b.sample_no // 2) % 10)
    h = make(range_fn=spiky)
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert h.brain.travel_corrections == 0
    assert st["stage"] in ("ARRIVED", "FAULT"), st  # never a silently shifted belief


def test_node_travel_check_can_be_disabled(make):
    h = make(params={"travel_check_enabled": False})
    h.fake.fwd_actual = {1: 2}
    seed_known_column(h)
    run_to(h, 3, 0)
    assert h.brain.travel_corrections == 0


# ---------------------------------------------- navigator correction rules (core) -------------------------
def _nav():
    from echomaze_brain.core.maze_map import MazeMap
    from echomaze_brain.core.navigator import Navigator, NavMode
    from echomaze_brain.core.types import Pose
    mp = MazeMap(4, 4)
    return mp, Navigator(mp, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])


def test_correction_moves_belief_along_heading_and_trail():
    mp, nav = _nav()
    from echomaze_brain.core.types import Primitive
    nav.tracker.set_pose(nav.pose.forward(1))                # belief after FWD(1)
    assert nav.apply_travel_correction(1, 2) and (nav.pose.r, nav.pose.c) == (2, 0)
    assert nav.apply_travel_correction(2, 0) is True and (nav.pose.r, nav.pose.c) == (0, 0)


def test_correction_refuses_to_cross_a_known_wall_or_leave_the_maze():
    mp, nav = _nav()
    nav.tracker.set_pose(nav.pose.forward(1))
    mp.set_wall(1, 0, Direction.NORTH, WallState.WALL)       # confident wall between row 1 and row 2
    assert nav.apply_travel_correction(1, 3) is False and nav.pose.r == 1
    assert nav.apply_travel_correction(1, 9) is False and nav.pose.r == 1
    assert nav.apply_travel_correction(1, -1) is False


# ------------------------------------------------ bridge dies mid-primitive (E2E S4) -----------------------
def test_node_bridge_killed_mid_primitive_faults_link_lost_fast_without_retry():
    """S4: SIGKILL of the bridge while FWD runs. The brain used to wait the full 15 s result timeout, then
    re-sense/retry against the dead server (stage stayed unresolved > 45 s). Runs in a fresh process: an
    in-process rclpy re-init keeps stale DDS action-server entities of earlier tests alive for seconds."""
    import os
    import subprocess
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    r = subprocess.run([sys.executable, os.path.join(here, "bridge_death_scenario.py")], capture_output=True,
                       text=True, timeout=90, cwd=os.path.dirname(here), env={**os.environ, "PYTHONPATH": os.pathsep.join([here, os.path.dirname(here), os.environ.get("PYTHONPATH", "")])})
    assert r.returncode == 0, r.stdout[-1500:] + r.stderr[-1500:]
    assert "SCENARIO_OK" in r.stdout


def test_node_contradicting_remeasure_after_mismatch_is_a_fault_not_a_guess(make):
    """First reading says 2 cells, the re-measure after STOP says 1 cell: ambiguous -> FAULT, belief untouched."""
    def flaky(b):
        t = b.truth()
        if t is None or 1 not in b.executed:
            return t
        stops_after_fwd = 5 in b.executed[b.executed.index(1):]
        return t + 365.0 if stops_after_fwd else t         # after the STOP the echo looks like "moved 1 cell"
    h = make(range_fn=flaky)
    h.fake.fwd_actual = {1: 2}
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "FAULT" and st["fault_reason"] == "position uncertain: front-range travel is ambiguous after FWD", st
    assert h.brain.travel_corrections == 0 and st["travel_corrections"] == 0
    assert st["pose"]["row"] == 1, "belief must stay at the primitive-counted cell, no guess"


def test_node_correction_is_counted_and_surfaced_in_maze_state(make):
    h = make()
    h.fake.fwd_actual = {1: 2}
    seed_known_column(h)
    st = run_to(h, 3, 0)
    assert st["stage"] == "ARRIVED"
    time.sleep(0.8)
    last = h.states[-1]
    assert last["travel_corrections"] == 1 and "travel_unverified" in last and "front_check_failures" in last


def test_node_nearer_pre_move_echo_does_not_undo_verified_cell(make, monkeypatch):
    """Held-out seed 121514. A nearer stable pre-echo was not the far west wall."""
    from echomaze_brain.core.maze_map import MazeMap
    from echomaze_brain.core.navigator import Navigator, NavMode
    from echomaze_brain.core.types import Pose

    maze = MazeMap(5, 5, known_border=False)
    for col in range(1, 5):
        maze.set_wall(4, col, Direction.WEST, WallState.OPEN)
    maze.set_wall(4, 0, Direction.WEST, WallState.WALL)
    # FWD_DONE already advanced the commanded cell. Gazebo actually moved west.
    destination = Pose(4, 3, Direction.WEST)
    nav = Navigator(maze, NavMode.ESCAPE, destination)
    brain = make(params={"travel_params": TravelCheckParams(pitch_mm=365)}).brain
    pre = [1162.999987602234] * 3
    post = [1131.00004196167] * 3
    repeated_post = [1133.0, 1132.0, 1133.0]
    observations = iter((post, repeated_post))
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: next(observations))
    monkeypatch.setattr(brain, "_execute_primitive_action", lambda *args: True)

    assert brain._verify_after_fwd(nav, pre, 1)
    assert nav.pose == destination
    assert brain.travel_corrections == 0
    assert brain.travel_unverified == 1


@pytest.mark.parametrize("row,col,heading,pre,post,repeated", [
    pytest.param(1, 0, Direction.NORTH, [1327.0, 1325.0, 1325.0],
                 [1225.0] * 3, [1222.0] * 3, id="heldout-12118"),
    pytest.param(1, 0, Direction.NORTH, [1327.0] * 3,
                 [1343.0, 1343.0, 1344.0], [1344.0] * 3, id="heldout-206152"),
    pytest.param(0, 2, Direction.EAST, [1229.0] * 3,
                 [1144.0] * 3, [1143.0] * 3, id="heldout-945960"),
])
def test_a_to_b_does_not_rollback_or_fault_on_unanchored_echo(
    make, monkeypatch, row, col, heading, pre, post, repeated,
):
    """Gazebo moved one cell in all three held-out A→B traces."""
    from echomaze_brain.core.maze_map import MazeMap
    from echomaze_brain.core.navigator import Navigator, NavMode
    from echomaze_brain.core.types import Pose

    destination = Pose(row, col, heading)
    nav = Navigator(MazeMap(6, 6), NavMode.A_TO_B, destination, goal_cells=[(2, 5)])
    brain = make(params={"travel_params": TravelCheckParams(pitch_mm=365)}).brain
    stops = iter((post, repeated))
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: next(stops))
    monkeypatch.setattr(brain, "_execute_primitive_action", lambda *args: True)

    assert brain._verify_after_fwd(nav, pre, 1)
    assert nav.pose == destination and not nav.done
    assert brain.travel_corrections == 0
    assert brain.travel_unverified == 1


def test_a_to_b_arrival_refuses_false_arrived_on_unanchored_mismatch(make, monkeypatch):
    """Run 103721 reproduction: commanded (2,1), car stalled against wall at (2,0).
    Pre echo 724 mm, post echo 76 mm (travelled 648 mm = 2 cells, commanded 1).
    Ruler detected MISMATCH k=2. Cell (2,1) unmapped, no confident wall to anchor.
    The brain must refuse false ARRIVED and fault position uncertain instead."""
    from echomaze_brain.core.maze_map import MazeMap
    from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
    from echomaze_brain.core.types import Pose, CellObservation

    mp = MazeMap(4, 4)
    # Target 3 commanded from (2,0) East to goal (2,1)
    destination = Pose(2, 1, Direction.EAST)
    nav = Navigator(mp, NavMode.A_TO_B, destination, goal_cells=[(2, 1)])
    brain = make(params={"travel_params": TravelCheckParams(pitch_mm=365)}).brain
    brain.navigator = nav

    pre = [723.9999771118164, 723.9999771118164, 726.0000109672546]
    post = [75.99999755620956, 75.99999755620956, 75.99999755620956]
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(brain, "_execute_primitive_action", lambda *args: True)

    verified = brain._verify_after_fwd(nav, pre, 1)
    assert not verified, "_verify_after_fwd must return False on arrival travel mismatch"
    assert nav.status == NavStatus.FAULT, f"Expected FAULT, got {nav.status}"
    assert "position uncertain" in nav.fault_reason

    # Even if nav.step were called with obs, it must never claim ARRIVED
    obs = CellObservation(walls={"F": True, "L": False, "R": True})
    action = nav.step(obs)
    assert nav.status != NavStatus.ARRIVED, "Must never claim ARRIVED on unverified arrival"


@pytest.mark.parametrize("rear_mm,arrived", [
    pytest.param(415.0, True, id="160810-rear-range-confirms-goal"),
    pytest.param(235.0, False, id="range-between-cells"),
    pytest.param(50.0, False, id="rear-range-places-robot-in-source"),
])
def test_corridor_arrival_requires_a_unique_rear_anchor(make, monkeypatch, rear_mm, arrived):
    """Seed 11 target 2: replay the recorded 783→801 mm forward graze."""
    from echomaze_brain.core.maze_map import MazeMap
    from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
    from echomaze_brain.core.types import CellObservation, PlannedAction, Pose, Primitive

    maze = MazeMap(4, 4, known_border=False)
    source = Pose(2, 0, Direction.EAST)
    maze.set_wall(2, 0, Direction.WEST, WallState.WALL)
    maze.set_wall(2, 0, Direction.EAST, WallState.OPEN)
    nav = Navigator(maze, NavMode.A_TO_B, source, goal_cells=[(2, 1)], use_absolute_heading=True)
    brain = make(params={"travel_params": TravelCheckParams(pitch_mm=365)}).brain
    brain.navigator = nav
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: [801.0] * 3)
    assert brain._verify_after_fwd(nav, [781.0, 783.0, 783.0], 1)
    assert nav.unverified_fwd and not nav.done

    before_probe = maze.get_stats()
    turn = nav.step(CellObservation({"L": True, "F": False, "R": True}, heading=Direction.EAST))
    assert turn.primitive == Primitive.TURN_180
    assert nav.pose_provisional and not nav.done
    nav.commit(turn, True)

    observation = CellObservation(
        {"F": rear_mm <= 220, "L": True, "R": True},
        heading=Direction.WEST, front_state=("echo", rear_mm),
    )
    assert nav.step(observation).primitive == Primitive.HALT
    assert nav.status != NavStatus.ARRIVED
    for _ in range(2):
        assert nav.step(observation).primitive == Primitive.HALT

    assert maze.get_stats() == before_probe, "ambiguous pose observations must not alter the map"
    if arrived:
        assert nav.status == NavStatus.ARRIVED
        assert nav.pose == Pose(2, 1, Direction.WEST) and not nav.pose_provisional
        with brain._lock:
            brain.maze_map = maze
            brain.nav_mode = "A_TO_B"
            brain._finish_navigation(nav)
            published = brain._mode_state_fields()["pose"]
            assert (published["heading"], published["heading_label"], published["pose_known"]) == (3, "W", True)
            brain._start_navigation("A_TO_B", [(2, 0)])
            try:
                next_nav = brain.navigator
                assert next_nav.pose == Pose(2, 1, Direction.WEST)
                assert next_nav.step(observation).primitive == Primitive.FWD_CELL
            finally:
                brain._running = False
    else:
        assert nav.status == NavStatus.FAULT
        assert "arrival not confirmed" in nav.fault_reason
        assert nav.pose_provisional


def test_corridor_arrival_adds_zero_turns_with_a_consistent_forward_ruler(make, monkeypatch):
    from echomaze_brain.core.maze_map import MazeMap
    from echomaze_brain.core.navigator import NavMode, Navigator, NavStatus
    from echomaze_brain.core.types import CellObservation, Pose, Primitive

    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(2, 0, Direction.WEST, WallState.WALL)
    maze.set_wall(2, 0, Direction.EAST, WallState.OPEN)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(2, 0, Direction.EAST), goal_cells=[(2, 1)])
    brain = make(params={"travel_params": TravelCheckParams(pitch_mm=365)}).brain
    brain.navigator = nav
    observation = CellObservation({"L": True, "F": False, "R": True}, heading=Direction.EAST)
    drive = nav.step(observation)
    nav.commit(drive, True)
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: [418.0] * 3)
    assert brain._verify_after_fwd(nav, [783.0] * 3, 1)
    # The complete action sequence is a straight drive and HALT, with zero turns.
    assert [drive.primitive, nav.step(observation).primitive] == [Primitive.FWD_CELL, Primitive.HALT]
    assert nav.status == NavStatus.ARRIVED and nav.pose.heading == Direction.EAST


# ---------------------------------------------------------------------------------------------------------------------
# Batch 7 RCA: pose-ambiguous band, lattice fold, close-then-invalid, far-echo 'range grew' guard (NOT RUN by the builder)
# ---------------------------------------------------------------------------------------------------------------------
def test_front_band_classification_matches_the_geometry():
    from echomaze_brain.core.front_check import FrontBandParams, FrontClass, classify_front_reading
    p = FrontBandParams()
    assert (p.wall_max_mm, p.open_min_mm) == (105.0, 350.0)
    for mm, cls in [(None, FrontClass.DEAD), (15.0, FrontClass.DEAD), (20.0, FrontClass.DEAD), (45.0, FrontClass.WALL),
                    (105.0, FrontClass.WALL), (106.0, FrontClass.AMBIGUOUS), (239.0, FrontClass.AMBIGUOUS),
                    (349.0, FrontClass.AMBIGUOUS), (350.0, FrontClass.OPEN), (410.0, FrontClass.OPEN)]:
        assert classify_front_reading(mm, p) == cls, mm


def test_fold_offset_matches_the_a2_truth():
    from echomaze_brain.core.front_check import fold_offset_mm
    for reading, truth in [(239.0, 171.0), (287.0, 124.0), (649.0, 125.0), (45.0, 0.0), (410.0, 0.0)]:
        assert abs(fold_offset_mm(reading) - truth) <= 3.0, reading


def test_close_then_invalid_rule():
    from echomaze_brain.core.front_check import close_then_invalid
    assert close_then_invalid([207, 175, 132, 106, 73, 45, None, None]) is True        # A3 sonar-trace
    assert close_then_invalid([45, 34, 27, 15, -2]) is True
    assert close_then_invalid([415, None]) is False                                    # never close
    assert close_then_invalid([45, 120, 300, None]) is False                           # it went away again
    assert close_then_invalid([45, 44, 46]) is False                                   # not invalid at the end


def test_check_front_wall_expected_invalid_after_close_is_too_close_only_with_history():
    from echomaze_brain.core.front_check import FrontCheckParams, FrontVerdict, check_front
    p = FrontCheckParams()
    v, why = check_front([None, None, None], True, p, history=[207, 175, 132, 106, 73, 45, None, None, None])
    assert v == FrontVerdict.TOO_CLOSE and "dead zone" in why
    v, _ = check_front([None, None, None], True, p)                                    # no history: unchanged behaviour
    assert v == FrontVerdict.INCONSISTENT
    v, _ = check_front([None, None, None], True, p, history=[415, None, None])
    assert v == FrontVerdict.INCONSISTENT


def test_check_travel_far_echo_range_grew_is_no_data_not_mismatch():
    from echomaze_brain.core.front_check import TravelCheckParams, TravelVerdict, check_travel
    p = TravelCheckParams(pitch_mm=365.0, margin_mm=60.0, far_ruler_max_mm=515.0)
    v, k, why = check_travel([994.0] * 3, [1312.0] * 3, 1, p)                          # batch-7 A3 precursor (side-wall graze)
    assert v == TravelVerdict.NO_DATA and "graze" in why
    v, k, _ = check_travel([300.0] * 3, [420.0] * 3, 1, p)                             # anchored (< 515): the range really grew
    assert v == TravelVerdict.MISMATCH and k == -1
    v, k, _ = check_travel([990.0] * 3, [786.0] * 3, 1, p)                             # batch-4 A2: far MISMATCH k>=0 unchanged
    assert v == TravelVerdict.MISMATCH and k == 1


# ------------------------------------------------------------------------------------------------------
# Builder Slice 1: Side-wall post-transition travel verification
# ------------------------------------------------------------------------------------------------------
def test_side_post_transition_core():
    from echomaze_brain.core.front_check import SidePostParams, check_side_post_transition
    from echomaze_brain.core.types import WallState

    # (a) WALL -> gap (L verified)
    ok, side, pre, post = check_side_post_transition(
        pre_l=120.0, post_l=None,
        pre_r=None, post_r=None,
        start_l=(WallState.WALL, 1.0), target_l=(WallState.OPEN, 1.0),
        start_r=(WallState.UNKNOWN, 0.0), target_r=(WallState.UNKNOWN, 0.0),
    )
    assert ok is True
    assert side == "L"
    assert pre == 120.0 and post is None

    # (b) gap -> WALL (R verified)
    ok, side, pre, post = check_side_post_transition(
        pre_l=None, post_l=None,
        pre_r=None, post_r=90.0,
        start_l=(WallState.UNKNOWN, 0.0), target_l=(WallState.UNKNOWN, 0.0),
        start_r=(WallState.OPEN, 1.0), target_r=(WallState.WALL, 1.0),
    )
    assert ok is True
    assert side == "R"
    assert pre is None and post == 90.0

    # Continuous wall rejected (stall defence)
    ok, _, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=100.0,
        pre_r=100.0, post_r=100.0,
        start_l=(WallState.WALL, 1.0), target_l=(WallState.WALL, 1.0),
        start_r=(WallState.WALL, 1.0), target_r=(WallState.WALL, 1.0),
    )
    assert ok is False

    # Disagreeing sides rejected
    ok, _, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=None,
        pre_r=None, post_r=None,
        start_l=(WallState.WALL, 1.0), target_l=(WallState.OPEN, 1.0),
        start_r=(WallState.OPEN, 1.0), target_r=(WallState.WALL, 1.0), # R contradicts target WALL
    )
    assert ok is False
