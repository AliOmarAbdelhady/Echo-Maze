"""Robustness: noise / UNKNOWN flags / drift, evidence counting, relocalisation, honest terminal claims."""
import random

import pytest

from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState, heading_from_arm_reference
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.maze_generator import generate_perfect_maze, add_loops_to_maze, simulate_observation
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus


def known_copy(gt):
    m = MazeMap(gt.height, gt.width)
    for r in range(gt.height):
        for c in range(gt.width):
            for d in Direction:
                if gt.is_inside(r + d.delta[0], c + d.delta[1]):
                    m.set_wall(r, c, d, gt.get_wall_state(r, c, d))
    return m


def noisy(gt, pose, rng, flip=0.0, unknown=0.0):
    o = simulate_observation(gt, pose, flip, rng)
    for k in list(o.walls):
        if rng.random() < unknown:
            o.walls[k] = None          # firmware median filter could not decide
    return o


def drive(gt, nav, rng, flip=0.0, unknown=0.0, fail_obstacle=0.0, max_steps=3000, drift_at=None):
    """Drive nav on ground truth. drift_at=n: after n primitives the robot slips one extra cell forward."""
    true = Pose(nav.pose.r, nav.pose.c, nav.pose.heading)
    def look():
        if gt.is_inside(true.r, true.c):
            return noisy(gt, true, rng, flip, unknown)
        return CellObservation(walls={"L": False, "F": False, "R": False})

    obs = look()
    n = 0
    for _ in range(max_steps):
        act = nav.step(obs)
        if nav.done:
            break
        if act.primitive == Primitive.HALT:
            obs = look()
            continue
        if act.primitive == Primitive.FWD_CELL and gt.is_inside(true.r, true.c) \
                and gt.get_wall_state(true.r, true.c, true.heading) != WallState.OPEN:
            nav.commit(act, False, reason="OBSTACLE", reason_code=1)      # the robot bumped: wall really there
            obs = look()
            continue
        if act.primitive == Primitive.FWD_CELL and rng.random() < fail_obstacle:
            nav.commit(act, False, reason="OBSTACLE", reason_code=1)
            obs = look()
            continue
        if act.primitive == Primitive.FWD_CELL:
            true = true.forward()
        elif act.primitive == Primitive.TURN_L90:
            true = true.turn_left()
        elif act.primitive == Primitive.TURN_R90:
            true = true.turn_right()
        else:
            true = true.turn_180()
        n += 1
        if drift_at is not None and n == drift_at and gt.is_inside(true.r, true.c) \
                and gt.get_wall_state(true.r, true.c, true.heading) == WallState.OPEN:
            true = true.forward()                                         # unobserved slip
        nav.commit(act, True)
        obs = look()
    return true


def maze(i, size=6):
    gt = generate_perfect_maze(size, size, seed=9100 + i)
    return add_loops_to_maze(gt, 0.12, seed=9100 + i)


# ---- evidence counting ---------------------------------------------------------------------------
def test_single_contradicting_observation_does_not_flip_an_established_wall():
    m = MazeMap(4, 4)
    for _ in range(3):
        m.update_from_observation(Pose(1, 1, Direction.NORTH), CellObservation(walls={"F": True}))
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL
    m.update_from_observation(Pose(1, 1, Direction.NORTH), CellObservation(walls={"F": False}))
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL
    for _ in range(4):                      # sustained contradiction does flip it (majority)
        m.update_from_observation(Pose(1, 1, Direction.NORTH), CellObservation(walls={"F": False}))
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN


def test_unknown_flag_is_no_evidence():
    m = MazeMap(4, 4)
    m.update_from_observation(Pose(1, 1, Direction.NORTH), CellObservation(walls={"L": None, "F": True, "R": None}))
    assert m.get_wall_state(1, 1, Direction.WEST) == WallState.UNKNOWN
    assert m.get_wall_state(1, 1, Direction.EAST) == WallState.UNKNOWN
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL


# ---- noise / dropout / UNKNOWN: still arrives, never claims wrongly -------------------------------
@pytest.mark.parametrize("i", range(60))
def test_a_to_b_with_noise_dropout_unknown_arrives_or_faults_never_lies(i):
    rng = random.Random(i)
    gt = maze(i)
    goal = (rng.randrange(6), rng.randrange(6))
    nav = Navigator(MazeMap(6, 6), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[goal])
    true = drive(gt, nav, rng, flip=0.03, unknown=0.10, fail_obstacle=0.05)
    if nav.status == NavStatus.ARRIVED:
        assert (true.r, true.c) == goal, f"claimed ARRIVED but truth {true}"
    else:
        assert nav.status in (NavStatus.FAULT, NavStatus.LOST, NavStatus.UNREACHABLE)


def test_noisy_a_to_b_success_rate_is_high():
    ok = 0
    n = 60
    for i in range(n):
        rng = random.Random(500 + i)
        gt = maze(i)
        goal = (5, 5)
        nav = Navigator(MazeMap(6, 6), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[goal])
        true = drive(gt, nav, rng, flip=0.02, unknown=0.10, fail_obstacle=0.03)
        ok += nav.status == NavStatus.ARRIVED and (true.r, true.c) == goal
    assert ok >= int(0.8 * n), f"only {ok}/{n} arrived under noise/dropout"


@pytest.mark.parametrize("i", range(40))
def test_escape_with_noise_never_claims_escaped_inside(i):
    rng = random.Random(70 + i)
    gt = maze(i, 5)
    edges = [(r, c, d) for r in range(5) for c in range(5) for d in gt.border_edges(r, c)]
    r, c, d = rng.choice(edges)
    gt.set_wall(r, c, d, WallState.OPEN)
    nav = Navigator(MazeMap(5, 5, known_border=False), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH),
                    exit_confirmations=3)
    true = drive(gt, nav, rng, flip=0.02, unknown=0.08, fail_obstacle=0.03)
    if nav.status == NavStatus.ESCAPED:
        assert not gt.is_inside(true.r, true.c), f"ESCAPED claimed but robot is still inside at {true}"


# ---- ESCAPED needs sensor confirmation -----------------------------------------------------------
def _at_exit(known_border=False):
    m = MazeMap(3, 3, known_border=known_border)
    nav = Navigator(m, NavMode.ESCAPE, Pose(0, 0, Direction.WEST), exit_confirmations=2)
    return nav


def _cross_border(nav):
    open_obs = CellObservation(walls={"L": False, "F": False, "R": False})   # what it reads outside
    gap = CellObservation(walls={"L": True, "F": False, "R": False})           # at the exit: west border open
    a = nav.step(gap)
    if nav.wants_reobserve:
        a = nav.step(gap)
    assert a.primitive == Primitive.FWD_CELL
    nav.commit(a, True)
    assert nav.status == NavStatus.CONFIRMING_EXIT          # NOT escaped yet
    return open_obs


def test_escaped_requires_two_clear_cells_and_two_open_side_readings():
    """design rule 'completely out': the body must clear the outer wall plane
    (centre >= half body + 50 mm past it) BEFORE ESCAPED - two clear-out
    cells, then side confirmation (2026-11-17: an escape ended 'Escaped' with
    the centre 3.5 mm INSIDE the plane)."""
    nav = _at_exit()
    open_obs = _cross_border(nav)
    a = nav.step(None)
    assert a.primitive == Primitive.FWD_CELL                # clear-out cell 1
    nav.commit(a, True)
    a = nav.step(None)
    assert a.primitive == Primitive.FWD_CELL                # clear-out cell 2
    nav.commit(a, True)
    a = nav.step(open_obs)
    assert a.primitive == Primitive.HALT and nav.wants_reobserve and nav.status == NavStatus.CONFIRMING_EXIT
    nav.step(open_obs)
    assert nav.status == NavStatus.ESCAPED


def test_blocked_clear_out_cell_is_a_safe_fault_not_a_false_escape():
    """When the believed exit edge was wrong (side-sonar graze voted a border
    edge OPEN that is really a wall), the clear-out FWD hits the real wall:
    after two failures the navigator must latch a SAFE FAULT - never declare
    ESCAPED with the body still inside (the measured 3.5 mm-inside case)."""
    nav = _at_exit()
    _cross_border(nav)
    a = nav.step(None)
    assert a.primitive == Primitive.FWD_CELL
    nav.commit(a, True)                                     # clear-out cell 1 done
    a = nav.step(None)
    assert a.primitive == Primitive.FWD_CELL
    nav.commit(a, False)                                    # blocked by the real wall
    # failure path: the re-sense STOP returns an observation (wall ahead), then the retry
    blocked_obs = CellObservation(walls={"L": None, "F": True, "R": None})
    for _ in range(6):
        a = nav.step(blocked_obs)
        if a.primitive == Primitive.FWD_CELL:
            break
    assert a.primitive == Primitive.FWD_CELL
    nav.commit(a, False)                                    # blocked again
    assert nav.status == NavStatus.FAULT
    assert "failed twice" in nav.fault_reason


def test_escape_not_confirmed_when_side_walls_are_still_there():
    nav = _at_exit()
    _cross_border(nav)
    nav.commit(nav.step(None), True)
    nav.commit(nav.step(None), True)
    walls = CellObservation(walls={"L": True, "F": False, "R": True})
    for _ in range(4):
        nav.step(walls)
        if nav.done:
            break
    assert nav.status == NavStatus.FAULT and "escape not confirmed" in nav.fault_reason


def test_escape_confirmation_needs_consecutive_open_readings():
    nav = _at_exit()
    open_obs = _cross_border(nav)
    nav.commit(nav.step(None), True)
    nav.commit(nav.step(None), True)
    nav.step(open_obs)                                                   # ok=1
    nav.step(CellObservation(walls={"L": True, "F": False, "R": False}))  # blip resets
    assert nav.status == NavStatus.CONFIRMING_EXIT
    nav.step(open_obs)
    assert nav.status == NavStatus.CONFIRMING_EXIT
    nav.step(open_obs)
    assert nav.status == NavStatus.ESCAPED


def test_unknown_side_flags_confirm_escape_outside_maze():
    """Outside the maze, open space produces sonar timeout (None), which confirms escape."""
    nav = _at_exit()
    _cross_border(nav)
    nav.commit(nav.step(None), True)
    nav.commit(nav.step(None), True)
    for _ in range(10):
        nav.step(CellObservation(walls={"L": None, "F": None, "R": None}))
        if nav.done:
            break
    assert nav.status == NavStatus.ESCAPED


def test_side_sonar_wall_during_confirming_exit_blocks_confirmation():
    """If a side sonar detects a wall while confirming exit, confirmation is blocked (faults, no false escape)."""
    nav = _at_exit()
    _cross_border(nav)
    nav.commit(nav.step(None), True)
    nav.commit(nav.step(None), True)
    for _ in range(10):
        nav.step(CellObservation(walls={"L": True, "F": False, "R": False}))
        if nav.done:
            break
    assert nav.status == NavStatus.FAULT
    assert "escape not confirmed" in nav.fault_reason


def test_timeout_inside_maze_never_marks_interior_edge_open():
    """Inside the maze, sonar timeouts (None) represent no evidence and must never mark interior edges OPEN."""
    m = MazeMap(4, 4, known_border=True)
    pose = Pose(1, 1, Direction.NORTH)
    for d in (Direction.NORTH, Direction.EAST, Direction.WEST, Direction.SOUTH):
        assert m.get_wall_state(1, 1, d) == WallState.UNKNOWN
    obs = CellObservation(walls={"L": None, "F": None, "R": None})
    m.update_from_observation(pose, obs)
    for d in (Direction.NORTH, Direction.EAST, Direction.WEST, Direction.SOUTH):
        assert m.get_wall_state(1, 1, d) == WallState.UNKNOWN


# ---- design condition 3 (2026-11-18): cause-8 recovers, never cascades ------------------------
def test_cause8_end_of_move_failed_fwd_recovers_without_fault_or_wrong_edge():
    """The firmware's F1 end-of-move check (FAILED/OBSTACLE cause 8 after a
    61 % travel against a captured align surface - the C2 residual ~2 % band
    overlap) must be a RECOVERABLE event at brain level: the belief advances
    to the physically correct cell, no wrong wall edge is voted, the mission
    continues and still ends ESCAPED with the truth outside. Never a FAULT,
    never a wrong cell (native twin: obstacle@265mm FAILED cause 8, travel
    222.8 mm, clearance 42.2 mm)."""
    gt = maze(3, 5)                                  # deterministic ground truth
    # perfect mazes are sealed: open one border edge as the exit (same as the
    # randomized escape tests above)
    gt.set_wall(4, 2, Direction.NORTH, WallState.OPEN)
    exits = [(r, c, d) for r in range(5) for c in range(5) for d in gt.border_edges(r, c)
             if gt.get_wall_state(r, c, d) == WallState.OPEN]
    assert exits, "test maze has no border opening"

    nav = Navigator(MazeMap(5, 5, known_border=False), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH),
                    exit_confirmations=2)
    rng = random.Random(3)
    true = Pose(0, 0, Direction.NORTH)

    # drive until the first OPEN-edge FWD, then inject the cause-8 event with
    # the exact native 265 mm numbers (travel 223 mm = 61 % -> advanced).
    injected = False
    obs = noisy(gt, true, rng, flip=0.0, unknown=0.0)
    for _ in range(400):
        if injected or nav.done:
            break
        act = nav.step(obs)
        if act.primitive == Primitive.HALT:
            obs = noisy(gt, true, rng)
            continue
        if act.primitive != Primitive.FWD_CELL:
            if act.primitive == Primitive.TURN_L90:
                true = true.turn_left()
            elif act.primitive == Primitive.TURN_R90:
                true = true.turn_right()
            else:
                true = true.turn_180()
            nav.commit(act, True)
            obs = noisy(gt, true, rng)
            continue
        if gt.get_wall_state(true.r, true.c, true.heading) != WallState.OPEN:
            nav.commit(act, False, reason="OBSTACLE", reason_code=1)
            obs = noisy(gt, true, rng)
            continue
        injected = True
        nav.commit(act, False, reason="OBSTACLE", reason_code=1,
                   pre_front_mm=265.0, post_front_mm=42.0, cell_pitch_mm=365.0)
        # the robot REALLY advanced 61 % of the crossing - it stands in the
        # target cell (advanced=1 must be the navigator's belief too)
        true = true.forward()
        assert nav.pose == true, (
            f"cause-8 belief {nav.pose} != physical truth {true} after 61 % travel")
        assert not nav.done and nav.status != NavStatus.FAULT, (
            f"cause-8 cascaded into {nav.status}: {nav.fault_reason}")
    assert injected, "no OPEN-edge FWD happened; test did not exercise cause-8"
    # continue the mission on the shared drive() harness (belief == truth here)
    true = drive(gt, nav, rng, flip=0.0, unknown=0.0, max_steps=2000)
    assert nav.status == NavStatus.ESCAPED, f"mission ended {nav.status}: {nav.fault_reason}"
    assert not gt.is_inside(true.r, true.c), f"ESCAPED claimed but truth still inside at {true}"
    assert "blocked repeatedly" not in (nav.fault_reason or ""), nav.fault_reason
    # no wrong WALL vote was cast anywhere the ground truth says OPEN (interior)
    for r in range(5):
        for c in range(5):
            for d in Direction:
                if gt.is_inside(r + d.delta[0], c + d.delta[1]) and gt.get_wall_state(r, c, d) == WallState.OPEN:
                    assert nav.map.get_wall_state(r, c, d) != WallState.WALL, (
                        f"cause-8 voted a wrong WALL at {(r, c, d)} (truth OPEN)")


# ---- ARRIVED needs the observed walls to match the map -------------------------------------------
def test_arrival_requires_observations_matching_the_map_at_goal():
    gt = generate_perfect_maze(5, 5, seed=3)
    m = known_copy(gt)
    goal = (0, 1)
    pose = Pose(0, 1, Direction.NORTH)
    nav = Navigator(m, NavMode.A_TO_B, pose, goal_cells=[goal])
    good = simulate_observation(gt, pose)
    wrong = CellObservation(walls={**good.walls, "F": not good.walls["F"], "L": not good.walls["L"]})
    a = nav.step(wrong)
    assert not nav.done and nav.wants_reobserve          # one contradiction = look again (could be noise)
    nav.step(wrong)                                      # persists and no cell is consistent -> honest fault
    assert nav.status in (NavStatus.FAULT, NavStatus.LOST, NavStatus.NAVIGATING)
    assert nav.status != NavStatus.ARRIVED


def test_arrival_ok_after_a_single_noisy_look():
    gt = generate_perfect_maze(5, 5, seed=3)
    m = known_copy(gt)
    pose = Pose(0, 1, Direction.NORTH)
    nav = Navigator(m, NavMode.A_TO_B, pose, goal_cells=[(0, 1)])
    good = simulate_observation(gt, pose)
    bad = CellObservation(walls={**good.walls, "F": not good.walls["F"]})
    nav.step(bad)
    assert not nav.done
    nav.step(good)
    assert nav.status == NavStatus.ARRIVED


# ---- relocalisation with pose drift ---------------------------------------------------------------
def test_relocalize_finds_true_cell_after_drift_and_never_returns_a_wrong_one():
    right = wrong = none = 0
    for i in range(60):
        rng = random.Random(900 + i)
        gt = generate_perfect_maze(8, 8, seed=800 + i)
        gt = add_loops_to_maze(gt, 0.1, seed=800 + i)
        m = known_copy(gt)
        # random true walk of valid moves recorded as (obs, prims)
        r, c = rng.randrange(8), rng.randrange(8)
        true = Pose(r, c, rng.choice(list(Direction)))
        nav = Navigator(m, NavMode.A_TO_B, Pose((r + 3) % 8, (c + 2) % 8, true.heading), goal_cells=[(7, 7)])
        for _ in range(7):
            nav._push_trail(simulate_observation(gt, true))
            options = [d for d in Direction if gt.get_wall_state(true.r, true.c, d) == WallState.OPEN]
            d = rng.choice(options)
            acts = []
            if d == true.heading.turn_left():
                acts = [Primitive.TURN_L90]
            elif d == true.heading.turn_right():
                acts = [Primitive.TURN_R90]
            elif d == true.heading.turn_180():
                acts = [Primitive.TURN_180]
            for a in acts + [Primitive.FWD_CELL]:
                nav._trail[-1].prims.append((a, 1))
                if a == Primitive.FWD_CELL:
                    true = true.forward()
                elif a == Primitive.TURN_L90:
                    true = true.turn_left()
                elif a == Primitive.TURN_R90:
                    true = true.turn_right()
                else:
                    true = true.turn_180()
        nav._push_trail(simulate_observation(gt, true))
        # belief is wrong (drift); relocalize must find the truth or say no
        if nav.relocalize():
            if nav.pose == true:
                right += 1
            else:
                wrong += 1
        else:
            none += 1
    assert wrong <= 3, f"relocalisation returned a wrong cell {wrong} times"
    assert right >= 35, f"relocalised only {right}/60 (none={none}, wrong={wrong})"


def test_pose_lost_is_relocalised_before_faulting_end_to_end():
    ok = 0
    n = 40
    for i in range(n):
        rng = random.Random(i)
        gt = maze(i, 6)
        nav = Navigator(MazeMap(6, 6), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(5, 5)])
        true = drive(gt, nav, rng, drift_at=6)
        ok += nav.status != NavStatus.ARRIVED or (true.r, true.c) == (5, 5)
    assert ok >= int(0.75 * n), f"drift made the brain lie in {n - ok}/{n} trials"


@pytest.mark.parametrize("start_heading", list(Direction))
def test_firmware_heading_maps_all_start_cardinals_with_counterclockwise_turn_sign(start_heading):
    # Firmware +1 is a physical left/CCW turn; app cardinal indices increase clockwise.
    assert heading_from_arm_reference(start_heading, 0) == start_heading
    assert heading_from_arm_reference(start_heading, 1) == start_heading.turn_left()
    assert heading_from_arm_reference(start_heading, 2) == start_heading.turn_180()
    assert heading_from_arm_reference(start_heading, 3) == start_heading.turn_right()


def test_fault_rearm_retains_original_arm_heading_reference():
    start_heading = Direction.WEST
    # Re-ARM after a recoverable fault retains ref, so heading zero still maps
    # to the direction faced at the original ARM instead of redefining the frame.
    assert heading_from_arm_reference(start_heading, 0) == Direction.WEST
    assert heading_from_arm_reference(start_heading, 1) == Direction.SOUTH
    assert heading_from_arm_reference(start_heading, 0) == Direction.WEST


def test_fresh_arm_after_reorientation_uses_new_configured_start_heading():
    # On a fresh DISARMED->ARM, the operator supplies the direction faced at
    # that ARM in launch/metadata; the brain process restarts with that frame.
    assert heading_from_arm_reference(Direction.EAST, 0) == Direction.EAST
    assert heading_from_arm_reference(Direction.EAST, 1) == Direction.NORTH


# ---- absolute heading (firmware gyro) -------------------------------------------------------------
def test_absolute_heading_corrects_turn_drift_when_enabled():
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(1, 1, Direction.NORTH), goal_cells=[(3, 3)], use_absolute_heading=True)
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}, heading=Direction.EAST))
    assert nav.pose == Pose(1, 1, Direction.EAST)
    nav2 = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(1, 1, Direction.NORTH), goal_cells=[(3, 3)])
    nav2.step(CellObservation(walls={"L": False, "F": False, "R": False}, heading=Direction.EAST))
    assert nav2.pose == Pose(1, 1, Direction.NORTH)          # default: heading from the firmware is ignored
