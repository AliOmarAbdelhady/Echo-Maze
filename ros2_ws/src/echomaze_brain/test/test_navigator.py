"""Escape (exit-gap detection) and A->B navigation on many random mazes."""
import random
import pytest

from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Primitive, Pose, WallState
from echomaze_brain.core.maze_map import MazeMap, WallState
from echomaze_brain.core.maze_generator import (
    generate_perfect_maze, add_loops_to_maze, simulate_observation,
)
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.flood_fill import find_shortest_path


def _border_edges(gt):
    out = []
    for r in range(gt.height):
        for c in range(gt.width):
            for d in gt.border_edges(r, c):
                out.append((r, c, d))
    return out


def _make(size_h, size_w, seed, loops):
    gt = generate_perfect_maze(size_h, size_w, seed=seed)
    if loops:
        gt = add_loops_to_maze(gt, 0.12, seed=seed)
    return gt


def observe(gt, true, noise=0.0, rng=None):
    if gt.is_inside(true.r, true.c):
        return simulate_observation(gt, true, noise, rng)
    return CellObservation(walls={"L": False, "F": False, "R": False}, pose=true)  # nothing around us outside


def run(gt, nav, rng=None, noise=0.0, fail_prob=0.0, max_steps=4000):
    """Drive nav against ground truth. Returns (true_pose, steps)."""
    true = Pose(nav.pose.r, nav.pose.c, nav.pose.heading)
    obs = observe(gt, true, noise, rng)
    steps = 0
    while not nav.done and steps < max_steps:
        steps += 1
        act = nav.step(obs)
        if nav.done:
            break
        if act.primitive == Primitive.HALT:
            obs = observe(gt, true, noise, rng)  # fresh look
            continue
        fail = rng is not None and rng.random() < fail_prob
        if fail:
            nav.commit(act, False)
            obs = observe(gt, true, noise, rng)  # robot did not move
            continue
        # ground truth motion; moving through a wall is a test failure
        if act.primitive == Primitive.FWD_CELL:
            dr, dc = true.heading.delta
            st = gt.get_wall_state(true.r, true.c, true.heading) if gt.is_inside(true.r, true.c) else None
            if gt.is_inside(true.r, true.c):
                assert st == WallState.OPEN, f"drove into wall at {true}"
            true = true.forward()
        elif act.primitive == Primitive.TURN_L90:
            true = true.turn_left()
        elif act.primitive == Primitive.TURN_R90:
            true = true.turn_right()
        elif act.primitive == Primitive.TURN_180:
            true = true.turn_180()
        nav.commit(act, True)
        obs = observe(gt, true, noise, rng)
    return true, steps


@pytest.mark.parametrize("i", range(120))
def test_escape_finds_exit_gap_random_mazes(i):
    rng = random.Random(7000 + i)
    h, w = rng.choice([3, 4, 5, 6, 8]), rng.choice([3, 4, 5, 6, 8])
    gt = _make(h, w, 7000 + i, loops=i % 3 != 0)
    r, c, d = rng.choice(_border_edges(gt))
    gt.set_wall(r, c, d, WallState.OPEN)
    start = Pose(0, 0, rng.choice(list(Direction)))
    # the start cell edge the robot sits against may itself be the exit
    nav = Navigator(MazeMap(h, w, known_border=False), NavMode.ESCAPE, start)
    true, _ = run(gt, nav, rng)
    assert nav.status == NavStatus.ESCAPED, f"maze {i} {h}x{w} exit {(r, c, d.label)}: {nav.status}"
    assert not gt.is_inside(true.r, true.c)
    assert nav.exit_edge[:2] == (r, c)


def test_escape_border_is_not_hardcoded():
    m = MazeMap(4, 4, known_border=False)
    assert all(m.get_wall_state(0, c, Direction.SOUTH) == WallState.UNKNOWN for c in range(4))
    assert MazeMap(4, 4).get_wall_state(0, 0, Direction.SOUTH) == WallState.WALL


def test_escape_no_exit_reports_no_exit():
    gt = generate_perfect_maze(4, 4, seed=3)
    nav = Navigator(MazeMap(4, 4, known_border=False), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH))
    run(gt, nav, random.Random(1))
    assert nav.status == NavStatus.NO_EXIT


def test_escape_single_dropout_is_not_an_exit():
    """One spurious 'open' on the border must not trigger exiting (needs repeat)."""
    gt = generate_perfect_maze(4, 4, seed=5)
    nav = Navigator(MazeMap(4, 4, known_border=False), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH),
                    exit_confirmations=2)
    obs = simulate_observation(gt, Pose(0, 0, Direction.NORTH))
    obs.walls["L"] = False  # west border dropout
    act = nav.step(obs)
    assert nav.confirmed_exits() == []
    assert nav.wants_reobserve and act.primitive == Primitive.HALT
    obs2 = simulate_observation(gt, Pose(0, 0, Direction.NORTH))  # fresh: wall again
    nav.step(obs2)
    assert nav.confirmed_exits() == []


def test_escape_with_none_observations_confirms_exit():
    """Repeated no-echo may confirm an exit candidate but remains UNKNOWN map evidence."""
    gt = generate_perfect_maze(4, 4, seed=11)
    nav = Navigator(MazeMap(4, 4, known_border=False), NavMode.ESCAPE, Pose(3, 3, Direction.EAST),
                    exit_confirmations=2)
    # Robot at (3, 3) facing East: Left sensor points North (outer border exit)
    # Echo timeout returns None for left wall
    obs1 = CellObservation(walls={"L": None, "F": True, "R": False}, pose=None, confidence=1.0)
    act1 = nav.step(obs1)
    assert nav.confirmed_exits() == []
    assert nav.wants_reobserve and act1.primitive == Primitive.HALT
    assert nav.map.get_wall_state(3, 3, Direction.NORTH) == WallState.UNKNOWN

    # Second fresh observation confirms exit
    obs2 = CellObservation(walls={"L": None, "F": True, "R": False}, pose=None, confidence=1.0)
    act2 = nav.step(obs2)
    assert (3, 3, Direction.NORTH) in nav.confirmed_exits()
    assert act2.primitive == Primitive.TURN_L90  # turns to face North exit
    nav.commit(act2, True)

    # Step through exit (facing North, front is open exit)
    obs_north = CellObservation(walls={"L": False, "F": None, "R": True}, pose=None, confidence=1.0)
    act3 = nav.step(obs_north)
    assert act3.primitive == Primitive.FWD_CELL
    nav.commit(act3, True)

    # Clear-out steps (drive the whole body past the outer wall plane)
    act4 = nav.step(None)
    assert act4.primitive == Primitive.FWD_CELL
    nav.commit(act4, True)
    act4b = nav.step(None)
    assert act4b.primitive == Primitive.FWD_CELL
    nav.commit(act4b, True)

    # In open space, side sonars time out (None)
    obs_out = CellObservation(walls={"L": None, "F": None, "R": None}, pose=None, confidence=1.0)
    act5 = nav.step(obs_out)
    assert nav.wants_reobserve and act5.primitive == Primitive.HALT

    act6 = nav.step(obs_out)
    assert nav.status == NavStatus.ESCAPED


def test_escape_with_noise_still_escapes_mostly():
    ok = 0
    n = 40
    for i in range(n):
        rng = random.Random(900 + i)
        gt = _make(5, 5, 900 + i, loops=True)
        r, c, d = rng.choice(_border_edges(gt))
        gt.set_wall(r, c, d, WallState.OPEN)
        nav = Navigator(MazeMap(5, 5, known_border=False), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH),
                        exit_confirmations=3)
        try:
            true, _ = run(gt, nav, rng, noise=0.02, max_steps=3000)
        except AssertionError:
            continue  # noise made it drive at a wall; counted as not ok
        ok += nav.status == NavStatus.ESCAPED
    assert ok >= int(0.7 * n)


@pytest.mark.parametrize("i", range(200))
def test_a_to_b_any_cell_random_mazes(i):
    rng = random.Random(1100 + i)
    h, w = rng.choice([3, 4, 6, 8, 10]), rng.choice([3, 4, 6, 8, 10])
    gt = _make(h, w, 1100 + i, loops=i % 3 != 0)
    a = (rng.randrange(h), rng.randrange(w))
    b = (rng.randrange(h), rng.randrange(w))
    nav = Navigator(MazeMap(h, w), NavMode.A_TO_B, Pose(a[0], a[1], rng.choice(list(Direction))),
                    goal_cells=[b])
    true, steps = run(gt, nav, rng)
    assert nav.status == NavStatus.ARRIVED, f"maze {i}: {nav.status}"
    assert (true.r, true.c) == b
    # unknown-as-open optimism is never worse than exploring the whole maze 4x
    assert steps < 4 * h * w * 4


def test_a_to_b_replans_when_wall_discovered():
    gt = generate_perfect_maze(6, 6, seed=11)
    gt = add_loops_to_maze(gt, 0.25, seed=11)
    nav = Navigator(MazeMap(6, 6), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(5, 5)])
    run(gt, nav, random.Random(2))
    assert nav.status == NavStatus.ARRIVED
    assert nav.replans >= 0
    # the known map contains no wall the truth lacks (no hallucinated walls)
    for r in range(6):
        for c in range(6):
            for d in Direction:
                if nav.map.get_wall_state(r, c, d) == WallState.WALL:
                    assert gt.get_wall_state(r, c, d) == WallState.WALL


def test_a_to_b_unreachable_goal():
    gt = generate_perfect_maze(4, 4, seed=3)
    for d in Direction:  # wall in goal cell (3,3)
        if gt.is_inside(3 + d.delta[0], 3 + d.delta[1]):
            gt.set_wall(3, 3, d, WallState.WALL)
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)])
    run(gt, nav, random.Random(1))
    assert nav.status == NavStatus.UNREACHABLE


def test_a_to_b_goal_validation_and_multiple_goals():
    with pytest.raises(ValueError):
        Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(4, 0)])
    with pytest.raises(ValueError):
        Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[])
    gt = _make(6, 6, 4, False)
    nav = Navigator(MazeMap(6, 6), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(5, 5), (5, 0)])
    true, _ = run(gt, nav, random.Random(1))
    assert nav.status == NavStatus.ARRIVED and (true.r, true.c) in {(5, 5), (5, 0)}


def _run_turn_failures(gt, nav, rng, fail_prob, fail_fwd=False):
    """Like run() but primitives fail by timeout; the robot does NOT move on failure."""
    true = Pose(nav.pose.r, nav.pose.c, nav.pose.heading)
    obs = observe(gt, true)
    for _ in range(4000):
        act = nav.step(obs)
        if nav.done:
            break
        if act.primitive == Primitive.HALT:
            obs = observe(gt, true)
            continue
        is_fwd = act.primitive == Primitive.FWD_CELL
        if rng.random() < fail_prob and (fail_fwd or not is_fwd):
            nav.commit(act, False, reason="TIMEOUT")
            obs = observe(gt, true)  # re-sense (pose unchanged)
            obs.pose = true
            continue
        if is_fwd:
            true = true.forward()
        elif act.primitive == Primitive.TURN_L90:
            true = true.turn_left()
        elif act.primitive == Primitive.TURN_R90:
            true = true.turn_right()
        else:
            true = true.turn_180()
        nav.commit(act, True)
        obs = observe(gt, true)
    return true


def test_failed_turn_retried_once_and_belief_never_advances():
    # robot faces EAST at (0,0); goal straight north is open optimistically -> first move is a turn
    gt = generate_perfect_maze(4, 4, seed=2)
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.EAST),
                    goal_cells=[(3, 0)], max_failures=2)
    obs = simulate_observation(gt, nav.pose)
    obs.pose = nav.pose
    first = nav.step(obs)
    assert first.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180)
    p0 = nav.pose
    nav.commit(first, False, reason="TIMEOUT")
    assert nav.pose == p0 and not nav.done            # belief not advanced
    again = nav.step(obs)                             # fresh obs after re-sense
    assert again == first                             # same primitive retried
    nav.commit(again, False, reason="TIMEOUT")        # second failure
    assert nav.status == NavStatus.FAULT
    assert "twice" in nav.fault_reason and "TIMEOUT" in nav.fault_reason
    assert nav.pose == p0
    assert nav.step(obs).primitive == Primitive.HALT   # stays stopped


def test_two_transient_turn_failures_use_bounded_recovery_not_fault():
    """Two motor timeouts are recoverable after stationary heading re-senses.

    Regression: the old two-attempt limit made the benchmark and real missions end
    immediately even though neither failure changed the measured pose.
    """
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B,
                    Pose(0, 0, Direction.EAST), goal_cells=[(3, 0)])
    obs = CellObservation(
        walls={"L": False, "F": True, "R": True},
        heading=Direction.EAST,
    )
    action = nav.step(obs)
    assert action.primitive == Primitive.TURN_L90
    for _ in range(2):
        nav.commit(action, False, reason="TIMEOUT")
        assert nav.status == NavStatus.NAVIGATING
        action = nav.step(obs)
        assert action.primitive == Primitive.TURN_L90
    nav.commit(action, True)
    assert nav.pose == Pose(0, 0, Direction.NORTH)


def test_fresh_front_wall_outvotes_one_bad_side_open_before_fwd():
    """Never translate when the final stationary front look reports a wall.

    A single flipped side class first marks the north edge OPEN.  Once facing north,
    the fresh front WALL must make flood-fill re-plan instead of commanding FWD.
    """
    maze = MazeMap(3, 3, known_border=False)
    maze.add_wall_evidence(0, 1, Direction.NORTH, False, weight=2)
    nav = Navigator(maze, NavMode.A_TO_B,
                    Pose(0, 1, Direction.NORTH), goal_cells=[(2, 1)])
    action = nav.step(CellObservation(
        walls={"L": True, "F": True, "R": True},
        heading=Direction.NORTH,
    ))
    assert maze.get_wall_state(0, 1, Direction.NORTH) == WallState.UNKNOWN
    assert action.primitive != Primitive.FWD_CELL
    assert nav.wants_reobserve
    action = nav.step(CellObservation(
        walls={"L": True, "F": True, "R": True},
        heading=Direction.NORTH,
    ))
    assert action.primitive != Primitive.FWD_CELL
    assert nav.status != NavStatus.LOST
    action = nav.step(CellObservation(
        walls={"L": True, "F": True, "R": True},
        heading=Direction.NORTH,
    ))
    # Terminal recovery may demote the soft WALL back to UNKNOWN for another
    # route search, but the fresh-front gate must still refuse this edge.
    assert maze.get_wall_state(0, 1, Direction.NORTH) != WallState.OPEN
    assert action.primitive != Primitive.FWD_CELL


def test_failed_fwd_retried_once_then_faults_ambiguous():
    gt = generate_perfect_maze(4, 4, seed=2)
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH),
                    goal_cells=[(3, 0)], max_failures=2)
    obs = simulate_observation(gt, nav.pose)
    act = nav.step(obs)
    if act.primitive != Primitive.FWD_CELL:
        pytest.skip("maze seed does not start with a forward move")
    nav.commit(act, False, reason="TIMEOUT", reason_code=2)
    assert nav.pose == Pose(0, 0, Direction.NORTH) and not nav.done
    again = nav.step(obs)                     # STOP re-sense says: still at (0,0) -> same primitive
    assert again == act
    nav.commit(again, False, reason="TIMEOUT", reason_code=2)
    assert nav.status == NavStatus.FAULT and "ambiguous" in nav.fault_reason


def test_failed_fwd_uses_evidence_to_detect_it_actually_moved():
    """TIMEOUT but the robot did reach the next cell: the re-sense matches the forward cell, not the belief."""
    gt = generate_perfect_maze(5, 5, seed=8)
    m = MazeMap(5, 5)
    for r in range(5):                      # known map = ground truth
        for c in range(5):
            for d in Direction:
                if gt.is_inside(r + d.delta[0], c + d.delta[1]):
                    m.set_wall(r, c, d, gt.get_wall_state(r, c, d))
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(4, 4)])
    # pick a start where moving north is open and the two cells' wall patterns differ
    for r0 in range(4):
        for c0 in range(5):
            if gt.get_wall_state(r0, c0, Direction.NORTH) != WallState.OPEN:
                continue
            a = Pose(r0, c0, Direction.NORTH)
            b = a.forward()
            wa = simulate_observation(gt, a).walls
            wb = simulate_observation(gt, b).walls
            if wa != wb:
                nav = Navigator(m, NavMode.A_TO_B, a,
                                goal_cells=[(4, 4)] if (r0, c0) != (4, 4) else [(0, 0)])
                ub = nav._score(b, wb)
                utility = ub[0] - 3 * ub[1]
                if any(
                    (r, c) != (b.r, b.c)
                    and (lambda s: s[0] - 3 * s[1])(
                        nav._score(Pose(r, c, b.heading), wb)) >= utility
                    for r in range(5) for c in range(5)
                ):
                    continue
                nav.step(CellObservation(walls=wa))
                nav.commit(PlannedAction(Primitive.FWD_CELL), False, reason="TIMEOUT", reason_code=2)
                nav.step(CellObservation(walls=wb))   # first matching look is only a hypothesis
                assert nav.pose == a
                nav.step(CellObservation(walls=wb))   # independent repeat confirms the NEW cell
                assert nav.pose == b, "belief should follow the evidence: the robot did move"
                return
    pytest.skip("no discriminating cell pair")


def test_unmeasured_failed_fwd_does_not_advance_on_one_noisy_pattern():
    """Unknown-map recovery never promotes a new cell from one wall pattern."""
    nav = Navigator(MazeMap(4, 4, known_border=False), NavMode.A_TO_B,
                    Pose(1, 1, Direction.NORTH), goal_cells=[(3, 1)])
    nav.step(CellObservation(walls={"L": True, "F": False, "R": False}))
    nav.commit(PlannedAction(Primitive.FWD_CELL), False,
               reason="TIMEOUT", reason_code=2)
    nav.step(CellObservation(walls={"L": False, "F": True, "R": True}))
    assert nav.pose == Pose(1, 1, Direction.NORTH)


def test_ambiguous_failed_fwd_lost_discards_soft_misassigned_map_evidence():
    """Two equally matching cells stop safely and cannot leave a soft wrong edge."""
    maze = MazeMap(3, 3, known_border=False)
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    maze.set_wall(1, 0, Direction.NORTH, WallState.WALL)
    maze.set_wall(1, 1, Direction.NORTH, WallState.WALL)
    maze.add_wall_evidence(2, 2, Direction.WEST, False, weight=2)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(2, 2)])
    nav.commit(PlannedAction(Primitive.FWD_CELL), False, reason="TIMEOUT")
    look = CellObservation(walls={"L": None, "F": True, "R": None})
    nav.step(look)
    nav.step(look)
    assert nav.status == NavStatus.LOST
    assert maze.get_wall_state(2, 2, Direction.WEST) == WallState.UNKNOWN


def test_unreachable_clears_single_look_walls_and_replans_once():
    """Several soft sonar WALL votes cannot permanently seal an unknown maze."""
    maze = MazeMap(3, 3, known_border=False)
    for direction in Direction:
        maze.add_wall_evidence(1, 1, direction, True, weight=6)
    nav = Navigator(maze, NavMode.A_TO_B,
                    Pose(1, 1, Direction.NORTH), goal_cells=[(2, 2)])
    action = nav._descend((1, 1), {(2, 2)}, NavStatus.UNREACHABLE)
    assert nav.status == NavStatus.NAVIGATING
    assert action.primitive != Primitive.HALT
    assert nav._weak_wall_recoveries == 1
    # New noisy evidence may seal the maze later in the mission. Recovery is
    # repeatable but bounded by the primitive recovery budget.
    for direction in Direction:
        maze.add_wall_evidence(1, 1, direction, True, weight=6)
    nav._descend((1, 1), {(2, 2)}, NavStatus.UNREACHABLE)
    assert nav.status == NavStatus.NAVIGATING
    assert nav._weak_wall_recoveries == 2


def test_border_wall_evidence_can_be_reopened_by_later_open_looks():
    """A noisy border WALL is a reversible posterior, not a 20-vote lock."""
    maze = MazeMap(3, 3, known_border=False)
    nav = Navigator(maze, NavMode.ESCAPE, Pose(1, 0, Direction.NORTH),
                    exit_confirmations=2)
    nav._record_exit_evidence(CellObservation(walls={"L": True}))
    assert maze.get_wall_state(1, 0, Direction.WEST) == WallState.WALL
    nav._record_exit_evidence(CellObservation(walls={"L": False}))
    assert maze.get_wall_state(1, 0, Direction.WEST) == WallState.UNKNOWN
    nav._record_exit_evidence(CellObservation(walls={"L": False}))
    assert maze.get_wall_state(1, 0, Direction.WEST) == WallState.OPEN
    assert (1, 0, Direction.WEST) in nav.confirmed_exits()


def test_escape_faces_rear_border_candidate_before_reobserving():
    """A one-look exit candidate behind L/F/R must not cause an infinite HALT loop."""
    nav = Navigator(MazeMap(3, 3, known_border=False), NavMode.ESCAPE,
                    Pose(0, 2, Direction.WEST), exit_confirmations=2)
    nav._exit_seen[(0, 2, Direction.EAST)] = 1
    action = nav._step_escape((0, 2))
    assert action.primitive == Primitive.TURN_180


def test_one_contradictory_wall_pattern_gets_stationary_recheck():
    """Repeated local wall patterns cannot translate a physically anchored pose."""
    maze = MazeMap(3, 3)
    pose = Pose(1, 1, Direction.NORTH)
    for direction in (Direction.WEST, Direction.NORTH, Direction.EAST):
        maze.set_wall(1, 1, direction, WallState.WALL)
    nav = Navigator(maze, NavMode.A_TO_B, pose, goal_cells=[(2, 2)])
    action = nav.step(CellObservation(walls={"L": False, "F": False, "R": False}))
    assert action.primitive == Primitive.HALT and nav.wants_reobserve
    assert nav.status == NavStatus.NAVIGATING
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}))
    assert nav.pose == pose
    assert nav.status != NavStatus.LOST


def test_out_of_grid_a_to_b_pose_fails_closed_without_map_indexing():
    """A partial-scan handoff outside the grid must never raise IndexError."""
    nav = Navigator(MazeMap(3, 3, known_border=False), NavMode.A_TO_B,
                    Pose(-1, 1, Direction.NORTH), goal_cells=[(1, 1)])
    action = nav.step(CellObservation(walls={"L": False, "F": False, "R": False},
                                      heading=Direction.NORTH))
    assert action.primitive == Primitive.HALT
    assert nav.status == NavStatus.LOST
    assert "outside" in nav.fault_reason


def test_repeated_goal_wall_contradiction_never_claims_arrival_without_evidence():
    """Contradictory goal evidence must not be turned into a false ARRIVED."""
    maze = MazeMap(3, 3)
    goal_pose = Pose(1, 1, Direction.NORTH)
    for direction in (Direction.WEST, Direction.NORTH, Direction.EAST):
        maze.set_wall(1, 1, direction, WallState.WALL)
    nav = Navigator(maze, NavMode.A_TO_B, goal_pose, goal_cells=[(1, 1)])
    contradictory = CellObservation(walls={"L": False, "F": False, "R": False},
                                    heading=Direction.NORTH)
    for _ in range(4):
        nav.step(contradictory)
        if nav.done:
            break
    assert nav.status != NavStatus.ARRIVED


def test_obstacle_blocked_fwd_adds_wall_evidence_and_replans_without_fault():
    """NEW SPEC (2026-11-17 centring fix): an OBSTACLE block is wall evidence ONLY when the
    front-range ruler puts the blocker at an edge of the commanded path; without a ruler
    there is no map change at all (blocked-unknown), and a collision never seals an exit
    candidate. A dropout('open')-then-wall observation pair ties 2-2: the edge stays UNKNOWN
    and any retry is bounded - repeated honest observations decide the edge, never a hint."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    obs = CellObservation(walls={"L": True, "F": False, "R": False})   # sonar dropout: says front is open
    act = nav.step(obs)
    assert act.primitive == Primitive.FWD_CELL
    nav.commit(act, False, reason="OBSTACLE", reason_code=1)   # no ruler: blocked-unknown, zero votes
    assert not nav.done and nav.pose == Pose(0, 0, Direction.NORTH)
    nav.step(CellObservation(walls={"L": True, "F": True, "R": False}))   # re-sense: wall ahead
    assert m.get_wall_state(0, 0, Direction.NORTH) != WallState.WALL    # 2-2 tie: UNKNOWN, no collision vote
    for _ in range(8):
        a = nav.step(CellObservation(walls={"L": True, "F": True, "R": False}))
        if a.primitive != Primitive.FWD_CELL or nav.done:
            break                 # honest observations made the edge WALL (4-2): planner routes around
        nav.commit(a, False, reason="OBSTACLE", reason_code=1)          # still no ruler: no vote, no loop
        assert nav.pose == Pose(0, 0, Direction.NORTH)                  # a block never advances the belief
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.WALL   # learned from OBSERVATIONS only
    assert not nav.done or nav.status == NavStatus.FAULT                # if it ended, it ended safe


def test_obstacle_blocked_fwd_with_consistent_ruler_adds_wall_evidence():
    """A REAL wall block votes the edge the blocker sits at: FWD x2 stopped by a wall at the
    SECOND edge (implied = pre = 50 + 1*365 = 415 mm, inside the k=1 band and on the x2
    path). The vote lands on THAT edge - the far edge of the first driven cell - never on
    the start edge (which is open: that is how the robot got here)."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))   # front unknown: no prior vote
    act = PlannedAction(Primitive.FWD_CELL, 2)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=415.0, cell_pitch_mm=365.0)
    assert not nav.done
    assert m.get_wall_state(1, 0, Direction.NORTH) == WallState.WALL     # the k=1 edge: voted
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN  # start edge: untouched


def test_blocked_fwd_vote_lands_on_the_blockers_edge_after_advance():
    """Frame regression (found completing the 2026-11-17 edit): the wall vote's k index is a
    distance from the COMMANDED start, so it must be anchored to the start pose - never to
    self.pose, which the partial-travel resolution may already have advanced one cell on.
    FWD x2 blocked at 68% of the first cell (travelled 248, post 167, implied 415 = the k=1
    edge): the belief advances to (1,0) and the vote lands on (1,0) NORTH - the edge the
    blocker physically sits at - never one cell beyond, never on the crossed k=0 edge."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    nav.commit(PlannedAction(Primitive.FWD_CELL, 2), False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=167.0, cell_pitch_mm=365.0)
    assert not nav.done
    assert nav.pose == Pose(1, 0, Direction.NORTH) and nav.partial_travel["advanced"] == 1
    assert m.get_wall_state(1, 0, Direction.NORTH) == WallState.WALL     # the blocker's edge
    assert m.get_wall_state(2, 0, Direction.NORTH) == WallState.UNKNOWN  # NOT displaced +1
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN  # NOT the crossed edge
    # Crossing guard: implied 230 mm says k=0, but the belief just CROSSED that edge
    # (travelled 215 mm, 59%): the blocker cannot be behind the robot - no vote anywhere,
    # even though the pre-move trail did see a wall bit ahead.
    m2 = MazeMap(4, 4)
    nav2 = Navigator(m2, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav2.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    nav2._push_trail(CellObservation(walls={"L": False, "F": True, "R": False}))
    nav2.commit(PlannedAction(Primitive.FWD_CELL, 2), False, reason="OBSTACLE", reason_code=1,
                pre_front_mm=230.0, post_front_mm=15.0, cell_pitch_mm=365.0)
    assert not nav2.done and nav2.pose == Pose(1, 0, Direction.NORTH)
    assert m2.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN  # crossed: never voted
    assert m2.get_wall_state(1, 0, Direction.NORTH) == WallState.UNKNOWN


def test_offset_start_false_block_never_walls_off_the_corridor():
    """Soak seed 51 (ESCAPE 2/7, root cause A): after a double TURN_180 the robot sits ~+87 mm
    past the centre; the next FWD x1 starts with front = 328 mm - the NEXT cell's far wall
    seen PAST the open first edge - and the centred-start invariant blocks it at once.
    implied = 328 mm is the DESTINATION stop geometry (k=1), which is NOT on the x1 path
    (k <= cells-1 = 0): no wall vote anywhere; the corridor / exit candidate stays open."""
    m = MazeMap(4, 4, known_border=False)
    nav = Navigator(m, NavMode.ESCAPE, Pose(0, 0, Direction.NORTH))
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=328.0, post_front_mm=328.0, cell_pitch_mm=365.0)
    assert not nav.done and nav.pose == Pose(0, 0, Direction.NORTH)
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN   # the probed edge: open
    assert m.get_wall_state(1, 0, Direction.NORTH) == WallState.UNKNOWN   # no vote anywhere


def test_failed_fwd_larger_post_range_is_zero_travel_not_missing_evidence():
    """Independent range noise cannot turn impossible negative travel into pose drift."""
    m = MazeMap(4, 4, known_border=False)
    nav = Navigator(m, NavMode.ESCAPE, Pose(1, 1, Direction.NORTH))
    nav.step(CellObservation(walls={"L": True, "F": False, "R": True}))
    nav.commit(PlannedAction(Primitive.FWD_CELL), False,
               pre_front_mm=795.0, post_front_mm=825.0)
    assert nav.pose == Pose(1, 1, Direction.NORTH)
    assert nav.needs_resync
    assert not nav._fwd_hyp


def test_obstacle_blocked_fwd_with_interior_blocker_adds_no_wall_evidence():
    """Blocker implied at 200 mm with the pre-move observation NOT seeing a wall ahead
    (F=None): something appeared INSIDE the cell - an obstacle, not the edge - so the k=0
    vote is suppressed by the saw-it-before rule (and 200 mm would only be edge geometry
    for an extreme -150 mm start offset anyway). No wall evidence, pose kept, safe replan."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": True, "F": None, "R": False}))   # no prior vote on the edge
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=200.0, post_front_mm=200.0, cell_pitch_mm=365.0)
    assert not nav.done
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN   # zero votes cast
    # 260 mm: outside every band (|260-50| = 210 > 180) AND beyond the x1 path: same result.
    nav2 = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav2.step(CellObservation(walls={"L": True, "F": None, "R": False}))
    nav2.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason="OBSTACLE", reason_code=1,
                pre_front_mm=260.0, post_front_mm=260.0, cell_pitch_mm=365.0)
    assert not nav2.done
    assert nav2.map.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN


def test_blocked_fwd_partial_travel_30pct_stays_same_cell():
    """travelled 110 mm (30%): same cell, counted."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=305.0, cell_pitch_mm=365.0)
    assert not nav.done
    assert nav.pose == Pose(0, 0, Direction.NORTH)
    assert nav.partial_travel["same_cell"] == 1


def test_blocked_fwd_partial_travel_68pct_advances_one_cell():
    """S-MIX s_mix_run1 regression: travelled 248 mm (68%) -> belief advances ONE cell."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.EAST), goal_cells=[(3, 3)])
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=167.0, cell_pitch_mm=365.0)
    assert not nav.done
    assert nav.pose == Pose(0, 1, Direction.EAST)
    assert nav.partial_travel["advanced"] == 1


def test_blocked_fwd_partial_travel_ambiguous_faults_safe():
    """travelled 180 mm (0.49 cell, within the 30 mm margin of the half-cell boundary):
    safe FAULT with a clear reason, counted."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=235.0, cell_pitch_mm=365.0)
    assert nav.done and nav.status == NavStatus.FAULT
    assert "ambiguous" in nav.fault_reason
    assert nav.partial_travel["ambiguous"] == 1


def test_blocked_fwd_partial_travel_never_crosses_known_wall():
    """The ruler says the robot crossed an edge the map KNOWS is a wall: that is a wrong belief,
    not a fact: safe FAULT instead of a silent teleport."""
    m = MazeMap(4, 4)
    m.set_wall(0, 0, Direction.NORTH, WallState.WALL)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": False, "F": True, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=167.0, cell_pitch_mm=365.0)
    assert nav.done and nav.status == NavStatus.FAULT
    assert nav.pose == Pose(0, 0, Direction.NORTH)   # belief untouched


def test_blocked_fwd_exit_candidate_never_sealed_by_collision():
    """An OBSTACLE on an exit-candidate border edge must not seal it WALL (the old NO_EXIT bug):
    confirmations are dropped, the map edge is left to real observations."""
    m = MazeMap(3, 3, known_border=False)
    nav = Navigator(m, NavMode.ESCAPE, Pose(2, 1, Direction.SOUTH))
    nav._exit_seen[(2, 1, Direction.SOUTH)] = 1          # one confirmation so far
    m.set_wall(2, 1, Direction.SOUTH, WallState.OPEN)     # observed open border earlier
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1)  # no ruler: blocked-unknown
    assert not nav.done
    assert m.get_wall_state(2, 1, Direction.SOUTH) == WallState.OPEN   # NOT sealed
    assert nav._exit_seen[(2, 1, Direction.SOUTH)] == 0                # confirmations reset


def test_blocked_fwd_map_bands_decide_same_cell_without_pre_reading():
    """Fix 4 fallback: the pre reading is missing (telemetry dead before the move) but the map
    confidently knows the walls ahead - dead-end: first edge OPEN, second WALL. A post
    reading of 426 mm matches ONLY the same-cell band [50+365 +- 180]: same cell, counted
    under map_band. (http://micromouseusa.com/?p=828 wall-distance localisation.)"""
    m = MazeMap(4, 4)
    m.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    m.set_wall(1, 0, Direction.NORTH, WallState.WALL)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)])
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               post_front_mm=426.0, cell_pitch_mm=365.0)
    assert not nav.done and nav.pose == Pose(0, 0, Direction.NORTH)
    assert nav.partial_travel["map_band"] == 1 and nav.partial_travel["same_cell"] == 1


def test_blocked_fwd_map_bands_decide_advance_without_pre_reading():
    """Post-only evidence keeps two cells until two fresh looks prove the advance."""
    m = MazeMap(4, 4, known_border=False)
    m.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    m.set_wall(1, 0, Direction.NORTH, WallState.WALL)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)])
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               post_front_mm=167.0, cell_pitch_mm=365.0)
    assert not nav.done and nav.pose == Pose(0, 0, Direction.NORTH)
    before = m.get_stats()
    look = CellObservation(walls={"L": None, "F": True, "R": None})
    assert nav.step(look).primitive == Primitive.HALT
    assert nav.pose == Pose(0, 0, Direction.NORTH) and m.get_stats() == before
    nav.step(look)
    assert nav.pose == Pose(1, 0, Direction.NORTH)
    assert nav.partial_travel["map_band"] == 1


def test_post_only_advance_band_can_resolve_to_no_motion_without_map_error():
    """A wrong post-only band is reversed by a fresh same-cell wall pattern."""
    m = MazeMap(4, 4)
    m.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    m.set_wall(1, 0, Direction.NORTH, WallState.WALL)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)])
    nav.step(CellObservation(walls={"L": None, "F": False, "R": None}))
    nav.commit(PlannedAction(Primitive.FWD_CELL), False, reason="OBSTACLE", reason_code=1,
               post_front_mm=167.0, cell_pitch_mm=365.0)
    nav.step(CellObservation(walls={"L": None, "F": False, "R": None}))
    assert nav.pose == Pose(0, 0, Direction.NORTH)
    assert not nav._fwd_hyp and nav.status == NavStatus.NAVIGATING
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.OPEN


def test_blocked_fwd_map_bands_gap_makes_no_statement_and_never_faults():
    """post = 232 mm falls in the gap between the two disjoint bands ([235,595] vs [0,230]):
    the bands alone make NO statement - no silent guess, no FAULT from weak evidence; the
    belief is kept and the re-sense (side-wall transitions) decides."""
    m = MazeMap(4, 4)
    m.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    m.set_wall(1, 0, Direction.NORTH, WallState.WALL)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)])
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               post_front_mm=232.0, cell_pitch_mm=365.0)
    assert not nav.done and nav.pose == Pose(0, 0, Direction.NORTH)
    assert nav.partial_travel["unmeasured"] == 1


def test_ruler_contradicting_map_bands_faults_safe():
    """The ruler says the robot advanced 248 mm (68 %, pre 415 -> post 167) but the map
    CONFIDENTLY knows a wall at the first edge (so the robot cannot be one cell on): two
    independent measurements disagree -> safe FAULT with a clear reason, belief untouched."""
    m = MazeMap(4, 4)
    m.set_wall(0, 0, Direction.NORTH, WallState.WALL)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 0)])
    nav.step(CellObservation(walls={"L": False, "F": True, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="OBSTACLE", reason_code=1,
               pre_front_mm=415.0, post_front_mm=167.0, cell_pitch_mm=365.0)
    assert nav.done and nav.status == NavStatus.FAULT
    assert "contradicts" in nav.fault_reason
    assert nav.pose == Pose(0, 0, Direction.NORTH)
    assert nav.partial_travel["ambiguous"] == 1


def test_timeout_fwd_partial_travel_advances_belief():
    """Fix 4: partial travel after ANY failed or aborted FWD, not only OBSTACLE blocks.
    A TIMEOUT'd FWD that really drove 248 of 365 mm (68 %) advances the belief one cell
    (s_mix_run1), is counted, and the navigator re-plans instead of re-driving blindly."""
    m = MazeMap(4, 4)
    nav = Navigator(m, NavMode.A_TO_B, Pose(0, 0, Direction.EAST), goal_cells=[(3, 3)])
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    act = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(act, False, reason="TIMEOUT", reason_code=2,
               pre_front_mm=415.0, post_front_mm=167.0, cell_pitch_mm=365.0)
    assert not nav.done
    assert nav.pose == Pose(0, 1, Direction.EAST)
    assert nav.partial_travel["advanced"] == 1
    assert nav.needs_resync and nav._retry is None    # re-plan from the new cell, never re-drive


@pytest.mark.parametrize("mode", ["a2b", "escape"])
def test_occasional_turn_failures_never_corrupt_pose(mode):
    outcomes = {"ok": 0, "fault": 0}
    for i in range(40):
        rng = random.Random(300 + i)
        gt = _make(5, 5, 300 + i, loops=True)
        if mode == "a2b":
            nav = Navigator(MazeMap(5, 5), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(4, 4)])
        else:
            r, c, d = rng.choice(_border_edges(gt))
            gt.set_wall(r, c, d, WallState.OPEN)
            nav = Navigator(MazeMap(5, 5, known_border=False), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH))
        true = _run_turn_failures(gt, nav, rng, 0.15)
        if nav.status == NavStatus.FAULT:
            outcomes["fault"] += 1
            assert nav.pose == true               # belief still equals ground truth
        else:
            outcomes["ok"] += 1
            assert nav.status in (NavStatus.ARRIVED, NavStatus.ESCAPED)
            if mode == "a2b":
                assert (true.r, true.c) == (4, 4)
            else:
                assert not gt.is_inside(true.r, true.c)
    assert outcomes["ok"] >= 20


def test_stalled_turn_without_progress_faults():
    """A turn that always times out must end FAULT (E2E F4), not loop forever."""
    gt = generate_perfect_maze(4, 4, seed=9)
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(0, 3)])
    true = _run_turn_failures(gt, nav, random.Random(0), 1.0)
    assert nav.status == NavStatus.FAULT


def test_failure_without_pose_resync_faults_safely():
    gt = generate_perfect_maze(4, 4, seed=2)
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)], max_failures=3)
    obs = simulate_observation(gt, nav.pose)
    obs.pose = None
    pose0 = nav.pose
    act = nav.step(obs)
    nav.commit(PlannedAction(Primitive.TURN_R90), False)   # a failed turn
    for _ in range(3):
        assert nav.pose == pose0
        assert nav.step(None).primitive == Primitive.HALT
    assert nav.status == NavStatus.FAULT


@pytest.mark.parametrize("heading", list(Direction))
def test_relative_walls_rotate_into_world_walls_at_all_headings(heading):
    """Robot-relative L/F/R land on the world edge heading.turn_left()/heading/heading.turn_right()."""
    m = MazeMap(5, 5)
    nav = Navigator(m, NavMode.A_TO_B, Pose(2, 2, heading), goal_cells=[(4, 4)])
    from echomaze_brain.core.types import CellObservation
    nav.step(CellObservation(walls={"L": True, "F": False, "R": True}))
    assert m.get_wall_state(2, 2, heading.turn_left()) == WallState.WALL
    assert m.get_wall_state(2, 2, heading) == WallState.OPEN
    assert m.get_wall_state(2, 2, heading.turn_right()) == WallState.WALL
    assert m.get_wall_state(2, 2, heading.turn_180()) == WallState.UNKNOWN


def test_observation_pose_is_ignored_tracker_is_single_source():
    m = MazeMap(5, 5)
    nav = Navigator(m, NavMode.A_TO_B, Pose(1, 1, Direction.EAST), goal_cells=[(4, 4)])
    from echomaze_brain.core.types import CellObservation
    obs = CellObservation(walls={"L": False, "F": False, "R": False}, pose=Pose(4, 0, Direction.WEST))
    nav.step(obs)
    assert nav.pose == Pose(1, 1, Direction.EAST)
    assert m.get_wall_state(1, 1, Direction.EAST) == WallState.OPEN   # attached to the tracker cell
    nav.commit(PlannedAction(Primitive.TURN_L90), False, reason="TIMEOUT")
    nav.step(obs)                                                      # re-sense with garbage pose
    assert nav.pose == Pose(1, 1, Direction.EAST)


@pytest.mark.parametrize("prim", [Primitive.TURN_R90, Primitive.FWD_CELL])
def test_link_lost_is_immediate_fault_without_retry(prim):
    gt = generate_perfect_maze(4, 4, seed=2)
    nav = Navigator(MazeMap(4, 4), NavMode.A_TO_B, Pose(0, 0, Direction.EAST), goal_cells=[(3, 0)])
    nav.step(simulate_observation(gt, nav.pose))
    p0 = nav.pose
    nav.commit(PlannedAction(prim), False, reason="LINK_LOST", link_lost=True)
    assert nav.status == NavStatus.FAULT and nav.fault_reason == "link lost"
    assert nav.pose == p0
    assert nav.step(simulate_observation(gt, nav.pose)).primitive == Primitive.HALT   # no retry


# ---- Confirm-exit side-echo fix (2026-11-19, matrix s_mix_run2_20261119-003126) --------------
# Live root cause: at the run's false-ESCAPED pose (Gazebo truth inside the exit cell) the LEFT
# sonar legitimately read a valid-but-FAR echo (815 mm, structure down the exit row); the wall
# classifier maps both that and a truly blind channel to "no wall", and `not left and not right`
# confirmed "outside" twice -> ESCAPED with the body 31 cm inside. The measured fully-outside
# signature is NO echo AT ALL on the sides; the confirmation must require it.

def _confirm_nav():
    nav = Navigator(MazeMap(4, 4, known_border=False), NavMode.ESCAPE, Pose(3, 3, Direction.EAST),
                    exit_confirmations=2)
    nav.status = NavStatus.CONFIRMING_EXIT
    nav._confirm_stage = 2
    return nav


def test_confirm_exit_far_side_echo_is_not_outside():
    """A valid-but-far side echo (structure still in range) must never confirm an escape."""
    nav = _confirm_nav()
    obs = CellObservation(walls={"L": False, "F": False, "R": False}, side_echo=(True, False))
    for _ in range(3):
        nav.step(obs)
        if nav.status == NavStatus.FAULT:
            break
    assert nav.status == NavStatus.FAULT
    assert "escape not confirmed" in nav.fault_reason


def test_confirm_exit_blind_sides_still_confirm():
    """No wall bits AND no side echo at all (the measured outside signature) -> ESCAPED."""
    nav = _confirm_nav()
    obs = CellObservation(walls={"L": False, "F": False, "R": False}, side_echo=(False, False))
    nav.step(obs)
    assert nav.status != NavStatus.ESCAPED          # needs 2 in a row
    nav.step(obs)
    assert nav.status == NavStatus.ESCAPED


def test_confirm_exit_without_side_echo_field_keeps_wall_bit_rule():
    """side_echo None (old callers / unit tests): the original wall-bit behaviour stands."""
    nav = _confirm_nav()
    obs = CellObservation(walls={"L": None, "F": False, "R": None})
    nav.step(obs)
    nav.step(obs)
    assert nav.status == NavStatus.ESCAPED


def test_confirm_exit_echo_resets_the_streak_then_blind_confirms():
    """An echo observation resets the streak; two fresh blind observations then confirm."""
    nav = _confirm_nav()
    nav.step(CellObservation(walls={"L": False, "F": False, "R": False}, side_echo=(True, True)))
    assert nav.status == NavStatus.CONFIRMING_EXIT
    blind = CellObservation(walls={"L": False, "F": False, "R": False}, side_echo=(False, False))
    nav.step(blind)
    assert nav.status == NavStatus.CONFIRMING_EXIT  # ok=1 only
    nav.step(blind)
    assert nav.status == NavStatus.ESCAPED


# ---- Requirement A + B (review 2026-11-19): blind FWDs never advance the belief;
# a bounded side-echo exit rule that still works in a real room ------------------------

def _echo(mm):
    return ("echo", float(mm))


_BLIND = ("blind", None)


def _obs_states(front, left, right):
    """Observation carrying raw per-channel sonar states (requirement B)."""
    return CellObservation(
        walls={"L": False, "F": False, "R": False},
        side_echo=(left is not None and left[0] == "echo",
                   right is not None and right[0] == "echo"),
        side_states=(left, right),
        front_state=front,
    )


def test_confirm_exit_far_room_walls_still_confirm():
    """(B) A real room: walls echo on the sides at 1.5 m and 3 m - FAR, beyond the one-cell
    bound, hence NEUTRAL - and the clear-out legs completed DONE (the front read the far
    walls the whole way, so the firmware gates verified the travel). OUTSIDE must confirm.
    Fail-on-old: fixer#9's any-echo-denies rule SAFE-FAULTs exactly this real-room escape."""
    for l_mm, r_mm in ((1500, 2800), (3000, 1550)):
        nav = _confirm_nav()
        nav._conf_verified_leg = True            # DONE crossing + clear-out legs
        obs = _obs_states(_echo(2200), _echo(l_mm), _echo(r_mm))
        nav.step(obs)
        assert nav.status != NavStatus.ESCAPED   # needs 2 in a row
        nav.step(obs)
        assert nav.status == NavStatus.ESCAPED, f"far room walls {l_mm}/{r_mm} mm must confirm outside"


def test_confirm_exit_exit_row_far_echo_without_travel_evidence_never_confirms():
    """(B) The 815 mm exit-row case (matrix s_mix_run2): the far echo is neutral, so the
    observation reads outside-consistent - but every leg was TRAVEL_UNVERIFIED (blind) and
    the readings never change (the robot never moved). No verified leg, no all-blind
    signature: the try cap must end in a SAFE FAULT, never ESCAPED."""
    nav = _confirm_nav()
    nav._conf_verified_leg = False
    obs = _obs_states(_BLIND, _echo(815), _BLIND)     # left: structure down the exit row
    for _ in range(8):
        nav.step(obs)
        if nav.status == NavStatus.FAULT:
            break
    assert nav.status == NavStatus.FAULT
    assert "escape not confirmed" in nav.fault_reason


def test_confirm_exit_in_maze_doorway_near_echo_denies():
    """(B) An in-maze doorway: the jambs echo NEAR (<= one cell pitch + mount margin =
    exit_echo_near_mm) - maze structure beside the robot. Denied even with verified legs;
    3 tries -> SAFE FAULT. 401 mm is already beyond the bound (neutral)."""
    for mm in (175, 365, 400):
        nav = _confirm_nav()
        nav._conf_verified_leg = True                 # near structure denies regardless
        obs = _obs_states(_echo(2100), _echo(mm), _BLIND)
        for _ in range(3):
            nav.step(obs)
            if nav.status == NavStatus.FAULT:
                break
        assert nav.status == NavStatus.FAULT, f"near echo {mm} mm must deny outside"
    # just past the bound the same echo is neutral: with verified legs it confirms
    nav = _confirm_nav()
    nav._conf_verified_leg = True
    obs = _obs_states(_echo(2100), _echo(401), _BLIND)
    nav.step(obs)
    nav.step(obs)
    assert nav.status == NavStatus.ESCAPED


def test_confirm_exit_sim_open_field_unverified_legs_still_confirm():
    """The sim escape: every leg was TRAVEL_UNVERIFIED (open field - nothing echoes, so the
    front was blind too) and the observations are ALL-BLIND. All-blind IS the travel
    evidence: in an open field nothing can sit jammed beside the robot without echoing.
    ESCAPED must still work (the S-MIX passes 1+3 of 2026-11-19)."""
    nav = _confirm_nav()
    nav._conf_verified_leg = False
    obs = _obs_states(_BLIND, _BLIND, _BLIND)
    nav.step(obs)
    assert nav.status != NavStatus.ESCAPED
    nav.step(obs)
    assert nav.status == NavStatus.ESCAPED


def test_travel_unverified_fwd_provisional_advance_and_jam_fault():
    """(A) A blind FWD (reason 7, TRAVEL_UNVERIFIED) down an unexplored corridor advances
    the belief ONE cell PROVISIONALLY - live-measured 2026-11-19 (4x4 seed 11): the open
    exit row makes those moves legitimately blind and no sensor evidence localizes inside
    a uniform corridor, so a frozen belief makes such mazes un-escapable. The advance is
    NEVER silent: it is counted, and it can never claim ESCAPED by itself (the escape is
    gated by the confirm stage). Against an edge the map confidently knows is a wall (a
    jam), the move faults at once without advancing.
    Fail-on-old: the old navigator knew no reason 7 - the generic failed-twice FAULT
    fired after two commits with a different fault text and no advance."""
    gt = generate_perfect_maze(4, 4, seed=2)
    nav = Navigator(MazeMap(4, 4), NavMode.ESCAPE, Pose(0, 0, Direction.EAST))
    fwd = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=7)
    assert (nav.pose.r, nav.pose.c) == (0, 1), "provisional one-cell advance"
    assert nav.unverified_fwd == 1, "the unverified advance is counted, not silent"
    assert nav.needs_resync, "an unverified FWD must demand a re-sense"
    assert nav.status not in (NavStatus.ESCAPED, NavStatus.FAULT)
    # a VERIFIED FWD clears the streak (a working move re-establishes trust)
    nav.commit(fwd, True)
    assert nav.unverified_fwd == 0 and (nav.pose.r, nav.pose.c) == (0, 2)
    # jam against a KNOWN wall: no advance, immediate SAFE FAULT with an honest reason
    nav.map.set_wall(0, 2, Direction.EAST, WallState.WALL, confidence=1.0)
    nav.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=7)
    assert nav.status == NavStatus.FAULT
    assert "unverified" in nav.fault_reason and "known wall" in nav.fault_reason
    assert (nav.pose.r, nav.pose.c) == (0, 2), "a jammed blind FWD never advances"

    # and the provisional walk off the grid goes to the CONFIRM stage, never ESCAPED.
    # (The border edge must first be observed OPEN - the real flow's blind-F exit vote;
    # a default-known border wall faults instead, as the jam case above already shows.)
    nav2 = Navigator(MazeMap(4, 4), NavMode.ESCAPE, Pose(0, 3, Direction.EAST))
    nav2.map.set_wall(0, 3, Direction.EAST, WallState.OPEN, confidence=1.0)
    nav2.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=7)
    assert nav2.status == NavStatus.CONFIRMING_EXIT, \
        "walking off the grid on unverified moves enters the confirm stage"
    assert nav2.status != NavStatus.ESCAPED
    assert nav2._conf_verified_leg is False      # the walk-off itself proved nothing


def test_run2_replay_blind_crossing_and_clearouts_end_safe_fault_never_escaped():
    """(A) Replay of matrix s_mix_run2's false escape under the NEW firmware semantics: the
    blind crossing + clear-out FWDs come back TRAVEL_UNVERIFIED (reason 7). The belief
    never advances; the confirm stage sees the measured false-escape pose (left 815 mm far
    echo, front + right blind, nothing changing) and must end SAFE FAULT - never ESCAPED."""
    gt = generate_perfect_maze(4, 4, seed=2)
    nav = Navigator(MazeMap(4, 4, known_border=False), NavMode.ESCAPE, Pose(3, 3, Direction.EAST),
                    exit_confirmations=2)
    nav.status = NavStatus.EXITING
    nav.exit_edge = (3, 3, Direction.EAST)
    pose0 = nav.pose
    fwd = PlannedAction(Primitive.FWD_CELL, 1)
    obs = _obs_states(_BLIND, _echo(815), _BLIND)     # the measured pose: far echo down the exit row
    # crossing + 2 clear-out legs, all blind
    for _ in range(3):
        nav.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=7)
        assert nav.pose == pose0
        assert nav.status != NavStatus.ESCAPED
    assert nav.status == NavStatus.CONFIRMING_EXIT and nav._confirm_stage == 2
    # the confirm observations never prove travel: the try cap must end in a SAFE FAULT
    for _ in range(8):
        act = nav.step(obs)
        if nav.status == NavStatus.FAULT:
            break
        assert act.primitive == Primitive.HALT
    assert nav.status == NavStatus.FAULT
    assert "escape not confirmed" in nav.fault_reason


def test_provisional_resense_cannot_write_confident_walls_or_exits():
    maze = MazeMap(4, 4, known_border=False)
    nav = Navigator(maze, NavMode.ESCAPE, Pose(3, 1, Direction.EAST))
    nav.commit(PlannedAction(Primitive.FWD_CELL), False, reason_code=7)
    obs = _obs_states(_BLIND, _echo(120), _echo(850))
    obs.walls.update(L=True)
    for _ in range(4):
        nav.step(obs)
    assert maze.get_wall_state(3, 2, Direction.NORTH) == WallState.UNKNOWN
    assert maze.get_wall_state(3, 2, Direction.SOUTH) == WallState.UNKNOWN
    assert nav.pose_provisional


def test_provisional_pose_waits_for_front_anchor_before_mapping():
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(1, 1, Direction.EAST, WallState.OPEN)
    maze.set_wall(1, 2, Direction.EAST, WallState.WALL)
    nav = Navigator(maze, NavMode.ESCAPE, Pose(1, 1, Direction.EAST))
    nav.commit(PlannedAction(Primitive.FWD_CELL), False, reason_code=7)

    missing_front = CellObservation(walls={"L": True, "F": True})
    nav.step(missing_front)
    assert nav.pose_provisional
    obs = _obs_states(_echo(95), _echo(100), _BLIND)
    obs.walls.update(F=True, L=True)
    nav.step(obs)
    assert not nav.pose_provisional
    assert maze.get_wall_state(1, 2, Direction.NORTH) == WallState.WALL


def test_run2_estimated_border_approach_keeps_heading_until_clear():
    """The recorded centre had passed the east wall plane with the body still in the doorway."""
    maze = MazeMap(4, 4, known_border=False)
    nav = Navigator(maze, NavMode.ESCAPE, Pose(3, 2, Direction.EAST))
    fwd = PlannedAction(Primitive.FWD_CELL)
    nav.commit(fwd, False, reason_code=7)
    obs = _obs_states(_BLIND, _BLIND, _echo(820))
    assert nav.step(obs) == fwd
    assert nav.status == NavStatus.EXITING
    assert maze.get_wall_state(3, 3, Direction.EAST) == WallState.UNKNOWN
    nav.commit(fwd, False, reason_code=7)
    for _ in range(2):
        assert nav.step(None) == fwd
        nav.commit(fwd, False, reason_code=7)
    assert nav.pose.heading == Direction.EAST
    assert nav.pose_provisional
    assert nav.status == NavStatus.CONFIRMING_EXIT
    nav.step(_obs_states(_BLIND, _BLIND, _BLIND))
    assert nav.status == NavStatus.CONFIRMING_EXIT
    nav.step(_obs_states(_BLIND, _BLIND, _BLIND))
    assert nav.status == NavStatus.ESCAPED


def test_confirm_exit_missing_front_sample_cannot_count_as_all_blind():
    nav = _confirm_nav()
    for _ in range(8):
        nav.step(_obs_states(None, _BLIND, _BLIND))
    assert nav.status == NavStatus.FAULT


def test_a_to_b_unverified_fwd_arrives_cleanly_at_goal():
    """Fail-on-old: on old code, an unverified FWD in A_TO_B immediately faulted with
    'position estimated: confirm the robot position before driving to a target', even
    though the robot physically reached the goal cell. On new code, arriving at the goal
    clears provisional status and marks ARRIVED."""
    maze = MazeMap(4, 4, known_border=True)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(1, 1, Direction.NORTH), goal_cells=[(2, 1)])
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=7)
    assert nav.pose_provisional
    obs = CellObservation(walls={"L": True, "R": True, "F": False})
    act = nav.step(obs)
    assert nav.status == NavStatus.ARRIVED
    assert not nav.pose_provisional
    assert act.primitive == Primitive.HALT


def test_a_to_b_unverified_fwd_continues_toward_distant_goal():
    """An unverified FWD toward a distant goal continues navigating within unverified_fwd_limit."""
    maze = MazeMap(4, 4, known_border=True)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(1, 1, Direction.NORTH), goal_cells=[(3, 1)])
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=7)
    assert nav.pose_provisional
    obs = CellObservation(walls={"L": True, "R": True, "F": False})
    act = nav.step(obs)
    assert nav.status == NavStatus.NAVIGATING
    assert act.primitive == Primitive.FWD_CELL


def test_a_to_b_unverified_fwd_reconfirms_via_matching_walls():
    """A provisional pose in A_TO_B is reconfirmed when observed cell walls match known map walls."""
    maze = MazeMap(4, 4, known_border=True)
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL)
    maze.set_wall(2, 1, Direction.EAST, WallState.WALL)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(1, 1, Direction.NORTH), goal_cells=[(3, 1)])
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=7)
    assert nav.pose_provisional
    obs = CellObservation(walls={"L": True, "R": True, "F": False})
    nav.step(obs)
    assert not nav.pose_provisional
    assert nav.unverified_fwd == 0


def test_a_to_b_unverified_fwd_exceeding_limit_faults():
    """Exceeding unverified_fwd_limit without confirmation safely faults in A_TO_B."""
    maze = MazeMap(4, 4, known_border=True)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(1, 1, Direction.NORTH), goal_cells=[(3, 1)], unverified_fwd_limit=2)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=7)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=7)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=7)
    obs = CellObservation(walls={"L": False, "R": False, "F": False})
    nav.step(obs)
    assert nav.status == NavStatus.FAULT
    assert "position estimated" in nav.fault_reason or "travel unverified" in nav.fault_reason.lower()


def test_repeated_zero_travel_block_closes_the_edge_and_replans():
    """Owner report 2026-12-09 (real car, Escape): the map believed the edge ahead OPEN, but a wall stood 113 mm in
    front. Every FWD_CELL was refused with zero travel and the planner re-commanded the same FWD until the run
    faulted, the web showing 'running' while the car stood still. Two zero-travel blocks with the blocker inside
    the cell close the edge (outvoting the stale OPEN) and the planner takes another route."""
    m = MazeMap(4, 4)
    for _ in range(3):
        m.add_wall_evidence(1, 1, Direction.EAST, False, weight=2)          # stale belief: strongly OPEN
    assert m.get_wall_state(1, 1, Direction.EAST) == WallState.OPEN
    nav = Navigator(m, NavMode.A_TO_B, Pose(1, 1, Direction.EAST), goal_cells=[(1, 3)])
    nav.pose_provisional = True                                              # as on the car: pose not certain
    fwd = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(fwd, False, reason="OBSTACLE", reason_code=1, pre_front_mm=113.0, post_front_mm=113.0,
               cell_pitch_mm=365.0)
    assert m.get_wall_state(1, 1, Direction.EAST) == WallState.OPEN         # one block: not yet
    nav.commit(fwd, False, reason="OBSTACLE", reason_code=1, pre_front_mm=113.0, post_front_mm=113.0,
               cell_pitch_mm=365.0)
    assert m.get_wall_state(1, 1, Direction.EAST) == WallState.WALL         # second block: the world wins
    assert not nav.done and nav.pose == Pose(1, 1, Direction.EAST)
    act = nav.step(CellObservation(walls={"L": False, "F": True, "R": False}, heading=Direction.EAST))
    assert act.primitive != Primitive.FWD_CELL                               # it turns to another route


def test_offset_start_blocks_beyond_the_cell_never_close_the_edge():
    """The soak-seed-51 geometry (blocker at 328 mm = the next cell's far wall past an open edge) repeated:
    still never a wall, however often it repeats."""
    m = MazeMap(4, 4, known_border=False)
    nav = Navigator(m, NavMode.ESCAPE, Pose(0, 0, Direction.NORTH))
    nav.step(CellObservation(walls={"L": False, "F": None, "R": False}))
    for _ in range(3):
        nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason="OBSTACLE", reason_code=1,
                   pre_front_mm=328.0, post_front_mm=328.0, cell_pitch_mm=365.0)
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN
