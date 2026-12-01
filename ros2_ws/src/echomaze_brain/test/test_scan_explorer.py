"""Test SCAN coverage and decisions independently of ROS and firmware."""

from collections import deque
from random import Random

import pytest

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome
from echomaze_brain.core.types import CellObservation, Direction, Pose, Primitive, WallState


def test_rear_edges_keep_a_cell_in_the_frontier():
    maze = MazeMap(3, 4, known_border=False)
    pose = Pose(0, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (0, 0))
    # Flank sonars only propose; head-on inspection confirms edges
    look = CellObservation({"L": True, "F": True, "R": True})
    scan.observe(pose, look)
    scan.observe(pose, look)

    assert scan.progress()["frontier_count"] == 1
    assert scan.progress()["coverage_pct"] == 0.0
    assert scan.decide(pose).action.primitive == Primitive.TURN_L90
    assert scan.progress()["unreachable_cells"] is None

    # Inspect WEST head-on
    pose = pose.turn_left()
    scan.observe(pose, CellObservation({"F": True}))
    scan.observe(pose, CellObservation({"F": True}))

    # Inspect EAST head-on
    pose = pose.turn_180()
    scan.observe(pose, CellObservation({"F": True}))
    scan.observe(pose, CellObservation({"F": True}))

    # Inspect rear (SOUTH) head-on
    pose = Pose(0, 0, Direction.SOUTH)
    scan.observe(pose, CellObservation({"F": True}))
    assert scan.decide(pose).outcome == ScanOutcome.REOBSERVE
    scan.observe(pose, CellObservation({"F": True}))

    assert scan.decide(pose).outcome == ScanOutcome.COMPLETE
    assert scan.progress() == {
        "coverage_pct": 100.0, "frontier_count": 0, "reachable_cells": 1,
        "surveyed_cells": 1, "known_edges": 4, "wall_edges": 4,
        "unreachable_cells": 11, "unreachable_edges": 27,
    }
    assert maze.get_wall_state(2, 2, Direction.WEST) == WallState.UNKNOWN


def test_provisional_pose_cannot_create_edges():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))

    for _ in range(5):
        scan.observe(pose, CellObservation({"L": False, "F": True, "R": False}), trusted=False)

    assert scan.progress()["known_edges"] == 0
    assert scan.progress()["frontier_count"] == 1


def test_disputed_edge_remains_unknown_until_head_on_confirmation():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    scan.observe(pose, CellObservation({"R": False}))
    scan.observe(pose, CellObservation({"R": True}))

    for _ in range(5):
        scan.observe(pose, CellObservation({"R": True}))

    assert maze.get_wall_state(1, 1, Direction.EAST) == WallState.UNKNOWN
    head_on = pose.turn_right()
    scan.observe(head_on, CellObservation({"F": True}))
    assert maze.get_wall_state(1, 1, Direction.EAST) == WallState.UNKNOWN
    scan.observe(head_on, CellObservation({"F": True}))
    assert maze.get_wall_state(1, 1, Direction.EAST) == WallState.WALL


def test_border_missing_samples_are_unknown_and_fresh_open_requires_two_looks():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(0, 0, Direction.SOUTH)
    scan = ScanExplorer(maze, (0, 0))
    scan.observe(pose, CellObservation({"F": True}, front_state=("echo", 65.0)))

    for _ in range(3):
        scan.observe(pose, CellObservation({"F": None}))

    assert maze.get_wall_state(0, 0, Direction.SOUTH) == WallState.UNKNOWN
    echo = CellObservation({"F": False}, front_state=("echo", 900.0))
    scan.observe(pose, echo)
    assert maze.get_wall_state(0, 0, Direction.SOUTH) == WallState.UNKNOWN
    scan.observe(pose, echo)
    assert maze.get_wall_state(0, 0, Direction.SOUTH) == WallState.OPEN
    assert scan.exits() == [(0, 0, Direction.SOUTH)]
    assert scan.progress()["reachable_cells"] == 1


def test_missing_observations_exhaust_frontier_as_incomplete():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    for heading in Direction:
        for _ in range(6):
            scan.observe(Pose(1, 1, heading), CellObservation({"F": None}))

    decision = scan.decide(pose)
    assert decision.outcome == ScanOutcome.INCOMPLETE
    assert "unresolved" in decision.reason
    assert scan.progress()["frontier_count"] == 1
    assert scan.progress()["unreachable_cells"] is None
    scan.reset_retries()
    assert scan.decide(pose).outcome == ScanOutcome.REOBSERVE


def _truth(rows, cols, rng, loops):
    root = (rng.randrange(rows), rng.randrange(cols))
    adjacent = {root: set()}
    stack = [root]
    while stack:
        r, c = stack[-1]
        neighbors = [(r + dr, c + dc) for dr, dc in (d.delta for d in Direction)]
        targets = [
            cell for cell in neighbors
            if 0 <= cell[0] < rows and 0 <= cell[1] < cols and cell not in adjacent
        ]
        if not targets:
            stack.pop()
            continue
        cell = rng.choice(targets)
        adjacent[(r, c)].add(cell)
        adjacent[cell] = {(r, c)}
        stack.append(cell)
    if loops:
        for r, c in adjacent:
            for cell in ((r + 1, c), (r, c + 1)):
                if cell in adjacent and rng.random() < 0.35:
                    adjacent[(r, c)].add(cell)
                    adjacent[cell].add((r, c))
    return root, adjacent


@pytest.mark.parametrize("rows,cols,loops,heading", [
    (3, 3, False, Direction.NORTH),
    (4, 4, True, Direction.EAST),
    (5, 7, True, Direction.SOUTH),
    (8, 8, False, Direction.WEST),
    (3, 16, True, Direction.EAST),
    (16, 16, True, Direction.NORTH),
])
def test_exact_topology_from_three_sonar_views(rows, cols, loops, heading):
    root, truth = _truth(rows, cols, Random(31), loops)
    maze = MazeMap(rows, cols, known_border=False)
    scan = ScanExplorer(maze, root)
    pose = Pose(*root, heading)
    exit_cell = rows - 1, cols // 2
    turning = {
        Primitive.TURN_L90: Pose.turn_left,
        Primitive.TURN_R90: Pose.turn_right,
        Primitive.TURN_180: Pose.turn_180,
    }
    for _ in range(32 * rows * cols):
        r, c = pose.r, pose.c
        walls = {}
        for rel in ("L", "F", "R"):
            d = pose.heading.relative_to_absolute(rel)
            dr, dc = d.delta
            opening = ((r, c) == exit_cell and d == Direction.NORTH)
            walls[rel] = not (opening or (r + dr, c + dc) in truth[(r, c)])
        scan.observe(pose, CellObservation(walls))
        decision = scan.decide(pose)
        if decision.outcome == ScanOutcome.COMPLETE:
            break
        assert decision.outcome != ScanOutcome.INCOMPLETE, decision.reason
        if decision.outcome == ScanOutcome.REOBSERVE:
            continue
        action = decision.action
        if action.primitive == Primitive.FWD_CELL:
            assert action.count == 1
            assert maze.get_wall_state(r, c, pose.heading) == WallState.OPEN
            target = pose.forward()
            assert (target.r, target.c) in truth[(r, c)]
            pose = target
        else:
            pose = turning[action.primitive](pose)
    else:
        pytest.fail("scan did not complete in the graph simulation")

    graph_seen = {root}
    queue = deque([root])
    while queue:
        for target in truth[queue.popleft()] - graph_seen:
            graph_seen.add(target)
            queue.append(target)
    assert scan.progress()["reachable_cells"] == len(graph_seen)
    assert scan.progress()["coverage_pct"] == 100.0
    assert scan.progress()["frontier_count"] == 0
    assert scan.exits() == [(*exit_cell, Direction.NORTH)]
    for r, c in graph_seen:
        for d in Direction:
            dr, dc = d.delta
            is_open = (r + dr, c + dc) in truth[(r, c)] or ((r, c) == exit_cell and d == Direction.NORTH)
            assert maze.get_wall_state(r, c, d) == (WallState.OPEN if is_open else WallState.WALL)


def test_missing_interval_breaks_border_open_confirmation():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(0, 0, Direction.SOUTH)
    scan = ScanExplorer(maze, (0, 0))
    clear = CellObservation({"F": False}, front_state=("echo", 850.0))

    scan.observe(pose, clear)
    scan.observe(pose, CellObservation({"F": None}))
    scan.observe(pose, clear)

    assert scan.exits() == []
    scan.observe(pose, clear)
    assert scan.exits() == [(0, 0, Direction.SOUTH)]


def test_trusted_front_echo_then_fresh_blind_can_confirm_only_a_border():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(0, 0, Direction.SOUTH)
    scan = ScanExplorer(maze, (0, 0))
    blind = CellObservation({"F": None}, front_state=("blind", None))
    for _ in range(3):
        scan.observe(pose, blind)
    assert scan.exits() == []

    scan.observe(pose.turn_180(), CellObservation({"F": None}, front_state=("echo", 850.0)))
    for _ in range(3):
        scan.observe(pose, blind)
        scan.observe(pose.turn_180(), blind)

    # BLIND != CLEAR: blind readings must NEVER promote a border edge to OPEN/exit
    assert scan.exits() == []
    assert maze.get_wall_state(0, 0, Direction.SOUTH) == WallState.UNKNOWN
    # Under FIX 1 (Round 23), interior edge (0,0,N) resolves OPEN on >= 2 blind looks when pose_certain
    assert maze.get_wall_state(0, 0, Direction.NORTH) == WallState.OPEN

    # Perimeter OPEN only on valid far echo beyond threshold on 2 looks
    clear_exit = CellObservation({"F": False}, front_state=("echo", 850.0))
    scan.observe(pose, clear_exit)
    assert scan.exits() == []
    scan.observe(pose, clear_exit)
    assert scan.exits() == [(0, 0, Direction.SOUTH)]
    assert maze.get_wall_state(0, 0, Direction.SOUTH) == WallState.OPEN


@pytest.mark.parametrize("rear_mm,expected", [(52.0, (0, 1)), (410.0, (1, 1)),
                                               (233.0, None), (None, None), (800.0, None)])
def test_look_back_distinguishes_full_zero_and_partial_blind_travel(rear_mm, expected):
    from echomaze_brain.core.scan_explorer import reanchor_blind_step

    maze = MazeMap(3, 3, known_border=False)
    source = Pose(0, 1, Direction.NORTH)
    maze.set_wall(0, 1, Direction.SOUTH, WallState.WALL)
    maze.set_wall(0, 1, Direction.NORTH, WallState.OPEN)

    assert reanchor_blind_step(
        maze, source, rear_mm, pitch_mm=365.0, front_stop_mm=50.0, tolerance_mm=90.0,
    ) == expected


def test_look_back_requires_the_same_known_wall_from_both_hypotheses():
    from echomaze_brain.core.scan_explorer import reanchor_blind_step

    maze = MazeMap(3, 3, known_border=False)
    source = Pose(0, 1, Direction.NORTH)
    maze.set_wall(0, 1, Direction.SOUTH, WallState.WALL)
    assert reanchor_blind_step(
        maze, source, 52.0, pitch_mm=365.0, front_stop_mm=50.0, tolerance_mm=90.0,
    ) is None


def test_scan_rejects_known_border_map():
    """BUG-3 decision (R30b): the guard is a domain contract, not a crash. A pre-seeded perimeter is
    never UNKNOWN, so it is never a frontier and the scan could COMPLETE without observing the
    border - the exit gap would stay a pre-seeded, unverified WALL (a wrong edge). Scans must be
    given known_border=False (brain_node always constructs the scan map that way)."""
    maze = MazeMap(3, 3, known_border=True)
    with pytest.raises(ValueError, match="unknown perimeter"):
        ScanExplorer(maze, (0, 0))


def test_look_back_rejects_a_low_confidence_segment():
    from echomaze_brain.core.scan_explorer import reanchor_blind_step

    maze = MazeMap(3, 3, known_border=False)
    source = Pose(1, 1, Direction.NORTH)
    maze.set_wall(0, 1, Direction.SOUTH, WallState.WALL)
    maze.set_wall(0, 1, Direction.NORTH, WallState.OPEN, confidence=0.5)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN)

    assert reanchor_blind_step(
        maze, source, 776.0, pitch_mm=365.0, front_stop_mm=50.0, tolerance_mm=90.0,
    ) is None
