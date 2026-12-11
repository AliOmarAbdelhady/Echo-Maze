"""Regression tests for certainty provenance and centered range classification."""
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.pose_uncertainty import centred_side_ranges
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome
from echomaze_brain.core.types import CellObservation, Direction, Pose, WallState


def test_uncertain_boundary_wall_requires_certain_looks():
    maze = MazeMap(1, 1, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    for d in (Direction.NORTH, Direction.EAST, Direction.SOUTH):
        pose = Pose(0, 0, d)
        scan.observe(pose, CellObservation({"F": True}))
        scan.observe(pose, CellObservation({"F": True}))
    closing = Pose(0, 0, Direction.WEST)
    wall = CellObservation({"F": True})
    scan.observe(closing, wall, pose_certain=False)
    scan.observe(closing, wall, pose_certain=False)
    assert scan.decide(closing).outcome != ScanOutcome.COMPLETE
    scan.observe(closing, wall, pose_certain=True)
    scan.observe(closing, wall, pose_certain=True)
    assert scan.decide(closing).outcome == ScanOutcome.COMPLETE


def _complete_two_by_two(known_border):
    maze = MazeMap(2, 2, known_border=known_border)
    scan = ScanExplorer(maze, (0, 0))
    # Verified traversals connect every cell; all perimeter edges are known walls.
    scan.record_traversal(0, 0, Direction.EAST)
    scan.record_traversal(0, 1, Direction.WEST)
    scan.record_traversal(1, 0, Direction.EAST)
    scan.record_traversal(1, 1, Direction.WEST)
    scan.record_traversal(0, 0, Direction.NORTH)
    scan.record_traversal(1, 0, Direction.SOUTH)
    scan.record_traversal(0, 1, Direction.NORTH)
    scan.record_traversal(1, 1, Direction.SOUTH)
    if not known_border:
        for r in range(2):
            for c in range(2):
                for d in maze.border_edges(r, c):
                    p = Pose(r, c, d)
                    scan.observe(p, CellObservation({"F": True}))
                    scan.observe(p, CellObservation({"F": True}))
    return scan.decide(Pose(0, 0, Direction.NORTH)).outcome


def test_full_scan_unknown_border_completes_after_survey():
    assert _complete_two_by_two(False) == ScanOutcome.COMPLETE


def test_map_aware_centered_side_ranges():
    assert centred_side_ranges(298, None, 100, left_wall=True) is False
    assert centred_side_ranges(100, 101, 100, left_wall=True, right_wall=True) is True
    assert centred_side_ranges(215, None, 100, left_wall=True) is False
    assert centred_side_ranges(None, 987, 100, left_wall=False, right_wall=False) is None


def test_unknown_side_near_echo_is_not_a_mismatch():
    # First visit: the map has no belief yet (None = UNKNOWN), so a centred near side wall is consistent,
    # while the same echo on a side the map holds OPEN is a contradiction.
    assert centred_side_ranges(100, None, 100, left_wall=None) is True
    assert centred_side_ranges(100, None, 100, left_wall=False) is False


def test_a2_cancelling_pivot_is_suppressed_without_new_edge_state():
    maze = MazeMap(2, 2, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    scan._note_visit(Direction.NORTH, (0, 0))
    scan._note_visit(Direction.EAST, (0, 0))  # TURN_R90
    scan._note_visit(Direction.WEST, (0, 0))   # TURN_180
    turn_back = scan._toward(Direction.WEST, Direction.EAST)  # TURN_180
    guarded = scan._guard_cancelling_pivot(turn_back, Direction.WEST)
    assert guarded.outcome == ScanOutcome.REOBSERVE
    assert "cancelling pivot suppressed" in guarded.reason


def test_cancelling_pivot_allowed_after_edge_state_changes():
    maze = MazeMap(2, 2, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    scan._note_visit(Direction.NORTH, (0, 0))
    scan._note_visit(Direction.EAST, (0, 0))
    scan._note_visit(Direction.WEST, (0, 0))
    scan.record_wall(0, 0, Direction.NORTH)
    turn_back = scan._toward(Direction.WEST, Direction.EAST)
    guarded = scan._guard_cancelling_pivot(turn_back, Direction.WEST)
    assert guarded.outcome == ScanOutcome.MOVE
    assert "cancelling pivot allowed" in guarded.reason


def test_last_deferred_look_finishes_with_the_edge_unknown_instead_of_aborting():
    maze = MazeMap(1, 1, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    for direction in (Direction.NORTH, Direction.SOUTH, Direction.WEST):
        scan.record_wall(0, 0, direction)
    scan._note_visit(Direction.EAST, (0, 0))
    scan._note_visit(Direction.WEST, (0, 0))

    decision = scan.decide(Pose(0, 0, Direction.WEST))

    assert decision.outcome == ScanOutcome.COMPLETE
    assert scan.partial_complete
    assert maze.get_wall_state(0, 0, Direction.EAST) == WallState.UNKNOWN
    assert "unresolved" in decision.reason


def test_uncertain_wall_is_relooked_once_then_incomplete_never_complete():
    maze = MazeMap(1, 1, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    for d in (Direction.NORTH, Direction.EAST, Direction.SOUTH):
        scan.observe(Pose(0, 0, d), CellObservation({"F": True}))
        scan.observe(Pose(0, 0, d), CellObservation({"F": True}))
    closing = Pose(0, 0, Direction.WEST)
    for _ in range(2):
        scan.observe(closing, CellObservation({"F": True}), pose_certain=False)
    first = scan.decide(closing)
    assert first.outcome != ScanOutcome.COMPLETE
    assert maze.get_wall_state(0, 0, Direction.WEST) == WallState.UNKNOWN   # demoted for a re-look
    for _ in range(2):
        scan.observe(closing, CellObservation({"F": True}), pose_certain=False)
    second = scan.decide(closing)
    # Uncertain-only evidence never promotes the edge (promotion needs >= 1 certain look), so it can never seal R.
    assert second.outcome != ScanOutcome.COMPLETE
    assert maze.get_wall_state(0, 0, Direction.WEST) == WallState.UNKNOWN


def test_uncertain_only_looks_never_promote_open():
    maze = MazeMap(2, 1, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    pose = Pose(0, 0, Direction.SOUTH)
    open_obs = CellObservation({"F": False}, front_state=("echo", 450.0))
    scan.observe(pose, open_obs, pose_certain=False)
    scan.observe(pose, open_obs, pose_certain=False)
    assert maze.get_wall_state(0, 0, Direction.SOUTH) == WallState.UNKNOWN
