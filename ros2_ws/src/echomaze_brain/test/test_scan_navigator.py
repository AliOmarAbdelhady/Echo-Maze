"""SCAN integration tests at the Navigator's primitive boundary."""

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import NavMode, Navigator, NavStatus, TRAVEL_UNVERIFIED_REASON
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState


def _navigator(**kwargs):
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(0, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (pose.r, pose.c))
    return Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True, **kwargs), scan


def test_scan_navigator_ends_naturally_after_four_walls_are_confirmed():
    navigator, scan = _navigator()
    # 1. Look North (look 1) -> HALT (reobserve)
    front = CellObservation({"L": True, "F": True, "R": True}, heading=Direction.NORTH)
    assert navigator.step(front).primitive == Primitive.HALT
    assert navigator.wants_reobserve

    # 2. Look North (look 2) -> North confirmed -> commands TURN_L90 to face West
    turn_w = navigator.step(front)
    assert turn_w.primitive == Primitive.TURN_L90
    navigator.commit(turn_w, True)

    # 3. Look West (head-on look 2 confirms West!) -> commands TURN_L90 to face South
    west = CellObservation({"F": True}, heading=Direction.WEST)
    turn_s = navigator.step(west)
    assert turn_s.primitive == Primitive.TURN_L90
    navigator.commit(turn_s, True)

    # 4. Look South (head-on look 1) -> HALT (reobserve)
    south = CellObservation({"F": True}, heading=Direction.SOUTH)
    assert navigator.step(south).primitive == Primitive.HALT
    assert navigator.wants_reobserve

    # 5. Look South (head-on look 2 confirms South!) -> commands TURN_L90 to face East
    turn_e = navigator.step(south)
    assert turn_e.primitive == Primitive.TURN_L90
    navigator.commit(turn_e, True)

    # 6. Look East (head-on look 2 confirms East!) -> All 4 walls confirmed!
    east = CellObservation({"F": True}, heading=Direction.EAST)
    done_action = navigator.step(east)
    assert done_action.primitive == Primitive.HALT
    assert navigator.status == NavStatus.SCAN_COMPLETE
    assert navigator.done and scan.progress()["coverage_pct"] == 100.0


def _first_scan_turn(navigator):
    north = CellObservation({"L": True, "F": True, "R": True}, heading=Direction.NORTH)
    assert navigator.step(north).primitive == Primitive.HALT
    turn = navigator.step(north)
    assert turn.primitive == Primitive.TURN_L90
    return north, turn


def test_failed_scan_turn_reobserves_absolute_heading_and_retries_once():
    """Regression: one turn timeout used to end SCAN_INCOMPLETE before consuming the gyro heading."""
    navigator, _ = _navigator()
    north, turn = _first_scan_turn(navigator)

    navigator.commit(turn, False, reason="TIMEOUT")

    assert navigator.status == NavStatus.NAVIGATING
    assert navigator.pose.heading == Direction.NORTH
    retry = navigator.step(north)
    assert retry == turn
    navigator.commit(retry, True)
    assert navigator.pose.heading == Direction.WEST


def test_failed_scan_turn_accepts_observed_completed_heading_without_repeating():
    """A lost DONE must not cause a second physical turn when the gyro says the first one completed."""
    navigator, _ = _navigator()
    _, turn = _first_scan_turn(navigator)
    navigator.commit(turn, False, reason="TIMEOUT")

    navigator.step(CellObservation({"F": True}, heading=Direction.WEST))

    assert navigator.status == NavStatus.NAVIGATING
    assert navigator.pose.heading == Direction.WEST
    assert navigator.scan._last_obs_pose == (0, 1, Direction.WEST)


def test_scan_turn_retry_is_bounded():
    navigator, _ = _navigator(scan_turn_retry_limit=1)
    north, turn = _first_scan_turn(navigator)
    navigator.commit(turn, False, reason="TIMEOUT")
    assert navigator.step(north) == turn

    navigator.commit(turn, False, reason="TIMEOUT")

    assert navigator.status == NavStatus.SCAN_INCOMPLETE
    assert navigator.pose_provisional
    assert "failed 2 times" in navigator.fault_reason


def test_scan_default_tolerates_three_failed_turns_but_stops_after_four():
    """Transient turn timeouts must not terminate SCAN when the gyro proves no turn occurred."""
    navigator, _ = _navigator()
    north, turn = _first_scan_turn(navigator)

    for _ in range(3):
        navigator.commit(turn, False, reason="TIMEOUT")
        assert navigator.status == NavStatus.NAVIGATING
        assert navigator.step(north) == turn

    navigator.commit(turn, False, reason="TIMEOUT")
    assert navigator.status == NavStatus.SCAN_INCOMPLETE
    assert "failed 4 times" in navigator.fault_reason


def test_successful_scan_forward_outside_grid_ends_honestly_without_raising():
    maze = MazeMap(1, 1, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    navigator = Navigator(maze, NavMode.SCAN, Pose(0, 0, Direction.NORTH), scan=scan)

    navigator.commit(PlannedAction(Primitive.FWD_CELL), True)

    assert navigator.status == NavStatus.SCAN_INCOMPLETE
    assert navigator.fault_reason == "scan move left the configured maze bounds"
    assert not scan.record_provisional_traversal(-1, 0, Direction.NORTH)


def test_unverified_forward_without_unique_rear_anchor_stays_incomplete():
    navigator, scan = _navigator()
    origin = navigator.pose
    scan.map.set_wall(0, 1, Direction.NORTH, WallState.OPEN)
    action = PlannedAction(Primitive.FWD_CELL, 1)
    navigator.commit(action, False, reason_code=TRAVEL_UNVERIFIED_REASON)
    assert navigator.pose_provisional

    primitive = navigator.step(CellObservation({"F": False}, heading=Direction.NORTH))
    if primitive.primitive == Primitive.TURN_180:
        navigator.commit(primitive, True)
        for _ in range(7):
            navigator.step(CellObservation({"F": True}, heading=Direction.SOUTH, front_state=("echo", 65.0)))
    assert navigator.status == NavStatus.SCAN_INCOMPLETE
    assert navigator.fault_reason
    assert not scan.complete
    assert scan.map.get_wall_state(origin.r, origin.c, Direction.SOUTH) == WallState.UNKNOWN


def test_failed_scan_forward_uses_equal_front_ranges_before_markov_recovery():
    """A failed no-motion move with a usable physical ruler stays at a certain pose."""
    navigator, scan = _navigator()
    origin = navigator.pose
    scan.map.set_wall(origin.r, origin.c, origin.heading, WallState.OPEN)

    navigator.commit(
        PlannedAction(Primitive.FWD_CELL),
        False,
        reason="TIMEOUT",
        pre_front_mm=440.0,
        post_front_mm=440.0,
        cell_pitch_mm=365.0,
    )

    assert navigator.pose == origin
    assert navigator.status == NavStatus.NAVIGATING
    assert navigator.pose_certain and not navigator.pose_provisional
    assert navigator._blind_scan_source is None
    assert navigator._markov_localizer is None
    assert navigator.needs_resync
