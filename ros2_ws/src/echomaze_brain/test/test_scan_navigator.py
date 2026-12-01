"""SCAN integration tests at the Navigator's primitive boundary."""

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import NavMode, Navigator, NavStatus, TRAVEL_UNVERIFIED_REASON
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState


def _navigator():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(0, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (pose.r, pose.c))
    return Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True), scan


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
