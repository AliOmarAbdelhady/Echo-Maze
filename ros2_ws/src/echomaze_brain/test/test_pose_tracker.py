import pytest
from echomaze_brain.core.types import Direction, Pose, Primitive, CellObservation, WallState
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.pose_tracker import PoseTracker


def test_pose_tracker_movement():
    tracker = PoseTracker(Pose(0, 0, Direction.NORTH))
    assert tracker.r == 0
    assert tracker.c == 0
    assert tracker.heading == Direction.NORTH

    # Move forward 2 cells
    tracker.on_primitive_done(Primitive.FWD_CELL, 2)
    assert tracker.r == 2
    assert tracker.c == 0

    # Turn right (should be EAST)
    tracker.on_primitive_done(Primitive.TURN_R90)
    assert tracker.heading == Direction.EAST

    # Move forward 3 cells
    tracker.on_primitive_done(Primitive.FWD_CELL, 3)
    assert tracker.r == 2
    assert tracker.c == 3

    # Turn left (should be NORTH)
    tracker.on_primitive_done(Primitive.TURN_L90)
    assert tracker.heading == Direction.NORTH

    # Turn 180 (should be SOUTH)
    tracker.on_primitive_done(Primitive.TURN_180)
    assert tracker.heading == Direction.SOUTH


def test_pose_tracker_lost_on_boundary_contradiction():
    tracker = PoseTracker(Pose(0, 0, Direction.SOUTH))
    maze_map = MazeMap(4, 4)

    # South is an outer boundary. If sensor claims front is OPEN:
    obs = CellObservation(walls={"F": False})
    tracker.validate_observation(maze_map, obs)
    assert tracker.conflict_score >= 1.5

    # Second contradiction puts it over threshold 3.0
    tracker.validate_observation(maze_map, obs)
    assert tracker.is_lost is True
