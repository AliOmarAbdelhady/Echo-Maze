import pytest
from echomaze_brain.core.types import Direction, WallState, Pose, CellObservation
from echomaze_brain.core.maze_map import MazeMap


def test_maze_map_initialization():
    m = MazeMap(4, 4)
    assert m.height == 4
    assert m.width == 4

    # Boundaries must be WALL with 1.0 confidence
    assert m.get_wall_state(0, 0, Direction.SOUTH) == WallState.WALL
    assert m.get_wall_state(0, 0, Direction.WEST) == WallState.WALL
    assert m.get_wall_state(3, 3, Direction.NORTH) == WallState.WALL
    assert m.get_wall_state(3, 3, Direction.EAST) == WallState.WALL

    # Internal walls must be UNKNOWN initially
    assert m.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN
    assert m.get_wall_state(0, 0, Direction.EAST) == WallState.UNKNOWN


def test_consistent_shared_edges():
    m = MazeMap(4, 4)
    # Setting North wall of (1, 2) must set South wall of (2, 2)
    m.set_wall(1, 2, Direction.NORTH, WallState.WALL, confidence=0.9)
    assert m.get_wall_state(2, 2, Direction.SOUTH) == WallState.WALL
    state, conf = m.get_wall(2, 2, Direction.SOUTH)
    assert state == WallState.WALL
    assert conf == 0.9

    # Setting East wall of (0, 1) must set West wall of (0, 2)
    m.set_wall(0, 1, Direction.EAST, WallState.OPEN, confidence=0.85)
    assert m.get_wall_state(0, 2, Direction.WEST) == WallState.OPEN


def test_update_from_cell_obs_and_majority_vote():
    m = MazeMap(4, 4)
    pose = Pose(1, 1, Direction.NORTH)

    # Observe Left is wall (West), Front is open (North), Right is wall (East)
    obs1 = CellObservation(walls={"L": True, "F": False, "R": True})
    res1 = m.update_from_observation(pose, obs1)
    assert m.get_wall_state(1, 1, Direction.WEST) == WallState.WALL
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN
    assert m.get_wall_state(1, 1, Direction.EAST) == WallState.WALL

    # Conflicting observation on North wall (says wall once)
    obs2 = CellObservation(walls={"F": True})
    m.update_from_observation(pose, obs2)
    # 2 open votes vs 2 wall votes -> tie -> UNKNOWN
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN

    # Another open vote
    obs3 = CellObservation(walls={"F": False})
    m.update_from_observation(pose, obs3)
    # 4 open votes vs 2 wall votes -> OPEN
    assert m.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN
