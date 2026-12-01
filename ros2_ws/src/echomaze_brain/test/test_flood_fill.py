import pytest
from echomaze_brain.core.types import Direction, WallState
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.flood_fill import flood_fill, find_shortest_path, INF


def test_flood_fill_simple():
    # 3x3 open grid
    m = MazeMap(3, 3)
    # Open all internal walls
    for r in range(3):
        for c in range(3):
            for d in (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST):
                dr, dc = d.delta
                if 0 <= r + dr < 3 and 0 <= c + dc < 3:
                    m.set_wall(r, c, d, WallState.OPEN, 1.0)

    # Goal at (2, 2)
    dist = flood_fill(m, {(2, 2)}, treat_unknown_as_open=False)
    assert dist[(2, 2)] == 0
    assert dist[(2, 1)] == 1
    assert dist[(1, 2)] == 1
    assert dist[(0, 0)] == 4  # Manhattan distance across 3x3 open grid

    path = find_shortest_path(m, (0, 0), {(2, 2)}, treat_unknown_as_open=False)
    assert path is not None
    assert len(path) == 5
    assert path[0] == (0, 0)
    assert path[-1] == (2, 2)


def test_flood_fill_with_barrier():
    m = MazeMap(3, 3)
    for r in range(3):
        for c in range(3):
            for d in (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST):
                dr, dc = d.delta
                if 0 <= r + dr < 3 and 0 <= c + dc < 3:
                    m.set_wall(r, c, d, WallState.OPEN, 1.0)

    # Block access between row 1 and row 2 across all columns except col 2
    m.set_wall(1, 0, Direction.NORTH, WallState.WALL, 1.0)
    m.set_wall(1, 1, Direction.NORTH, WallState.WALL, 1.0)

    dist = flood_fill(m, {(2, 0)}, treat_unknown_as_open=False)
    # Must detour through col 2
    path = find_shortest_path(m, (0, 0), {(2, 0)}, treat_unknown_as_open=False)
    assert path is not None
    # (0,0) -> (1,0) -> (1,1) -> (1,2) -> (2,2) -> (2,1) -> (2,0)
    assert (2, 2) in path
