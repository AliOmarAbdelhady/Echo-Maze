import pytest
from echomaze_brain.core.types import Direction, Primitive, Pose, GoalConfig
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.explorer import Explorer, ExplorationStatus
from echomaze_brain.core.maze_generator import create_blocked_maze, simulate_observation


def test_start_boxed_in():
    # 4x4 maze with start (0, 0) completely boxed in
    blocked_maze = create_blocked_maze(4, 4, block_start=True)
    goal = GoalConfig.center_2x2(4, 4)

    # Robot starts with blank map
    robot_map = MazeMap(4, 4)
    explorer = Explorer(robot_map, goal, start_pose=Pose(0, 0, Direction.NORTH))

    obs = simulate_observation(blocked_maze, explorer.pose)
    action = explorer.get_next_action(obs)

    # Robot must detect unreachable goal and halt cleanly
    assert action.primitive == Primitive.HALT
    assert explorer.status == ExplorationStatus.UNREACHABLE_GOAL


def test_unreachable_goal():
    blocked_maze = create_blocked_maze(4, 4, block_start=False)
    # Block all edges leading into goal
    goal = GoalConfig.single_cell(3, 3)
    blocked_maze.set_wall(3, 3, Direction.SOUTH, 2, 1.0)
    blocked_maze.set_wall(3, 3, Direction.WEST, 2, 1.0)

    robot_map = MazeMap(4, 4)
    explorer = Explorer(robot_map, goal, start_pose=Pose(0, 0, Direction.NORTH))

    for _ in range(50):
        obs = simulate_observation(blocked_maze, explorer.pose)
        action = explorer.get_next_action(obs)
        if action.primitive == Primitive.HALT:
            break

    assert explorer.status == ExplorationStatus.UNREACHABLE_GOAL
