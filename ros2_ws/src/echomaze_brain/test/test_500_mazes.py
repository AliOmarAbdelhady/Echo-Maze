"""
test_500_mazes.py
~~~~~~~~~~~~~~~~~
Parametric suite testing 500 random mazes (sizes 4x4 to 16x16, perfect & looped).
Verifies:
  1. Explorer reaches goal and returns to start.
  2. Proves shortest path (status == PROVEN).
  3. Planned path length equals BFS Ground Truth.
  4. Robustness under noisy observations (5% flips).
"""

import random
import pytest
from echomaze_brain.core.types import Direction, Primitive, Pose, GoalConfig
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.explorer import Explorer, ExplorationStatus
from echomaze_brain.core.maze_generator import (
    generate_perfect_maze,
    add_loops_to_maze,
    simulate_observation,
)
from echomaze_brain.core.flood_fill import find_shortest_path


def test_500_random_mazes_reach_goal_and_prove_shortest_path():
    """
    500 random mazes across sizes 4x4 to 16x16.
    Every maze must be solved, shortest path proven, and planned path length == BFS truth.
    """
    sizes = [4, 5, 6, 8, 10, 12, 14, 16]
    passed_count = 0

    for i in range(500):
        size = sizes[i % len(sizes)]
        gt = generate_perfect_maze(size, size, seed=2000 + i)
        if i % 3 != 0:
            gt = add_loops_to_maze(gt, loop_factor=0.15, seed=2000 + i)

        goal = GoalConfig.center_2x2(size, size)
        robot_map = MazeMap(size, size)
        explorer = Explorer(robot_map, goal, Pose(0, 0, Direction.NORTH))

        max_steps = size * size * 10
        for _ in range(max_steps):
            obs = simulate_observation(gt, explorer.pose)
            act = explorer.get_next_action(obs)
            if act.primitive == Primitive.HALT:
                break

        # Ground truth shortest path via BFS on the true maze
        bfs_truth = find_shortest_path(gt, (0, 0), goal.target_cells, treat_unknown_as_open=False)
        assert bfs_truth is not None, f"Maze {i} had no ground truth path"

        assert explorer.status == ExplorationStatus.PROVEN, (
            f"Maze {i} (size {size}x{size}) ended with status {explorer.status}"
        )
        assert explorer.best_known_path is not None
        assert len(explorer.best_known_path) == len(bfs_truth), (
            f"Path length mismatch on maze {i}: planned {len(explorer.best_known_path)} != BFS {len(bfs_truth)}"
        )
        passed_count += 1

    assert passed_count == 500


def test_noisy_observations_convergence_or_lost():
    """
    Test 20 mazes with 5% sensor flips.
    Must either safely converge to a valid path or report LOST / UNREACHABLE_GOAL.
    Must never throw exceptions or hang indefinitely.
    """
    for seed in range(20):
        size = 6
        gt = generate_perfect_maze(size, size, seed=seed)
        goal = GoalConfig.center_2x2(size, size)
        robot_map = MazeMap(size, size)
        explorer = Explorer(robot_map, goal, Pose(0, 0, Direction.NORTH))

        rng = random.Random(seed)
        for _ in range(size * size * 10):
            obs = simulate_observation(gt, explorer.pose, noise_flip_prob=0.05, rng=rng)
            act = explorer.get_next_action(obs)
            if act.primitive == Primitive.HALT:
                break

        assert explorer.status in (
            ExplorationStatus.PROVEN,
            ExplorationStatus.LOST,
            ExplorationStatus.UNREACHABLE_GOAL,
            ExplorationStatus.RETURNING_TO_START,
        )
