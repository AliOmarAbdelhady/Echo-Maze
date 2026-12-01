"""
echomaze_brain.core.maze_generator
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Generates reproducible perfect and looped mazes for unit testing and simulation.
Includes ground-truth sensor observation simulator with noise injection.
"""

from __future__ import annotations
import random
from typing import Optional, List, Tuple
from .types import Direction, WallState, Pose, CellObservation
from .maze_map import MazeMap


def generate_perfect_maze(height: int, width: int, seed: Optional[int] = None) -> MazeMap:
    """
    Generate a perfect maze (spanning tree with no loops) using randomized DFS.
    Returns a MazeMap where all edges are either OPEN or WALL with confidence 1.0.
    """
    rng = random.Random(seed)
    maze = MazeMap(height, width)

    # Initially set all internal edges to WALL
    for r in range(1, height):
        for c in range(width):
            maze._h_walls[r][c].state = WallState.WALL
            maze._h_walls[r][c].confidence = 1.0
            maze._h_walls[r][c].wall_votes = 10

    for r in range(height):
        for c in range(1, width):
            maze._v_walls[r][c].state = WallState.WALL
            maze._v_walls[r][c].confidence = 1.0
            maze._v_walls[r][c].wall_votes = 10

    # Randomized DFS carving
    visited = [[False for _ in range(width)] for _ in range(height)]
    stack: List[Tuple[int, int]] = [(0, 0)]
    visited[0][0] = True

    while stack:
        cr, cc = stack[-1]
        neighbors = []
        for direction in (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST):
            dr, dc = direction.delta
            nr, nc = cr + dr, cc + dc
            if 0 <= nr < height and 0 <= nc < width and not visited[nr][nc]:
                neighbors.append((nr, nc, direction))

        if neighbors:
            nr, nc, direction = rng.choice(neighbors)
            # Carve passage between (cr, cc) and (nr, nc)
            maze.set_wall(cr, cc, direction, WallState.OPEN, confidence=1.0)
            visited[nr][nc] = True
            stack.append((nr, nc))
        else:
            stack.pop()

    return maze


def add_loops_to_maze(maze: MazeMap, loop_factor: float = 0.15, seed: Optional[int] = None) -> MazeMap:
    """
    Randomly open a fraction of internal walls to create loops/cycles.
    """
    rng = random.Random(seed)
    looped = maze.copy()

    # Potential internal horizontal walls to remove
    for r in range(1, looped.height):
        for c in range(looped.width):
            if looped._h_walls[r][c].state == WallState.WALL and rng.random() < loop_factor:
                looped._h_walls[r][c].state = WallState.OPEN
                looped._h_walls[r][c].open_votes = 10
                looped._h_walls[r][c].wall_votes = 0

    # Potential internal vertical walls to remove
    for r in range(looped.height):
        for c in range(1, looped.width):
            if looped._v_walls[r][c].state == WallState.WALL and rng.random() < loop_factor:
                looped._v_walls[r][c].state = WallState.OPEN
                looped._v_walls[r][c].open_votes = 10
                looped._v_walls[r][c].wall_votes = 0

    return looped


def create_blocked_maze(height: int, width: int, block_start: bool = True) -> MazeMap:
    """
    Create a maze where start cell (0, 0) or goal is completely walled off.
    """
    maze = generate_perfect_maze(height, width, seed=42)
    if block_start:
        # Close all 4 edges of cell (0, 0)
        for direction in (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST):
            maze.set_wall(0, 0, direction, WallState.WALL, confidence=1.0)
    return maze


def simulate_observation(
    ground_truth: MazeMap,
    pose: Pose,
    noise_flip_prob: float = 0.0,
    rng: Optional[random.Random] = None,
) -> CellObservation:
    """
    Simulate Left, Front, Right sensor readings from ground truth maze.
    Injects noise with probability noise_flip_prob.
    """
    if rng is None:
        rng = random.Random()

    walls_obs = {}
    for rel in ("L", "F", "R"):
        abs_dir = pose.heading.relative_to_absolute(rel)
        actual_state, _ = ground_truth.get_wall(pose.r, pose.c, abs_dir)
        is_wall = (actual_state == WallState.WALL)

        if noise_flip_prob > 0.0 and rng.random() < noise_flip_prob:
            is_wall = not is_wall

        walls_obs[rel] = is_wall

    return CellObservation(walls=walls_obs, pose=pose, confidence=1.0)
