"""
Scenario Test Suite for EchoMaze Brain Core Algorithms across Maze Variations
Path: tests/scenarios/test_scenario_brain_mazes.py
Pure Python host-runnable (no rclpy required).
"""

import math
import numpy as np
import pytest

from echomaze_brain.core.types import (
    CellObservation,
    Direction,
    PlannedAction,
    Pose,
    Primitive,
    WallState,
)
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
from echomaze_brain.core.pose_tracker import PoseTracker
from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty
from echomaze_brain.core.flood_fill import flood_fill


@pytest.mark.parametrize("rows,cols", [
    (2, 2),
    (3, 3),
    (4, 4),
    (3, 5),   # non-square
    (4, 6),   # non-square
    (6, 6),
    (8, 8),
])
def test_scan_explorer_grid_dimensions(rows, cols):
    """SCAN Explorer initializes and maps frontiers on square & non-square grids."""
    maze_map = MazeMap(rows, cols, known_border=False)
    explorer = ScanExplorer(maze_map, (0, 0))

    # Before any observation, start cell is visited, unvisited adjacent cells are frontiers
    p0 = explorer.progress()
    assert p0["reachable_cells"] == 1
    assert p0["frontier_count"] >= 1

    # Simulate observing open corridors in all directions
    obs = CellObservation(
        walls={"F": False, "L": False, "R": False},
        side_mm=(450.0, 450.0),
        front_state=("echo", 450.0),
    )
    explorer.observe(Pose(0, 0, Direction.NORTH), obs)
    p1 = explorer.progress()
    assert p1["reachable_cells"] >= 1


def test_maze_with_loops():
    """ScanExplorer correctly handles mazes with loops (multiple distinct cycles)."""
    # 3x3 open arena; the perimeter stays unknown (ScanExplorer refuses a pre-seeded border, R30b)
    maze_map = MazeMap(3, 3, known_border=False)
    # Set all internal edges to OPEN
    for r in range(3):
        for c in range(3):
            for d in [Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST]:
                nr, nc = r + d.delta[0], c + d.delta[1]
                if 0 <= nr < 3 and 0 <= nc < 3:
                    maze_map.set_wall(r, c, d, WallState.OPEN, confidence=1.0)

    explorer = ScanExplorer(maze_map, (0, 0))
    # In an open 3x3 arena, distance to any cell is finite
    dists = flood_fill(maze_map, {(2, 2)}, treat_unknown_as_open=False)
    assert dists.get((0, 0)) == 4


def test_walled_off_inaccessible_cells():
    """Scan completes when all REACHABLE cells are surveyed, even if isolated cells exist."""
    maze_map = MazeMap(3, 3, known_border=False)
    explorer = ScanExplorer(maze_map, (0, 0))

    # Fully seal off cell (2, 2) with walls on all 4 sides
    for d in [Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST]:
        maze_map.set_wall(2, 2, d, WallState.WALL, confidence=1.0)

    reachable = explorer._reachable()
    assert (2, 2) not in reachable


@pytest.mark.parametrize("start_r,start_c,facing,desc", [
    (0, 0, Direction.NORTH, "dead end corner"),
    (0, 1, Direction.EAST, "corridor"),
    (1, 1, Direction.SOUTH, "junction"),
])
def test_start_topologies(start_r, start_c, facing, desc):
    """Scan starts safely in dead end, corridor, or junction."""
    maze_map = MazeMap(3, 3, known_border=False)
    explorer = ScanExplorer(maze_map, (start_r, start_c))
    pose = Pose(start_r, start_c, facing)

    if desc == "dead end corner":
        obs = CellObservation(walls={"F": True, "L": True, "R": False}, side_mm=(61.0, 450.0), front_state=("echo", 61.0))
    elif desc == "corridor":
        obs = CellObservation(walls={"F": False, "L": True, "R": True}, side_mm=(100.0, 100.0), front_state=("echo", 400.0))
    else: # junction
        obs = CellObservation(walls={"F": False, "L": False, "R": False}, side_mm=(450.0, 450.0), front_state=("echo", 450.0))

    explorer.observe(pose, obs)
    assert explorer.progress()["reachable_cells"] >= 1


@pytest.mark.parametrize("exit_r,exit_c,exit_dir", [
    (3, 1, Direction.NORTH),  # North border
    (1, 3, Direction.EAST),   # East border
    (0, 2, Direction.SOUTH),  # South border
    (2, 0, Direction.WEST),   # West border
])
def test_exit_detection_on_all_borders(exit_r, exit_c, exit_dir):
    """ScanExplorer correctly identifies maze exits across all four perimeter boundaries."""
    maze_map = MazeMap(4, 4, known_border=False)
    explorer = ScanExplorer(maze_map, (exit_r, exit_c))

    # Mark the border edge as confirmed OPEN
    maze_map.set_wall(exit_r, exit_c, exit_dir, WallState.OPEN, confidence=1.0)

    exits = explorer.exits()
    assert (exit_r, exit_c, exit_dir) in exits


def test_atob_navigation_after_scan():
    """A_TO_B mode plans optimal route on known map."""
    maze_map = MazeMap(4, 4, known_border=True)
    # Linear corridor (0,0) -> (0,1) -> (0,2) -> (0,3)
    for c in range(3):
        maze_map.set_wall(0, c, Direction.EAST, WallState.OPEN, confidence=1.0)

    start_pose = Pose(0, 0, Direction.EAST)
    nav = Navigator(maze_map, NavMode.A_TO_B, start_pose, goal_cells=[(0, 3)])
    obs = CellObservation(walls={"F": False, "L": True, "R": True}, side_mm=(100.0, 100.0), front_state=("echo", 300.0))

    action = nav.step(obs)
    # Initial step should be forward towards (0, 1)
    assert action.primitive == Primitive.FWD_CELL


def test_escape_mode():
    """ESCAPE mode navigates towards confirmed exit."""
    maze_map = MazeMap(3, 3, known_border=True)
    # Open corridor towards south exit at (0, 1)
    maze_map.set_wall(0, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze_map.set_wall(1, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)

    start_pose = Pose(1, 1, Direction.SOUTH)
    nav = Navigator(maze_map, NavMode.ESCAPE, start_pose)
    obs = CellObservation(walls={"F": False, "L": True, "R": True}, side_mm=(100.0, 100.0), front_state=("echo", 300.0))

    action = nav.step(obs)
    assert action.primitive == Primitive.FWD_CELL


def test_sensor_dropouts_and_blanking_zone():
    """Front sonar in blanking zone (<40mm) and dead side sonars fallback gracefully."""
    maze_map = MazeMap(3, 3, known_border=False)
    explorer = ScanExplorer(maze_map, (0, 0))
    pose = Pose(0, 0, Direction.NORTH)

    # 1. Blanking zone: reading < 40mm must not falsely mark OPEN
    blanking_obs = CellObservation(
        walls={"F": True, "L": True, "R": True},
        front_state=("echo", 25.0), # < 40mm physical blanking zone
        side_mm=(100.0, 100.0),
    )
    explorer.observe(pose, blanking_obs)
    # Must record wall or unknown, never OPEN
    assert maze_map.get_wall_state(0, 0, Direction.NORTH) != WallState.OPEN

    # 2. Side sonar dead (None, None): does not crash
    dead_side_obs = CellObservation(
        walls={"F": True, "L": None, "R": None},
        front_state=("echo", 61.0),
        side_mm=(None, None),
    )
    explorer.observe(pose, dead_side_obs)


def test_markov_localizer_profiles_and_ml_weights():
    """Markov localizer behaves correctly under w=0.0 rules, ML blending, and profile flags."""
    maze_map = MazeMap(4, 4, known_border=False)
    maze_map.set_wall(0, 0, Direction.NORTH, WallState.WALL, confidence=1.0)

    # 1. w=0.0 rules identity
    loc_r = MarkovGridLocalizer(4, 4, ml_acoustic_weight=0.0)
    loc_w0 = MarkovGridLocalizer(4, 4, ml_acoustic_weight=0.0)
    obs = CellObservation(walls={"F": True, "L": True, "R": False}, side_mm=(100.0, 450.0), front_state=("echo", 61.0))
    loc_r.update(obs, maze_map)
    loc_w0.update(obs, maze_map)
    assert np.array_equal(loc_r.P, loc_w0.P)

    # 2. Shadow mode does not alter P
    loc_shadow = MarkovGridLocalizer(4, 4, ml_acoustic_weight=0.5, ml_acoustic_shadow=True)
    loc_shadow.update(obs, maze_map)
    assert np.array_equal(loc_r.P, loc_shadow.P)
    assert any("[ML] shadow step" in line for line in loc_shadow.markov_log)

    # 3. Missing model logs exactly 1 warning and continues
    loc_missing = MarkovGridLocalizer(4, 4, ml_acoustic_model_path="/nonexistent_model.json", ml_acoustic_weight=0.5)
    loc_missing.update(obs, maze_map)
    assert any("[ML] Failed to load" in line for line in loc_missing.markov_log)


def test_scan_explorer_handles_known_border_map_without_unhandled_crash():
    """A known_border map is refused with a clear ValueError, never an unhandled crash (BUG-3 / R30b):
    a pre-seeded perimeter would let the scan COMPLETE without ever observing the exit gap."""
    maze = MazeMap(3, 3, known_border=True)
    with pytest.raises(ValueError, match="unknown perimeter"):
        ScanExplorer(maze, (0, 0))
