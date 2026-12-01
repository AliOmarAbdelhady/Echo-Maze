"""
echomaze_brain
~~~~~~~~~~~~~~
Autonomous maze solving, flood-fill exploration, and path planning library for EchoMaze.
"""

from .core.types import Direction, WallState, Primitive, Pose, GoalConfig, CellObservation
from .core.maze_map import MazeMap
from .core.pose_tracker import PoseTracker
from .core.flood_fill import flood_fill, find_shortest_path
from .core.explorer import Explorer, ExplorationStatus
from .core.planner import plan_primitives
from .core.exporters import export_occupancy_grid, export_maze_state_update
from .core.maze_generator import generate_perfect_maze, add_loops_to_maze

__all__ = [
    "Direction",
    "WallState",
    "Primitive",
    "Pose",
    "GoalConfig",
    "CellObservation",
    "MazeMap",
    "PoseTracker",
    "flood_fill",
    "find_shortest_path",
    "Explorer",
    "ExplorationStatus",
    "plan_primitives",
    "export_occupancy_grid",
    "export_maze_state_update",
    "generate_perfect_maze",
    "add_loops_to_maze",
]
