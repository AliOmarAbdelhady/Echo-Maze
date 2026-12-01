"""
echomaze_brain.core.exporters
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Exporters for ROS OccupancyGrid and web/mobile UI JSON contract formats.
Conforms strictly to tests/contract/schemas/map.json and maze_update.json.
"""

from __future__ import annotations
import math
from typing import Dict, Any, List, Optional
from .types import WallState, Direction
from .maze_map import MazeMap
from .explorer import Explorer


def export_occupancy_grid(
    maze_map: MazeMap,
    resolution: float = 0.05,
    cell_size_m: float = 0.20,
    wall_thickness_m: float = 0.02,
) -> Dict[str, Any]:
    """
    Renders MazeMap into a standard nav_msgs-compatible OccupancyGrid data structure.
    Values:
      -1 : Unknown
       0 : Free space
     100 : Wall / Occupied

    Matches tests/contract/schemas/map.json:
      {
        "width": int,
        "height": int,
        "resolution": float,
        "origin": {"x": float, "y": float, "theta": float},
        "stats": {"total_cells": int, "known_cells": int, "free_cells": int, "occupied_cells": int},
        "data": [int, ...]
      }
    """
    if resolution <= 0:
        raise ValueError(f"Resolution must be positive: {resolution}")

    cells_per_block = max(2, int(round(cell_size_m / resolution)))
    wall_cells = max(1, int(round(wall_thickness_m / resolution)))

    grid_h = maze_map.height * cells_per_block + wall_cells
    grid_w = maze_map.width * cells_per_block + wall_cells

    # Initialize 2D grid with 0 (free interior)
    grid = [[0 for _ in range(grid_w)] for _ in range(grid_h)]

    # Render Horizontal Walls (h_walls shape: height + 1, width)
    # h_walls[r][c] corresponds to y-strip at r * cells_per_block
    for r in range(maze_map.height + 1):
        y_start = r * cells_per_block
        y_end = min(grid_h, y_start + wall_cells)
        for c in range(maze_map.width):
            x_start = c * cells_per_block
            x_end = min(grid_w, x_start + cells_per_block + wall_cells)

            edge = maze_map._h_walls[r][c]
            val = 100 if edge.state == WallState.WALL else (0 if edge.state == WallState.OPEN else -1)

            for y in range(y_start, y_end):
                for x in range(x_start, x_end):
                    grid[y][x] = val

    # Render Vertical Walls (v_walls shape: height, width + 1)
    # v_walls[r][c] corresponds to x-strip at c * cells_per_block
    for r in range(maze_map.height):
        y_start = r * cells_per_block
        y_end = min(grid_h, y_start + cells_per_block + wall_cells)
        for c in range(maze_map.width + 1):
            x_start = c * cells_per_block
            x_end = min(grid_w, x_start + wall_cells)

            edge = maze_map._v_walls[r][c]
            val = 100 if edge.state == WallState.WALL else (0 if edge.state == WallState.OPEN else -1)

            for y in range(y_start, y_end):
                for x in range(x_start, x_end):
                    # Wall takes priority over free
                    if val == 100 or grid[y][x] != 100:
                        grid[y][x] = val

    # Flatten to 1D row-major array
    flat_data: List[int] = []
    free_cells = 0
    occupied_cells = 0
    unknown_cells = 0

    for y in range(grid_h):
        for x in range(grid_w):
            v = grid[y][x]
            flat_data.append(v)
            if v == 0:
                free_cells += 1
            elif v == 100:
                occupied_cells += 1
            else:
                unknown_cells += 1

    total_cells = len(flat_data)
    known_cells = free_cells + occupied_cells

    return {
        "width": grid_w,
        "height": grid_h,
        "resolution": resolution,
        "origin": {"x": 0.0, "y": 0.0, "theta": 0.0},
        "stats": {
            "total_cells": total_cells,
            "known_cells": known_cells,
            "free_cells": free_cells,
            "occupied_cells": occupied_cells,
        },
        "data": flat_data,
    }


def export_maze_state_update(
    explorer: Explorer,
    algorithm: str = "MICROMOUSE",
    cell_size_m: float = 0.20,
) -> Dict[str, Any]:
    """
    Renders the current exploration state into the UI MazeStateUpdate JSON schema:
    tests/contract/schemas/maze_update.json.
    """
    stats = explorer.map.get_stats()
    total_edges = stats["total_edges"]
    known_edges = stats["open_edges"] + stats["wall_edges"]
    explored_percent = (
        round((float(known_edges) / float(total_edges)) * 100.0, 2)
        if total_edges > 0
        else 0.0
    )

    planned_path_world: Optional[List[Dict[str, float]]] = None
    if explorer.best_known_path:
        planned_path_world = [
            {
                "x": round((c + 0.5) * cell_size_m, 3),
                "y": round((r + 0.5) * cell_size_m, 3),
            }
            for r, c in explorer.best_known_path
        ]

    return {
        "algorithm": algorithm,
        "state": explorer.status.value,
        "turns_count": explorer.turns_count,
        "net_turn_degrees": explorer.turns_count * 90,  # approximate or net
        "explored_percent": explored_percent,
        "planned_path": planned_path_world,
        "heatmap_max": float(len(explorer.best_known_path)) if explorer.best_known_path else None,
    }
