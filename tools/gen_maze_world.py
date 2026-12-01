#!/usr/bin/env python3
"""
gen_maze_world.py - Procedural Maze Generator for EchoMaze Gazebo Simulation.

Generates realistic physical mazes adhering to hardware/MAZE.md:
- Cell size: 35cm wall-to-wall inner space
- Wall height: 15cm minimum
- Wall thickness: 1.5cm (0.015m)
- Configurable rows x cols (default 8x8)
- Seeded randomized depth-first search for perfect mazes (spanning tree)
- Configurable loop probability to create cycles
- Start cell convention at (0, 0)
- Goal convention at center 2x2 cluster or specified target
- Optional --exit ROW,COL,SIDE opens a gap in the outer wall (Escape mode)
- Outputs both Gazebo Harmonic SDF world and ground-truth JSON for oracle testing.

Usage:
    python3 tools/gen_maze_world.py --rows 8 --cols 8 --seed 42 --loops 0.15 \
            --out-sdf ros2_ws/src/echomaze_sim/worlds/maze_8x8.sdf \
            --out-json ros2_ws/src/echomaze_sim/worlds/maze_8x8.json
"""

from __future__ import annotations

import argparse
import json
import random
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple


# Direction vectors: North (+Y), East (+X), South (-Y), West (-X)
# (dr, dc) in grid coordinates where row 0 is South, row R-1 is North,
# col 0 is West, col C-1 is East.
DIRECTIONS = {
    "N": (1, 0),
    "E": (0, 1),
    "S": (-1, 0),
    "W": (0, -1),
}

OPPOSITE = {
    "N": "S",
    "E": "W",
    "S": "N",
    "W": "E",
}


@dataclass
class CellWalls:
    north: bool = True
    east: bool = True
    south: bool = True
    west: bool = True


@dataclass
class MazeMetadata:
    rows: int
    cols: int
    cell_size: float
    wall_height: float
    wall_thickness: float
    cell_pitch: float
    seed: int
    loop_fraction: float
    start_cell: Tuple[int, int]
    goal_cells: List[Tuple[int, int]]
    # Facing of the spawned robot: "N"/"E"/"S"/"W" (0/1/2/3 in brain terms).
    start_heading: str = "N"
    # Outer-wall opening for Escape mode: (row, col, side) or None.
    exit: Optional[Tuple[int, int, str]] = None


class MazeGenerator:
    """Generates perfect and loop mazes with geometric fidelity to hardware/MAZE.md."""

    def __init__(
        self,
        rows: int = 8,
        cols: int = 8,
        cell_size: float = 0.35,
        wall_height: float = 0.15,
        wall_thickness: float = 0.015,
        seed: Optional[int] = None,
        loop_fraction: float = 0.0,
        start_cell: Tuple[int, int] = (0, 0),
        goal_cells: Optional[List[Tuple[int, int]]] = None,
        exit_opening: Optional[Tuple[int, int, str]] = None,
        start_heading: str = "N",
        seal_start: bool = True,
    ):
        self.rows = rows
        self.cols = cols
        self.cell_size = cell_size
        self.wall_height = wall_height
        self.wall_thickness = wall_thickness
        self.cell_pitch = cell_size + wall_thickness
        self.seed = seed if seed is not None else random.randint(0, 1_000_000)
        self.loop_fraction = max(0.0, min(1.0, loop_fraction))
        self.start_cell = start_cell
        self.start_heading = start_heading.upper() if start_heading else "N"
        if self.start_heading not in DIRECTIONS:
            raise ValueError(f"start heading must be one of N/E/S/W, got {start_heading!r}")
        # seal_start: apply the MAZE.md start-cell convention (enclosed W/S/E,
        # open N). Default True = the historical behaviour. --no-seal-start
        # keeps the generated topology FAITHFUL (any-maze requirement,
        # 2026-11-18): a loop through the start cell survives, and the start
        # cell keeps its random walls.
        self.seal_start = seal_start
        self.rng = random.Random(self.seed)
        self.exit_opening = self._validate_exit(exit_opening)

        # Default goal: center 2x2 cluster
        if goal_cells is None:
            r_mid = rows // 2
            c_mid = cols // 2
            if rows >= 2 and cols >= 2:
                self.goal_cells = [
                    (r_mid - 1, c_mid - 1),
                    (r_mid - 1, c_mid),
                    (r_mid, c_mid - 1),
                    (r_mid, c_mid),
                ]
            else:
                self.goal_cells = [(rows - 1, cols - 1)]
        else:
            self.goal_cells = goal_cells

        # Initialize grid with all walls closed
        self.grid: List[List[CellWalls]] = [
            [CellWalls() for _ in range(cols)] for _ in range(rows)
        ]

    def _validate_exit(self, ex):
        """An exit must be an OUTER wall segment of a border cell."""
        if ex is None:
            return None
        r, c, side = ex
        side = side.upper()
        if side not in DIRECTIONS:
            raise ValueError(f"exit side must be one of N/E/S/W, got {side!r}")
        if not (0 <= r < self.rows and 0 <= c < self.cols):
            raise ValueError(f"exit cell ({r},{c}) is outside the {self.rows}x{self.cols} grid")
        dr, dc = DIRECTIONS[side]
        if (0 <= r + dr < self.rows) and (0 <= c + dc < self.cols):
            raise ValueError(f"exit ({r},{c},{side}) is not on the outer border")
        if self.seal_start and (r, c) == tuple(self.start_cell) and side != "N":
            raise ValueError("start cell is enclosed by convention; exit must not replace its W/E/S wall")
        return (r, c, side)

    def generate(self) -> None:
        """Run DFS backtracker to produce spanning tree, then add loops if requested."""
        visited: Set[Tuple[int, int]] = set()

        def in_bounds(r: int, c: int) -> bool:
            return 0 <= r < self.rows and 0 <= c < self.cols

        # 1. Depth-first search spanning tree
        stack = [self.start_cell]
        visited.add(self.start_cell)

        while stack:
            curr_r, curr_c = stack[-1]
            unvisited_neighbors = []

            for direction, (dr, dc) in DIRECTIONS.items():
                nr, nc = curr_r + dr, curr_c + dc
                if in_bounds(nr, nc) and (nr, nc) not in visited:
                    unvisited_neighbors.append((direction, nr, nc))

            if unvisited_neighbors:
                direction, nr, nc = self.rng.choice(unvisited_neighbors)
                # Knock down wall between current and neighbor
                self._remove_wall(curr_r, curr_c, direction)
                visited.add((nr, nc))
                stack.append((nr, nc))
            else:
                stack.pop()

        # 2. Add loops by knocking down remaining internal walls according to loop_fraction
        if self.loop_fraction > 0.0:
            internal_walls = []
            for r in range(self.rows):
                for c in range(self.cols):
                    # Check North internal wall
                    if r < self.rows - 1 and self.grid[r][c].north:
                        internal_walls.append((r, c, "N"))
                    # Check East internal wall
                    if c < self.cols - 1 and self.grid[r][c].east:
                        internal_walls.append((r, c, "E"))

            walls_to_remove = int(len(internal_walls) * self.loop_fraction)
            self.rng.shuffle(internal_walls)
            for i in range(min(walls_to_remove, len(internal_walls))):
                r, c, d = internal_walls[i]
                self._remove_wall(r, c, d)

        # 3. Enforce Start Cell convention per hardware/MAZE.md (default on):
        # the start cell is enclosed on West, South, East, and OPEN on North.
        # --no-seal-start keeps the random topology faithful (any-maze).
        if self.seal_start:
            sr, sc = self.start_cell
            self.grid[sr][sc].south = True
            self.grid[sr][sc].west = True
            self.grid[sr][sc].east = True
            # Open North if there's a row above
            if self.rows > 1:
                self._remove_wall(sr, sc, "N")

        # 4. Optional exit gap in the outer wall (Escape mode). _remove_wall
        # only clears the cell's own flag when the neighbour is outside the
        # grid, so to_sdf() simply omits that border wall segment.
        if self.exit_opening is not None:
            er, ec, eside = self.exit_opening
            self._remove_wall(er, ec, eside)

    def _remove_wall(self, r: int, c: int, direction: str) -> None:
        """Knock down wall in given direction and reciprocal wall in neighbor."""
        dr, dc = DIRECTIONS[direction]
        nr, nc = r + dr, c + dc

        if direction == "N":
            self.grid[r][c].north = False
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                self.grid[nr][nc].south = False
        elif direction == "E":
            self.grid[r][c].east = False
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                self.grid[nr][nc].west = False
        elif direction == "S":
            self.grid[r][c].south = False
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                self.grid[nr][nc].north = False
        elif direction == "W":
            self.grid[r][c].west = False
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                self.grid[nr][nc].east = False

    def get_cell_center(self, r: int, c: int) -> Tuple[float, float]:
        """Return world coordinates (x, y) for the center of cell (r, c)."""
        # x corresponds to columns (West to East)
        # y corresponds to rows (South to North)
        # Place origin (0, 0) at center of cell (0, 0)
        x = c * self.cell_pitch
        y = r * self.cell_pitch
        return (x, y)

    def to_dict(self) -> Dict:
        """Export maze data as a structured dictionary."""
        grid_data = []
        for r in range(self.rows):
            row_data = []
            for c in range(self.cols):
                w = self.grid[r][c]
                row_data.append({
                    "north": w.north,
                    "east": w.east,
                    "south": w.south,
                    "west": w.west,
                })
            grid_data.append(row_data)

        meta = MazeMetadata(
            rows=self.rows,
            cols=self.cols,
            cell_size=self.cell_size,
            wall_height=self.wall_height,
            wall_thickness=self.wall_thickness,
            cell_pitch=self.cell_pitch,
            seed=self.seed,
            loop_fraction=self.loop_fraction,
            start_cell=self.start_cell,
            goal_cells=self.goal_cells,
            start_heading=self.start_heading,
            exit=self.exit_opening,
        )

        return {
            "metadata": asdict(meta),
            "cells": grid_data,
        }

    def to_sdf(self, world_name: str = "echomaze_world") -> str:
        """Generate Gazebo Harmonic SDF world XML string."""
        half_pitch = self.cell_pitch / 2.0
        h_wall = self.wall_height
        t_wall = self.wall_thickness
        len_wall = self.cell_pitch

        cx = (self.cols - 1) * self.cell_pitch / 2.0
        cy = (self.rows - 1) * self.cell_pitch / 2.0
        max_span = max(self.rows, self.cols) * self.cell_pitch + 0.6
        cz = max(2.6, round(max_span * 1.35, 2))

        lines = [
            '<?xml version="1.0" ?>',
            '<sdf version="1.9">',
            f'  <world name="{world_name}">',
            '    <physics name="1ms" type="ignored">',
            '      <max_step_size>0.001</max_step_size>',
            '      <real_time_factor>1.0</real_time_factor>',
            '    </physics>',
            '',
            '    <!-- Top-Down Centred GUI Camera -->',
            '    <gui fullscreen="0">',
            '      <camera name="user_camera">',
            f'        <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 1.55 1.5708</pose>',
            '        <view_controller>orbit</view_controller>',
            '      </camera>',
            '      <plugin filename="MinimalScene" name="3D View">',
            '        <gz-gui>',
            '          <title>3D View</title>',
            '          <property type="bool" key="showTitleBar">false</property>',
            '          <property type="string" key="state">docked</property>',
            '        </gz-gui>',
            '        <engine>ogre2</engine>',
            '        <scene>scene</scene>',
            '        <ambient_light>0.5 0.5 0.5 1</ambient_light>',
            '        <background_color>0.8 0.8 0.8</background_color>',
            f'        <camera_pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 1.55 1.5708</camera_pose>',
            '      </plugin>',
            '      <plugin filename="GzSceneManager" name="Scene Manager">',
            '        <gz-gui>',
            '          <property key="resizable" type="bool">false</property>',
            '          <property key="width" type="double">5</property>',
            '          <property key="height" type="double">5</property>',
            '          <property key="state" type="string">floating</property>',
            '          <property key="showTitleBar" type="bool">false</property>',
            '        </gz-gui>',
            '      </plugin>',
            '      <plugin filename="InteractiveViewControl" name="Interactive view control">',
            '        <gz-gui>',
            '          <property key="resizable" type="bool">false</property>',
            '          <property key="width" type="double">5</property>',
            '          <property key="height" type="double">5</property>',
            '          <property key="state" type="string">floating</property>',
            '          <property key="showTitleBar" type="bool">false</property>',
            '        </gz-gui>',
            '      </plugin>',
            '    </gui>',
            '',
            '    <!-- World Systems Plugins -->',
            '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
            '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
            '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
            '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
            '      <render_engine>ogre2</render_engine>',
            '    </plugin>',
            '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
            '',
            '    <!-- Sunlight -->',
            '    <light type="directional" name="sun">',
            '      <cast_shadows>true</cast_shadows>',
            '      <pose>0 0 10 0 0 0</pose>',
            '      <diffuse>0.8 0.8 0.8 1</diffuse>',
            '      <specular>0.2 0.2 0.2 1</specular>',
            '      <direction>-0.5 0.1 -0.9</direction>',
            '    </light>',
            '',
            '    <!-- Ground Plane -->',
            '    <model name="ground_plane">',
            '      <static>true</static>',
            '      <link name="link">',
            '        <collision name="collision">',
            '          <geometry>',
            '            <plane><normal>0 0 1</normal><size>100 100</size></plane>',
            '          </geometry>',
            '        </collision>',
            '        <visual name="visual">',
            '          <geometry>',
            '            <plane><normal>0 0 1</normal><size>100 100</size></plane>',
            '          </geometry>',
            '          <material>',
            '            <ambient>0.8 0.8 0.8 1</ambient>',
            '            <diffuse>0.8 0.8 0.8 1</diffuse>',
            '          </material>',
            '        </visual>',
            '      </link>',
            '    </model>',
            '',
            '    <!-- Maze Walls Model Container -->',
            '    <model name="maze">',
            '      <static>true</static>',
            '      <link name="maze_walls_link">',
        ]

        wall_idx = 0

        # Helper to append a single box wall link segment
        def add_wall_box(x: float, y: float, size_x: float, size_y: float, name_suffix: str):
            nonlocal wall_idx
            z = h_wall / 2.0
            w_name = f"w_{wall_idx}_{name_suffix}"
            wall_idx += 1
            lines.append(f'        <collision name="{w_name}_col">')
            lines.append(f'          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>')
            lines.append('          <geometry>')
            lines.append(f'            <box><size>{size_x:.4f} {size_y:.4f} {h_wall:.4f}</size></box>')
            lines.append('          </geometry>')
            lines.append('        </collision>')
            lines.append(f'        <visual name="{w_name}_vis">')
            lines.append(f'          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>')
            lines.append('          <geometry>')
            lines.append(f'            <box><size>{size_x:.4f} {size_y:.4f} {h_wall:.4f}</size></box>')
            lines.append('          </geometry>')
            lines.append('          <material>')
            lines.append('            <ambient>0.7 0.7 0.7 1</ambient>')
            lines.append('            <diffuse>0.7 0.7 0.7 1</diffuse>')
            lines.append('          </material>')
            lines.append('        </visual>')

        # 1. Outer boundary walls
        # South outer wall
        for c in range(self.cols):
            if self.grid[0][c].south:
                cx, cy = self.get_cell_center(0, c)
                add_wall_box(cx, cy - half_pitch, len_wall, t_wall, f"south_{c}")

        # North outer wall
        for c in range(self.cols):
            if self.grid[self.rows - 1][c].north:
                cx, cy = self.get_cell_center(self.rows - 1, c)
                add_wall_box(cx, cy + half_pitch, len_wall, t_wall, f"north_{c}")

        # West outer wall
        for r in range(self.rows):
            if self.grid[r][0].west:
                cx, cy = self.get_cell_center(r, 0)
                add_wall_box(cx - half_pitch, cy, t_wall, len_wall, f"west_{r}")

        # East outer wall
        for r in range(self.rows):
            if self.grid[r][self.cols - 1].east:
                cx, cy = self.get_cell_center(r, self.cols - 1)
                add_wall_box(cx + half_pitch, cy, t_wall, len_wall, f"east_{r}")

        # 2. Interior walls
        for r in range(self.rows):
            for c in range(self.cols):
                cx, cy = self.get_cell_center(r, c)
                # North interior wall (between row r and r+1)
                if r < self.rows - 1 and self.grid[r][c].north:
                    add_wall_box(cx, cy + half_pitch, len_wall, t_wall, f"int_n_{r}_{c}")
                # East interior wall (between col c and c+1)
                if c < self.cols - 1 and self.grid[r][c].east:
                    add_wall_box(cx + half_pitch, cy, t_wall, len_wall, f"int_e_{r}_{c}")

        start_x, start_y = self.get_cell_center(*self.start_cell)
        # N=+Y (yaw pi/2), E=+X (0), S=-Y (-pi/2), W=-X (pi)
        _SPAWN_YAW = {"N": 1.57079632679, "E": 0.0, "S": -1.57079632679, "W": 3.14159265359}
        spawn_yaw = _SPAWN_YAW.get(self.start_heading, 1.57079632679)
        lines.extend([
            '      </link>',
            '    </model>',
            '',
            '    <!-- Spawn the robot at the configured start cell, facing north. -->',
            '    <include>',
            '      <uri>model://echomaze_robot</uri>',
            '      <name>echomaze_robot</name>',
            f'      <pose>{start_x:.4f} {start_y:.4f} 0.0500 0 0 {spawn_yaw:.11f}</pose>',
            '    </include>',
            '  </world>',
            '</sdf>',
            '',
        ])

        return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description="EchoMaze Procedural Maze World Generator")
    parser.add_argument("--rows", type=int, default=8, help="Number of cell rows (default: 8)")
    parser.add_argument("--cols", type=int, default=8, help="Number of cell columns (default: 8)")
    parser.add_argument("--cell-size", type=float, default=0.35, help="Cell inner width in meters (default: 0.35)")
    parser.add_argument("--wall-height", type=float, default=0.15, help="Wall height in meters (default: 0.15)")
    parser.add_argument("--wall-thickness", type=float, default=0.015, help="Wall thickness in meters (default: 0.015)")
    parser.add_argument("--seed", type=int, default=42, help="RNG seed for reproducibility (default: 42)")
    parser.add_argument("--loops", type=float, default=0.0, help="Loop fraction between 0.0 (perfect) and 1.0 (default: 0.0)")
    parser.add_argument("--start-cell", type=str, default="0,0", metavar="ROW,COL",
                        help="Spawn/start cell (default 0,0)")
    parser.add_argument("--start-heading", type=str, default="N", choices=["N", "E", "S", "W", "n", "e", "s", "w"],
                        help="Robot facing at spawn (default N)")
    parser.add_argument("--no-seal-start", action="store_true",
                        help="Do NOT rewrite the start cell to the MAZE.md convention (enclosed W/S/E, open N); "
                             "keep the generated topology faithful (any-maze mode)")
    parser.add_argument("--exit", type=str, default=None, metavar="ROW,COL,SIDE",
                        help="Open a gap in the OUTER wall at border cell ROW,COL on SIDE (N/E/S/W), e.g. 7,3,N (Escape mode)")
    parser.add_argument("--no-exit", action="store_true",
                        help="Sealed maze (no exit gap). This is already the default; the flag makes intent explicit for "
                             "'Escape with no exit' tests and is rejected together with --exit")
    parser.add_argument("--out-sdf", type=str, default="ros2_ws/src/echomaze_sim/worlds/maze_8x8.sdf", help="Output SDF file path")
    parser.add_argument("--out-json", type=str, default="ros2_ws/src/echomaze_sim/worlds/maze_8x8.json", help="Output JSON metadata path")

    args = parser.parse_args()

    exit_opening = None
    if args.no_exit and args.exit:
        parser.error("--no-exit and --exit are mutually exclusive")
    if args.exit:
        try:
            er, ec, es = args.exit.split(",")
            exit_opening = (int(er), int(ec), es.strip().upper())
        except ValueError:
            parser.error("--exit expects ROW,COL,SIDE, e.g. 7,3,N")

    try:
        sr, sc = (int(v) for v in args.start_cell.split(","))
        gen = MazeGenerator(
            rows=args.rows,
            cols=args.cols,
            cell_size=args.cell_size,
            wall_height=args.wall_height,
            wall_thickness=args.wall_thickness,
            seed=args.seed,
            loop_fraction=args.loops,
            start_cell=(sr, sc),
            exit_opening=exit_opening,
            start_heading=args.start_heading,
            seal_start=not args.no_seal_start,
        )
    except ValueError as exc:
        parser.error(str(exc))

    gen.generate()

    out_sdf = Path(args.out_sdf)
    out_json = Path(args.out_json)

    out_sdf.parent.mkdir(parents=True, exist_ok=True)
    out_json.parent.mkdir(parents=True, exist_ok=True)

    sdf_str = gen.to_sdf()
    with open(out_sdf, "w", encoding="utf-8") as f:
        f.write(sdf_str)

    json_dict = gen.to_dict()
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(json_dict, f, indent=2)

    print(f"[gen_maze_world] Generated {args.rows}x{args.cols} maze (seed={gen.seed}, loops={args.loops:.2f}):")
    if exit_opening:
        print(f"  -> exit gap: cell ({exit_opening[0]},{exit_opening[1]}) side {exit_opening[2]}")
    print(f"  -> SDF:  {out_sdf}")
    print(f"  -> JSON: {out_json}")


if __name__ == "__main__":
    main()
