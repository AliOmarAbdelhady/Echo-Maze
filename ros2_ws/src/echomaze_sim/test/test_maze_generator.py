#!/usr/bin/env python3
"""Unit tests for procedural maze generator (tools/gen_maze_world.py)."""

import json
import xml.etree.ElementTree as ET
from tools.gen_maze_world import MazeGenerator, DIRECTIONS


def test_perfect_maze_connectivity():
    """Verify DFS produces a single connected component where all cells are reachable."""
    rows, cols = 8, 8
    gen = MazeGenerator(rows=rows, cols=cols, seed=42, loop_fraction=0.0)
    gen.generate()

    # BFS from start_cell (0, 0)
    visited = set()
    queue = [(0, 0)]
    visited.add((0, 0))

    while queue:
        r, c = queue.pop(0)
        cell = gen.grid[r][c]

        if not cell.north and r + 1 < rows and (r + 1, c) not in visited:
            visited.add((r + 1, c))
            queue.append((r + 1, c))
        if not cell.south and r - 1 >= 0 and (r - 1, c) not in visited:
            visited.add((r - 1, c))
            queue.append((r - 1, c))
        if not cell.east and c + 1 < cols and (r, c + 1) not in visited:
            visited.add((r, c + 1))
            queue.append((r, c + 1))
        if not cell.west and c - 1 >= 0 and (r, c - 1) not in visited:
            visited.add((r, c - 1))
            queue.append((r, c - 1))

    # All 64 cells must be reachable
    assert len(visited) == rows * cols


def test_perfect_maze_edge_count():
    """In a perfect spanning tree on N cells, total open passages must equal N - 1."""
    rows, cols = 6, 6
    gen = MazeGenerator(rows=rows, cols=cols, seed=99, loop_fraction=0.0)
    gen.generate()

    # Count interior open passages (avoid double counting by checking North and East)
    open_edges = 0
    for r in range(rows):
        for c in range(cols):
            if r < rows - 1 and not gen.grid[r][c].north:
                open_edges += 1
            if c < cols - 1 and not gen.grid[r][c].east:
                open_edges += 1

    # In a spanning tree, edges == vertices - 1
    assert open_edges == (rows * cols) - 1


def test_loop_maze_adds_cycles():
    """When loop_fraction > 0, additional open passages are created beyond spanning tree."""
    rows, cols = 8, 8
    gen_perfect = MazeGenerator(rows=rows, cols=cols, seed=123, loop_fraction=0.0)
    gen_perfect.generate()

    gen_loop = MazeGenerator(rows=rows, cols=cols, seed=123, loop_fraction=0.20)
    gen_loop.generate()

    def count_open(gen):
        cnt = 0
        for r in range(rows):
            for c in range(cols):
                if r < rows - 1 and not gen.grid[r][c].north:
                    cnt += 1
                if c < cols - 1 and not gen.grid[r][c].east:
                    cnt += 1
        return cnt

    edges_perfect = count_open(gen_perfect)
    edges_loop = count_open(gen_loop)

    assert edges_perfect == (rows * cols) - 1
    assert edges_loop > edges_perfect


def test_wall_consistency_reciprocity():
    """Every internal passage must be reciprocally open in both neighboring cells."""
    rows, cols = 7, 7
    gen = MazeGenerator(rows=rows, cols=cols, seed=777, loop_fraction=0.15)
    gen.generate()

    for r in range(rows):
        for c in range(cols):
            # Check North / South reciprocity
            if r < rows - 1:
                assert gen.grid[r][c].north == gen.grid[r + 1][c].south
            # Check East / West reciprocity
            if c < cols - 1:
                assert gen.grid[r][c].east == gen.grid[r][c + 1].west


def test_start_cell_convention():
    """Per hardware/MAZE.md: start cell (0, 0) is enclosed on S, W, E, and open on N."""
    rows, cols = 8, 8
    gen = MazeGenerator(rows=rows, cols=cols, seed=42)
    gen.generate()

    start = gen.grid[0][0]
    assert start.south is True
    assert start.west is True
    assert start.east is True
    assert start.north is False  # Open North


def test_sdf_and_json_serialization():
    """Verify output XML and JSON metadata formatting."""
    gen = MazeGenerator(rows=4, cols=4, cell_size=0.35, wall_height=0.15, wall_thickness=0.015, seed=10)
    gen.generate()

    sdf_str = gen.to_sdf("test_world")
    root = ET.fromstring(sdf_str)
    assert root.tag == "sdf"
    world = root.find("world")
    assert world is not None
    assert world.get("name") == "test_world"

    # Check maze model exists in world
    maze_model = world.find("./model[@name='maze']")
    assert maze_model is not None

    # Check JSON structure
    d = gen.to_dict()
    assert d["metadata"]["rows"] == 4
    assert d["metadata"]["cols"] == 4
    assert d["metadata"]["cell_size"] == 0.35
    assert d["metadata"]["wall_height"] == 0.15
    assert len(d["cells"]) == 4
    assert len(d["cells"][0]) == 4


def test_exit_gap_in_outer_wall():
    """--exit opens exactly one outer-wall segment; default has none."""
    import pytest
    base = MazeGenerator(rows=8, cols=8, seed=42)
    base.generate()
    gen = MazeGenerator(rows=8, cols=8, seed=42, exit_opening=(7, 3, "N"))
    gen.generate()
    assert base.grid[7][3].north is True
    assert gen.grid[7][3].north is False
    assert gen.to_dict()["metadata"]["exit"] == (7, 3, "N")
    n_base = base.to_sdf().count("_north_")  # col+vis per wall
    n_gap = gen.to_sdf().count("_north_")
    assert n_gap == n_base - 2 and "north_3_col" not in gen.to_sdf()
    ET.fromstring(gen.to_sdf())
    for bad in [(3, 3, "N"), (0, 0, "W"), (9, 0, "S"), (0, 1, "X")]:
        with pytest.raises(ValueError):
            MazeGenerator(rows=8, cols=8, exit_opening=bad)


def test_sealed_maze_has_full_outer_wall():
    gen = MazeGenerator(rows=4, cols=4, seed=7)
    gen.generate()
    assert gen.to_dict()["metadata"]["exit"] is None
    open_sides = [(r, c, s) for r in range(4) for c in range(4)
                  for s, (dr, dc) in DIRECTIONS.items()
                  if not (0 <= r + dr < 4 and 0 <= c + dc < 4)
                  and not getattr(gen.grid[r][c], {"N": "north", "E": "east", "S": "south", "W": "west"}[s])]
    # only the start-cell convention (north opening) is interior, so none on the border
    assert open_sides == []
