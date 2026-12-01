"""L2b semantic maze parts (core/maze_parts.py): rules only, UNKNOWN stays UNKNOWN.

The mazes are hand-built ASCII sketches, north on top, four columns per cell:

    +---+   +...+      wall line:  "---" wall, "   " open, "..." unknown
    |   .        |     cell line:  "|" wall,  " " open,  "." unknown
    +---+---+---+

The label grid uses one letter per cell: D dead end, | straight corridor, L corner,
T junction3, + junction4, O room, ? frontier, X isolated, blank unknown.
"""

import ast
import inspect
import json
import sys

import pytest

from echomaze_brain.core.exporters import export_occupancy_grid
from echomaze_brain.core.maze_generator import add_loops_to_maze, generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.maze_parts import (
    PART_CORNER,
    PART_CORRIDOR,
    PART_DEAD_END,
    PART_FRONTIER,
    PART_ISOLATED,
    PART_JUNCTION3,
    PART_JUNCTION4,
    PART_ROOM,
    PART_UNKNOWN,
    describe,
    label_parts,
    maze_map_from_occupancy,
    part_at,
    render_ascii,
)
from echomaze_brain.core.types import Direction, Pose, WallState

_ALL_DIRECTIONS = (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST)
_H = {"---": WallState.WALL, "   ": WallState.OPEN, "...": WallState.UNKNOWN}
_V = {"|": WallState.WALL, " ": WallState.OPEN, ".": WallState.UNKNOWN}

CORRIDOR_1X4 = """
+---+---+---+---+
|               |
+---+---+---+---+
"""


CORNER_WITH_SEALED_CELL = """
+---+---+
|   |   |
+---+   +
|       |
+---+---+
"""


T_JUNCTION = """
+---+---+---+
|           |
+---+   +---+
|   |   |   |
+---+---+---+
"""


CROSSROAD = """
+---+---+---+
|   |   |   |
+---+   +---+
|           |
+---+   +---+
|   |   |   |
+---+---+---+
"""


OPEN_ROOM = """
+---+---+
|       |
+   +   +
|       |
+---+---+
"""


ROOM_WITH_UNKNOWN_EDGE = """
+...+---+
|       |
+   +   +
|       |
+---+---+
"""


CORRIDOR_WITH_EXIT = """
+---+---+---+
.            
+---+---+---+
"""


RING = """
+---+---+---+
|           |
+   +---+   +
|   |   |   |
+   +---+   +
|           |
+---+---+---+
"""


ROOM_2X3 = """
+---+---+---+
|           |
+   +   +   +
|           |
+---+---+---+
"""


CHAIN_BROKEN_BY_FRONTIER = """
+---+---+---+---+---+
|                   |
+---+---+...+---+---+
"""


RING_WITH_INNER_CORRIDOR = """
+---+---+---+---+---+
|                   |
+   +---+---+---+   +
|   |           |   |
+   +---+---+---+   +
|                   |
+---+---+---+---+---+
"""


PERFECT_4X4 = """
+---+---+---+---+
|               |
+   +---+---+---+
|       |       |
+   +---+   +   +
|           |   |
+   +   +---+---+
|   |           |
+---+---+---+---+
"""


SPLIT_CORRIDOR = """
+---+---+---+---+
|       |       |
+---+---+---+---+
"""


RING_WITH_TAIL = """
+---+---+---+---+
|           |   |
+   +---+   +---+
|   |   |       |
+   +---+   +---+
|           |   |
+---+---+---+---+
"""


PARTIAL_2X3 = """
+...+---+...+
|   .       |
+   +---+---+
|           |
+---+---+---+
"""


TWO_UNKNOWNS = """
+---+---+---+
|   |   |   |
+...+---+...+
|           |
+   +---+---+
|   |   |   |
+---+---+---+
"""


def build(text, known_border=False):
    """MazeMap from an ASCII sketch. Border edges are whatever the sketch draws."""
    lines = text.strip("\n").split("\n")
    rows = (len(lines) - 1) // 2
    cols = (len(lines[0]) - 1) // 4
    assert all(len(line) == 4 * cols + 1 for line in lines), "sketch lines must be 4 columns per cell"
    maze = MazeMap(rows, cols, known_border=known_border)

    def put(r, c, direction, state):
        maze.set_wall(r, c, direction, state, confidence=0.0 if state == WallState.UNKNOWN else 1.0)

    for index, line in enumerate(lines):
        row = rows - 1 - index // 2
        if index % 2 == 0:
            for c in range(cols):
                target = (0, c, Direction.SOUTH) if index == len(lines) - 1 else (row, c, Direction.NORTH)
                put(*target, _H[line[4 * c + 1:4 * c + 4]])
        else:
            for c in range(cols):
                put(row, c, Direction.WEST, _V[line[4 * c]])
            put(row, cols - 1, Direction.EAST, _V[line[4 * cols]])
    return maze


def grid(analysis):
    """The label grid as text lines, north on top (the orientation of the sketches)."""
    return ["".join(row) for row in reversed(analysis["label_grid"])]


def cell(analysis, r, c):
    return analysis["cells"][f"{r},{c}"]


def edges(maze):
    return {(r, c, d): maze.get_wall(r, c, d) for r in range(maze.height)
            for c in range(maze.width) for d in _ALL_DIRECTIONS}


# --- 1. straight corridor, non-square -------------------------------------------------------
def test_straight_corridor_is_two_dead_ends_and_a_chain():
    analysis = label_parts(build(CORRIDOR_1X4), root=(0, 0))
    assert grid(analysis) == ["D||D"]
    assert (analysis["summary"]["dead_end"], analysis["summary"]["corridor"]) == (2, 2)
    assert analysis["summary"]["fully_explored"] is True
    (chain,) = analysis["chains"]
    assert chain["cells"] == [[0, 1], [0, 2]]
    assert (chain["length"], chain["turns"], chain["closed"], chain["on_loop"]) == (2, 0, False, False)
    assert [end["part"] for end in chain["ends"]] == [PART_DEAD_END, PART_DEAD_END]
    assert [end["cell"] for end in chain["ends"]] == [[0, 0], [0, 3]]
    assert [cell(analysis, 0, c)["dist_from_root"] for c in range(4)] == [0, 1, 2, 3]
    assert [cell(analysis, 0, c)["branch_cells"] for c in range(4)] == [3, 2, 1, 0]
    assert cell(analysis, 0, 1)["chain"] == "C0" and cell(analysis, 0, 0)["chain"] is None


# --- 2. a corner between two dead ends, plus one sealed cell ---------------------------------
def test_corner_chain_and_sealed_cell():
    analysis = label_parts(build(CORNER_WITH_SEALED_CELL), root=(0, 0))
    assert grid(analysis) == ["XD", "DL"]
    (chain,) = analysis["chains"]
    assert (chain["cells"], chain["turns"], chain["closed"]) == ([[0, 1]], 1, False)
    assert [end["cell"] for end in chain["ends"]] == [[1, 1], [0, 0]]
    assert cell(analysis, 1, 0)["part"] == PART_ISOLATED
    assert cell(analysis, 1, 0)["edges"] == {"N": "WALL", "E": "WALL", "S": "WALL", "W": "WALL"}
    assert (cell(analysis, 1, 0)["reachable"], cell(analysis, 1, 0)["region_kind"]) == (False, "unreachable")
    (region,) = analysis["regions"]
    assert (region["id"], region["kind"], region["cells"], region["open_edges"]) == (
        "X0", "unreachable", [[1, 0]], 0)
    assert region["sealing_walls"] == [[0, 0, "N"], [1, 1, "W"]]
    assert {key: cell(analysis, *key)["branch_cells"] for key in ((0, 0), (0, 1), (1, 1))} == {
        (0, 0): 2, (0, 1): 1, (1, 1): 0}


# --- 3. T-junction --------------------------------------------------------------------------
def test_t_junction_has_no_chain():
    analysis = label_parts(build(T_JUNCTION), root=(1, 1))
    assert grid(analysis) == ["DTD", "XDX"]
    assert cell(analysis, 1, 1)["part"] == PART_JUNCTION3
    assert cell(analysis, 1, 1)["open_dirs"] == ["E", "S", "W"]
    assert (analysis["summary"]["junction3"], analysis["summary"]["isolated"]) == (1, 2)
    assert analysis["summary"]["unreachable_regions"] == 2
    assert analysis["chains"] == []
    assert cell(analysis, 1, 1)["branch_cells"] == 3


# --- 4. four-way crossroad that is not a room -----------------------------------------------
def test_crossroad_is_junction4_not_room():
    analysis = label_parts(build(CROSSROAD), root=(1, 1))
    assert grid(analysis) == ["XDX", "D+D", "XDX"]
    assert cell(analysis, 1, 1)["part"] == PART_JUNCTION4
    assert (analysis["summary"]["room"], analysis["summary"]["junction4"]) == (0, 1)
    assert analysis["summary"]["unreachable_regions"] == 4
    assert cell(analysis, 1, 1)["branch_cells"] == 4


# --- 5. a 2x2 open block is a room and a loop -----------------------------------------------
def test_open_block_is_room_and_loop():
    analysis = label_parts(build(OPEN_ROOM), root=(0, 0))
    assert grid(analysis) == ["OO", "OO"]
    assert analysis["summary"]["room"] == 4
    (room,) = analysis["rooms"]
    assert (room["id"], room["size"], room["doors"]) == ("M0", 4, [])
    assert cell(analysis, 1, 1)["room"] == "M0"
    (loop,) = analysis["loops"]
    assert (loop["length"], loop["all_room"], loop["cells"]) == (
        4, True, [[0, 0], [0, 1], [1, 0], [1, 1]])
    assert all(cell(analysis, r, c)["on_loop"] for r in range(2) for c in range(2))
    assert analysis["chains"] == []
    assert {cell(analysis, r, c)["branch_cells"] for r, c in ((0, 1), (1, 0), (1, 1))} == {0}
    assert cell(analysis, 0, 0)["branch_cells"] == 3


# --- 6. a room stays a room when an outer edge is still unknown ------------------------------
def test_room_label_survives_an_unknown_outer_edge():
    analysis = label_parts(build(ROOM_WITH_UNKNOWN_EDGE), root=(0, 0))
    assert grid(analysis) == ["OO", "OO"]
    assert cell(analysis, 1, 0)["part"] == PART_ROOM
    assert cell(analysis, 1, 0)["edges"] == {"N": "UNKNOWN", "E": "OPEN", "S": "OPEN", "W": "WALL"}
    assert cell(analysis, 1, 0)["edges_known"] is False
    assert cell(analysis, 1, 0)["unknown_dirs"] == ["N"]
    assert cell(analysis, 1, 0)["possible"] == [PART_CORNER, PART_JUNCTION3]
    assert cell(analysis, 1, 0)["at_least"] == PART_CORNER
    assert cell(analysis, 1, 1)["edges_known"] is True
    assert cell(analysis, 1, 1)["possible"] is None
    assert analysis["unknown_border_edges"] == [[1, 0, "N"]]
    assert analysis["exit_candidates"] == []
    assert analysis["summary"]["fully_explored"] is False


# --- 7. exit candidate and an unobserved border edge ----------------------------------------
def test_exit_candidate_on_a_border_open_edge():
    analysis = label_parts(build(CORRIDOR_WITH_EXIT), root=(0, 0))
    assert grid(analysis) == ["?||"]
    assert analysis["exit_candidates"] == [{"cell": [0, 2], "side": "E", "reachable": True}]
    assert analysis["unknown_border_edges"] == [[0, 0, "W"]]
    assert cell(analysis, 0, 0)["possible"] == [PART_DEAD_END, PART_CORRIDOR, PART_CORNER]
    (chain,) = analysis["chains"]
    assert [(end["cell"], end["part"], end.get("side")) for end in chain["ends"]] == [
        ([0, 0], PART_FRONTIER, None), ([0, 2], "exit", "E")]


def test_exit_candidate_is_reported_unreachable_when_sealed_off():
    maze = build(CORRIDOR_WITH_EXIT)
    maze.set_wall(0, 1, Direction.EAST, WallState.WALL, confidence=1.0)
    analysis = label_parts(maze, root=(0, 0))
    assert analysis["exit_candidates"] == [{"cell": [0, 2], "side": "E", "reachable": False}]
    assert cell(analysis, 0, 2)["region_kind"] == "unreachable"


# --- 8. partial scan: one visited cell, everything else unknown ------------------------------
def test_single_visited_cell_leaves_the_rest_unknown():
    maze = MazeMap(3, 3, known_border=False)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    analysis = label_parts(maze, root=(1, 1))
    assert grid(analysis) == [" ? ", " ? ", "   "]
    summary = analysis["summary"]
    assert (summary["unknown"], summary["frontier"], summary["known_cells"]) == (7, 2, 2)
    assert (summary["reachable_cells"], summary["fully_explored"], summary["unknown_regions"]) == (2, False, 1)
    assert cell(analysis, 0, 0)["part"] == PART_UNKNOWN
    assert cell(analysis, 0, 0)["edges"] == {"N": "UNKNOWN", "E": "UNKNOWN", "S": "UNKNOWN", "W": "UNKNOWN"}
    assert cell(analysis, 0, 0)["edges_known"] is False
    assert cell(analysis, 0, 0)["possible"] is None and cell(analysis, 0, 0)["reachable"] is False
    frontier = cell(analysis, 1, 1)
    assert (frontier["part"], frontier["open_dirs"], frontier["unknown_dirs"]) == (
        PART_FRONTIER, ["N"], ["E", "S", "W"])
    assert frontier["possible"] == [PART_DEAD_END, PART_CORRIDOR, PART_CORNER, PART_JUNCTION3, PART_JUNCTION4]
    assert frontier["at_least"] == PART_DEAD_END
    (region,) = analysis["regions"]
    assert (region["kind"], region["size"], region["known_cells"]) == ("unknown", 7, 0)
    assert region["doors"] == [[1, 1, "E"], [1, 1, "S"], [1, 1, "W"], [2, 1, "E"], [2, 1, "W"]]
    assert region["frontier_cells"] == [[1, 1], [2, 1]]
    assert (cell(analysis, 2, 2)["region"], cell(analysis, 2, 2)["region_kind"]) == ("U0", "unknown")


def test_unvisited_cell_across_an_unknown_edge_may_still_be_anything():
    maze = MazeMap(2, 2, known_border=False)
    maze.set_wall(0, 0, Direction.NORTH, WallState.WALL, confidence=1.0)
    analysis = label_parts(maze, root=(0, 0))
    assert grid(analysis) == ["? ", "? "]
    assert cell(analysis, 0, 0)["possible"] == [
        PART_ISOLATED, PART_DEAD_END, PART_CORRIDOR, PART_CORNER, PART_JUNCTION3]
    assert cell(analysis, 0, 0)["at_least"] == PART_ISOLATED
    assert cell(analysis, 1, 1)["part"] == PART_UNKNOWN


# --- 9. a ring: one loop, one closed chain, sealed centre ------------------------------------
def test_ring_is_one_loop_and_a_closed_chain():
    analysis = label_parts(build(RING), root=(0, 0))
    assert grid(analysis) == ["L|L", "|X|", "L|L"]
    assert analysis["summary"]["loops"] == 1
    (loop,) = analysis["loops"]
    assert (loop["length"], loop["all_room"], len(loop["cells"])) == (8, False, 8)
    (chain,) = analysis["chains"]
    assert (chain["closed"], chain["length"], chain["turns"], chain["on_loop"]) == (True, 8, 4, True)
    assert chain["ends"] == []
    ring = {(0, 0), (0, 1), (0, 2), (1, 0), (1, 2), (2, 0), (2, 1), (2, 2)}
    for r, c in ring:
        assert cell(analysis, r, c)["on_loop"] is True
        assert cell(analysis, r, c)["branch_cells"] == (7 if (r, c) == (0, 0) else 0)
    assert cell(analysis, 1, 1)["on_loop"] is False
    (region,) = analysis["regions"]
    assert (region["kind"], region["sealing_walls"]) == (
        "unreachable", [[0, 1, "N"], [1, 0, "E"], [1, 2, "W"], [2, 1, "S"]])


# --- 10. a 2x3 open block: one room, two independent loops -----------------------------------
def test_bigger_room_has_two_independent_loops():
    analysis = label_parts(build(ROOM_2X3), root=(0, 0))
    assert grid(analysis) == ["OOO", "OOO"]
    assert (analysis["summary"]["rooms"], analysis["summary"]["loops"]) == (1, 2)
    assert [loop["all_room"] for loop in analysis["loops"]] == [True, True]
    assert cell(analysis, 1, 2)["dist_from_root"] == 3


# --- 11. a chain stops at an unsettled degree-2 cell -----------------------------------------
def test_chain_ends_at_a_frontier_cell():
    analysis = label_parts(build(CHAIN_BROKEN_BY_FRONTIER), root=(0, 2))
    assert grid(analysis) == ["D|?|D"]
    assert cell(analysis, 0, 2)["possible"] == [PART_CORRIDOR, PART_JUNCTION3]
    assert cell(analysis, 0, 2)["at_least"] == PART_CORRIDOR
    # Only the two straight cells are chain members; the dead ends and the unsettled cell are ends.
    assert [chain["cells"] for chain in analysis["chains"]] == [[[0, 1]], [[0, 3]]]
    assert [[end["cell"] for end in chain["ends"]] for chain in analysis["chains"]] == [
        [[0, 2], [0, 0]], [[0, 4], [0, 2]]]
    assert [[end["part"] for end in chain["ends"]] for chain in analysis["chains"]] == [
        [PART_FRONTIER, PART_DEAD_END], [PART_DEAD_END, PART_FRONTIER]]
    assert [end["edges_known"] for end in analysis["chains"][0]["ends"]] == [False, True]
    assert analysis["unknown_border_edges"] == [[0, 2, "S"]]


# --- 12. non-square ring with a sealed corridor inside ---------------------------------------
def test_non_square_ring_and_unreachable_corridor():
    analysis = label_parts(build(RING_WITH_INNER_CORRIDOR), root=(0, 0))
    assert (analysis["rows"], analysis["cols"]) == (3, 5)
    assert grid(analysis) == ["L|||L", "|D|D|", "L|||L"]
    assert [(loop["length"], loop["all_room"]) for loop in analysis["loops"]] == [(12, False)]
    (ring,) = [chain for chain in analysis["chains"] if chain["closed"]]
    assert (ring["length"], ring["turns"], ring["on_loop"]) == (12, 4, True)
    (inner,) = [chain for chain in analysis["chains"] if not chain["closed"]]
    assert inner["cells"] == [[1, 2]]
    assert [end["cell"] for end in inner["ends"]] == [[1, 3], [1, 1]]
    assert inner["reachable"] is False
    (sealed,) = analysis["regions"]
    assert (sealed["kind"], sealed["size"], sealed["open_edges"], sealed["known_cells"]) == ("unreachable", 3, 2, 3)
    assert sealed["cells"] == [[1, 1], [1, 2], [1, 3]]
    assert sealed["sealing_walls"] == [
        [0, 1, "N"], [0, 2, "N"], [0, 3, "N"], [1, 0, "E"], [1, 4, "W"], [2, 1, "S"], [2, 2, "S"], [2, 3, "S"]]
    assert all(cell(analysis, 1, c)["reachable"] is False for c in (1, 2, 3))


# --- 13. hand-drawn perfect maze with every degree -------------------------------------------
def test_perfect_maze_parts_chains_and_branches():
    analysis = label_parts(build(PERFECT_4X4), root=(0, 0))
    assert grid(analysis) == ["L||D", "TDLL", "TTLD", "DL|D"]
    summary = analysis["summary"]
    assert (summary["dead_end"], summary["corridor"], summary["corner"], summary["junction3"]) == (5, 3, 5, 3)
    assert (summary["junction4"], summary["room"], summary["frontier"], summary["loops"]) == (0, 0, 0, 0)
    assert (summary["reachable_cells"], summary["fully_explored"], summary["explored_fraction"]) == (16, True, 1.0)
    chains = {tuple(map(tuple, chain["cells"])): chain for chain in analysis["chains"]}
    assert set(chains) == {((0, 1), (0, 2)), ((1, 2), (2, 2), (2, 3)), ((3, 0), (3, 1), (3, 2))}
    assert [chains[key]["turns"] for key in (
        ((0, 1), (0, 2)), ((1, 2), (2, 2), (2, 3)), ((3, 0), (3, 1), (3, 2)))] == [1, 3, 1]
    assert [chains[key]["ends"][0]["part"] for key in chains] == [PART_JUNCTION3] * 3
    assert [chains[key]["ends"][1]["part"] for key in chains] == [PART_DEAD_END] * 3
    beyond = {(0, 0): 15, (1, 0): 14, (2, 0): 5, (2, 1): 0, (1, 1): 7, (1, 2): 3, (0, 1): 2, (3, 3): 0}
    assert {key: cell(analysis, *key)["branch_cells"] for key in beyond} == beyond
    assert (cell(analysis, 0, 3)["dist_from_root"], cell(analysis, 3, 3)["dist_from_root"]) == (5, 6)


# --- 14. a wall splits the map: the far side is sealed off -----------------------------------
def test_partitioned_map_reports_the_sealed_side():
    analysis = label_parts(build(SPLIT_CORRIDOR), root=(0, 0))
    assert grid(analysis) == ["DDDD"]
    assert (analysis["summary"]["reachable_cells"], analysis["summary"]["fully_explored"]) == (2, True)
    assert analysis["summary"]["explored_fraction"] == 0.5
    (region,) = analysis["regions"]
    assert (region["kind"], region["cells"], region["open_edges"]) == ("unreachable", [[0, 2], [0, 3]], 1)
    assert region["sealing_walls"] == [[0, 1, "E"]]


# --- 15. single cell -----------------------------------------------------------------------
def test_single_cell_is_isolated():
    analysis = label_parts(build("+---+\n|   |\n+---+"), root=(0, 0))
    assert grid(analysis) == ["X"]
    assert (analysis["summary"]["isolated"], analysis["summary"]["chains"], analysis["summary"]["loops"]) == (1, 0, 0)
    assert (cell(analysis, 0, 0)["reachable"], cell(analysis, 0, 0)["branch_cells"]) == (True, 0)
    assert analysis["summary"]["reachable_cells"] == 1
    assert json.dumps(analysis)


# --- 16. a ring with a dead branch ----------------------------------------------------------
def test_branch_cells_count_only_cells_behind_the_cell():
    analysis = label_parts(build(RING_WITH_TAIL), root=(0, 0))
    assert grid(analysis) == ["L|LX", "|XTD", "L|LX"]
    assert cell(analysis, 1, 2)["part"] == PART_JUNCTION3
    assert cell(analysis, 1, 2)["branch_cells"] == 1
    assert cell(analysis, 1, 3)["on_loop"] is False
    assert cell(analysis, 1, 3)["branch_cells"] == 0
    assert analysis["summary"]["unreachable_regions"] == 3
    # The junction is not a corridor cell, so the ring is one open chain with both ends at it.
    (chain,) = analysis["chains"]
    assert (chain["closed"], chain["length"], chain["turns"], chain["on_loop"]) == (False, 7, 4, True)
    assert [end["cell"] for end in chain["ends"]] == [[1, 2], [1, 2]]


# --- 17. partial map: settled bottom row, unsettled top row ---------------------------------
def test_partial_map_keeps_the_unobserved_row_unsettled():
    analysis = label_parts(build(PARTIAL_2X3), root=(0, 0))
    assert grid(analysis) == ["???", "L|D"]
    assert cell(analysis, 1, 0)["possible"] == [PART_DEAD_END, PART_CORRIDOR, PART_CORNER, PART_JUNCTION3]
    assert cell(analysis, 1, 1)["possible"] == [PART_DEAD_END, PART_CORRIDOR, PART_CORNER]
    assert cell(analysis, 1, 2)["possible"] == [PART_DEAD_END, PART_CORRIDOR, PART_CORNER]
    assert cell(analysis, 0, 0)["possible"] is None
    (chain,) = analysis["chains"]
    assert chain["cells"] == [[0, 0], [0, 1]]
    assert [end["part"] for end in chain["ends"]] == [PART_FRONTIER, PART_DEAD_END]
    # (1,1) and (1,2) hang behind an UNKNOWN edge: reachable in theory, not yet in fact.
    (region,) = analysis["regions"]
    assert (region["id"], region["kind"], region["cells"], region["doors"], region["known_cells"]) == (
        "U0", "unknown", [[1, 1], [1, 2]], [[1, 0, "E"]], 2)
    assert (cell(analysis, 1, 1)["reachable"], cell(analysis, 1, 1)["region"]) == (False, "U0")
    summary = analysis["summary"]
    assert (summary["reachable_cells"], summary["frontier"], summary["unknown_regions"]) == (4, 3, 1)
    assert (summary["unknown_border_edges"], summary["fully_explored"]) == (2, False)


# --- 18. two separate unknown regions -------------------------------------------------------
def test_separate_unknown_regions_are_counted_apart():
    analysis = label_parts(build(TWO_UNKNOWNS), root=(0, 0))
    assert grid(analysis) == ["?X?", "?|?", "DXX"]
    unknown = [region for region in analysis["regions"] if region["kind"] == "unknown"]
    assert [(region["id"], region["size"], region["doors"]) for region in unknown] == [
        ("U0", 1, [[1, 0, "N"]]), ("U1", 1, [[1, 2, "N"]])]
    assert (cell(analysis, 2, 0)["region"], cell(analysis, 2, 2)["region"]) == ("U0", "U1")
    assert analysis["summary"]["unknown_regions"] == 2
    assert analysis["summary"]["unreachable_regions"] == 3
    (chain,) = analysis["chains"]
    assert chain["cells"] == [[1, 1]]
    assert [end["part"] for end in chain["ends"]] == [PART_FRONTIER, PART_FRONTIER]


# --- 19. a pre-seeded border and a drawn border give the same parts --------------------------
def test_known_border_flag_does_not_change_cell_parts():
    with_border = label_parts(build(PERFECT_4X4, known_border=True), (0, 0))
    without = label_parts(build(PERFECT_4X4), (0, 0))
    assert (with_border["known_border"], without["known_border"]) == (True, False)
    assert with_border["cells"] == without["cells"]
    assert with_border["summary"] == without["summary"]


# --- 20. no root: nothing is called reachable ----------------------------------------------
def test_without_a_root_reachability_is_not_assessed():
    analysis = label_parts(build(SPLIT_CORRIDOR))
    assert analysis["root"] is None
    assert analysis["summary"]["reachable_cells"] is None
    assert analysis["summary"]["fully_explored"] is None
    assert analysis["summary"]["unknown_regions"] == analysis["summary"]["unreachable_regions"] == 0
    assert analysis["regions"] == []
    record = cell(analysis, 0, 0)
    assert (record["reachable"], record["branch_cells"], record["dist_from_root"], record["region"]) == (
        None, None, None, None)
    assert grid(analysis) == ["DDDD"]


def test_root_outside_the_maze_is_rejected():
    with pytest.raises(ValueError):
        label_parts(build(SPLIT_CORRIDOR), root=(0, 9))
    with pytest.raises(ValueError):
        label_parts(build(SPLIT_CORRIDOR), root=(4, 0))


# --- 21. purity, determinism, JSON ---------------------------------------------------------
@pytest.mark.parametrize("seed", [1, 2, 3])
def test_label_parts_is_pure_deterministic_and_json(seed):
    maze = add_loops_to_maze(generate_perfect_maze(4, 6, seed=seed), 0.2, seed=seed)
    before = edges(maze)
    snapshot = edges(maze.copy())
    first = label_parts(maze, (0, 0))
    second = label_parts(maze, (0, 0))
    assert edges(maze) == before == snapshot
    assert first == second
    assert json.loads(json.dumps(first)) == first
    assert set(first) == {"schema", "rows", "cols", "known_border", "root", "summary", "cells", "label_grid",
                          "chains", "rooms", "loops", "exit_candidates", "unknown_border_edges", "regions"}


def test_module_imports_only_the_standard_library_and_the_core_types():
    tree = ast.parse(inspect.getsource(sys.modules["echomaze_brain.core.maze_parts"]))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported |= {alias.name.split(".")[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom):
            imported.add("echomaze_brain" if node.level else (node.module or "").split(".")[0])
    assert imported == {"__future__", "collections", "typing", "echomaze_brain"}


# --- 22. invariants against brute force on generated mazes ----------------------------------
def open_neighbours(maze, cell):
    (r, c) = cell
    return [(r + d.delta[0], c + d.delta[1]) for d in _ALL_DIRECTIONS
            if maze.get_wall_state(r, c, d) == WallState.OPEN]


def component_size(adjacency, start):
    seen = {start}
    stack = [start]
    while stack:
        for neighbour in adjacency[stack.pop()]:
            if neighbour not in seen:
                seen.add(neighbour)
                stack.append(neighbour)
    return len(seen)


@pytest.mark.parametrize("rows,cols,loops,seed", [
    (4, 4, 0.0, 11), (5, 5, 0.0, 12), (6, 6, 0.3, 13), (8, 8, 0.0, 14), (8, 8, 0.3, 15),
    (3, 6, 0.0, 16), (3, 6, 0.3, 17), (6, 3, 0.2, 18), (2, 7, 0.0, 19), (7, 2, 0.3, 20),
    (5, 8, 0.1, 21), (4, 4, 0.6, 22),
])
def test_invariants_on_generated_mazes(rows, cols, loops, seed):
    maze = generate_perfect_maze(rows, cols, seed=seed)
    if loops:
        maze = add_loops_to_maze(maze, loops, seed=seed)
    analysis = label_parts(maze, (0, 0))
    all_cells = [(r, c) for r in range(rows) for c in range(cols)]
    adjacency = {cell: open_neighbours(maze, cell) for cell in all_cells}
    open_edges = {frozenset((cell, neighbour)) for cell in all_cells for neighbour in adjacency[cell]}
    total = rows * cols

    # Every part matches the cell's open degree; a complete map has nothing unsettled.
    summary = analysis["summary"]
    assert (summary["frontier"], summary["unknown"], summary["reachable_cells"]) == (0, 0, total)
    assert summary["fully_explored"] is True
    for place in all_cells:
        record = cell(analysis, *place)
        degree = len(adjacency[place])
        assert record["edges_known"] is True and record["possible"] is None and record["reachable"] is True
        if record["part"] == PART_ROOM:
            assert degree in (2, 3, 4)
        elif degree == 2:
            assert record["part"] in (PART_CORRIDOR, PART_CORNER)
        else:
            assert record["part"] == {1: PART_DEAD_END, 3: PART_JUNCTION3, 4: PART_JUNCTION4}[degree]

    # Loops: one independent cycle per passage outside a spanning tree; a cell is on a loop
    # exactly when one of its passages is not a bridge (bridges by brute force).
    assert summary["loops"] == len(open_edges) - total + 1
    bridges = set()
    for edge in open_edges:
        without = {cell: [n for n in adjacency[cell] if frozenset((cell, n)) != edge] for cell in all_cells}
        if component_size(without, (0, 0)) < total:
            bridges.add(edge)
    # ... so a cell is on a loop exactly when at least one of its passages is not a bridge.
    on_cycle = {place for place in all_cells
                if any(frozenset((place, n)) not in bridges for n in adjacency[place])}
    assert {place for place in all_cells if cell(analysis, *place)["on_loop"]} == on_cycle
    assert all(cell(analysis, *loop_cell)["on_loop"] for loop in analysis["loops"] for loop_cell in loop["cells"])

    # Branch size: the cells that stop being reachable from the root when the cell is removed.
    for place in all_cells:
        without = {other: [n for n in adjacency[other] if n != place] for other in all_cells if other != place}
        expected = total - 1 if place == (0, 0) else total - 1 - component_size(without, (0, 0))
        assert cell(analysis, *place)["branch_cells"] == expected

    # Chains: consecutive cells share an open passage, members are exactly the corridor and
    # corner cells, and the ends are what the chain tips run into (junction, dead end, an
    # unsettled cell, or an exit).
    members = [place for place in all_cells if cell(analysis, *place)["part"] in (PART_CORRIDOR, PART_CORNER)]
    assert sorted(tuple(x) for chain in analysis["chains"] for x in chain["cells"]) == sorted(members)
    for chain in analysis["chains"]:
        run = [tuple(x) for x in chain["cells"]]
        assert all(frozenset(pair) in open_edges for pair in zip(run, run[1:]))
        assert chain["turns"] == sum(cell(analysis, *p)["part"] == PART_CORNER for p in run)
        if chain["closed"]:
            assert frozenset((run[0], run[-1])) in open_edges and chain["ends"] == []
            continue
        expected_ends = []
        for tip in run[:1] if len(run) == 1 else (run[0], run[-1]):
            for direction in _ALL_DIRECTIONS:
                if maze.get_wall_state(*tip, direction) != WallState.OPEN:
                    continue
                neighbour = (tip[0] + direction.delta[0], tip[1] + direction.delta[1])
                if not maze.is_inside(*neighbour):
                    expected_ends.append(([tip[0], tip[1]], "exit", direction.label))
                elif neighbour not in run:
                    expected_ends.append(([neighbour[0], neighbour[1]], cell(analysis, *neighbour)["part"], None))
        assert [(end["cell"], end["part"], end.get("side")) for end in chain["ends"]] == expected_ends


def test_every_part_label_occurs_on_generated_mazes():
    seen = set()
    for seed in range(40):
        maze = add_loops_to_maze(generate_perfect_maze(6, 6, seed=seed), 0.3, seed=seed)
        seen |= {record["part"] for record in label_parts(maze, (0, 0))["cells"].values()}
    assert seen == {PART_DEAD_END, PART_CORRIDOR, PART_CORNER, PART_JUNCTION3, PART_JUNCTION4, PART_ROOM}


# --- 23. describe(): the agent-facing contract ----------------------------------------------
def occupancy_payload(maze, pose):
    return {"rows": maze.height, "cols": maze.width, "pose": pose,
            "map": export_occupancy_grid(maze, resolution=0.365 / 7.0, cell_size_m=0.365)}


BRIDGE_POSE = {"row": 0, "col": 0, "heading": 1, "pose_known": True, "inside_maze": True}


def test_describe_matches_label_parts_through_the_occupancy_grid():
    maze = add_loops_to_maze(generate_perfect_maze(5, 6, seed=3), 0.2, seed=4)
    out = describe(occupancy_payload(maze, BRIDGE_POSE))
    reference = label_parts(maze, (0, 0))
    assert out["available"] is True
    assert (out["rows"], out["cols"], out["pose"]["heading"]) == (5, 6, "EAST")
    assert out["part"] == reference["cells"]["0,0"]["part"] == PART_DEAD_END
    assert out["edges"] == reference["cells"]["0,0"]["edges"]
    assert out["summary"] == reference["summary"]
    assert out["frontier"] == [] and out["frontier_total"] == 0
    assert out["description"] == "Dead end: the only way out is north (left)."
    rebuilt = maze_map_from_occupancy(occupancy_payload(maze, None)["map"], 5, 6)
    assert edges(rebuilt) == edges(maze)
    assert rebuilt.known_border is True
    assert json.loads(json.dumps(out)) == out


def test_describe_names_relative_sides_and_unsettled_edges():
    maze = MazeMap(4, 5, known_border=False)
    maze.set_wall(1, 2, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 2, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 2, Direction.EAST, WallState.OPEN, confidence=1.0)
    out = describe(maze, Pose(1, 2, Direction.NORTH))
    assert out["part"] == PART_FRONTIER
    assert out["possible"] == [PART_CORNER, PART_JUNCTION3]
    assert out["description"] == (
        "Not settled yet: 1 edge still unobserved (north (ahead)). It is at least a corner; "
        "it could still turn out to be corner and T-junction (3 ways).")
    assert out["unknown_directions"] == ["N"] and out["open_directions"] == ["E", "S"]
    assert out["frontier"] == [
        {"cell": [1, 2], "unknown": ["N"], "distance": 0},
        {"cell": [0, 2], "unknown": ["E", "S", "W"], "distance": 1},
        {"cell": [1, 3], "unknown": ["N", "E", "S"], "distance": 1}]
    assert out["frontier_total"] == 3
    assert out["exit_candidates"] == []


def test_describe_relative_wording_for_each_settled_part():
    maze = build(CROSSROAD)
    maze.set_wall(2, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    assert describe(maze, (1, 1, Direction.NORTH))["description"] == (
        "Four-way crossroad: open in every direction.")
    assert describe(maze, (2, 1, Direction.EAST))["description"] == (
        "Corner: the passage turns between east (ahead) and south (right).")
    assert describe(build(CORRIDOR_1X4), (0, 1, Direction.EAST))["description"] == (
        "Straight corridor: open east (ahead) and west (behind); walls north (left) and south (right).")
    assert describe(build(T_JUNCTION), (1, 1, "W"))["description"] == (
        "T-junction with three openings: east (behind), south (left) and west (ahead).")
    assert describe(build(OPEN_ROOM), (1, 1, 0))["room"] == {"cells": 4, "doors": 0}
    assert "Open room" in describe(build(OPEN_ROOM), (1, 1, 0))["description"]
    corridor = describe(build(CORRIDOR_1X4), (0, 1, Direction.NORTH))
    assert corridor["chain"] == {
        "length": 2, "turns": 0, "closed": False, "ends": [PART_DEAD_END, PART_DEAD_END]}
    assert corridor["cells_from_start"] == 0 and corridor["on_loop"] is False
    assert describe(MazeMap(2, 2, known_border=False), (0, 0, 0))["part"] == PART_UNKNOWN
    # A pre-seeded border counts as observed: two known walls + two unknown edges = unsettled.
    seeded = describe(MazeMap(2, 2), (0, 0, 0))
    assert (seeded["part"], seeded["possible"]) == (
        PART_FRONTIER, [PART_ISOLATED, PART_DEAD_END, PART_CORRIDOR, PART_CORNER])


def test_describe_says_unknown_when_the_pose_is_not_trusted():
    out = describe(occupancy_payload(build(PERFECT_4X4), {**BRIDGE_POSE, "pose_known": False}))
    assert (out["available"], out["part"], out["pose"]["known"]) == (True, PART_UNKNOWN, False)
    assert out["summary"]["reachable_cells"] is None
    assert all(item["distance"] is None for item in out["frontier"]) and out["frontier_total"] == 0


def test_describe_reports_an_exit_and_its_reachability():
    maze = build(CORRIDOR_WITH_EXIT)
    out = describe(maze, (0, 0, Direction.EAST))
    assert out["exit_candidates"] == [{"cell": [0, 2], "side": "E", "reachable": True}]
    assert out["frontier"][0]["cell"] == [0, 0]
    assert out["part"] == PART_FRONTIER
    assert "It is at least a dead end" in out["description"]
    maze.set_wall(0, 1, Direction.EAST, WallState.WALL, confidence=1.0)
    assert describe(maze, (0, 0, Direction.EAST))["exit_candidates"][0]["reachable"] is False


def test_describe_pose_forms_and_honest_answers_for_unknown_or_outside():
    maze = build(CORRIDOR_1X4)
    # A pose outside the grid while the brain still says "inside" is inconsistent: not named.
    assert describe(maze, {"row": 0, "col": 9, "heading": 0})["part"] == PART_UNKNOWN
    assert describe(maze, {"row": 0, "col": 0, "heading": "E"})["pose"]["heading"] == "EAST"
    assert describe(maze, {"row": 0, "col": 0, "heading": 1})["pose"]["heading"] == "EAST"
    assert describe(maze, Pose(0, 0, Direction.WEST))["pose"]["heading"] == "WEST"
    assert describe(maze, (0, 2, Direction.SOUTH))["part"] == PART_CORRIDOR
    assert describe(maze, (0, 2))["pose"]["heading"] is None
    outside = describe(maze, {"row": 0, "col": 0, "inside_maze": False})
    assert (outside["part"], outside["description"]) == ("outside", "The robot is outside the maze.")
    assert describe(maze, None)["part"] == PART_UNKNOWN
    assert describe(maze, {"row": 0, "col": 0, "pose_provisional": True})["part"] == PART_UNKNOWN
    assert describe(maze, {"row": 0, "col": 0, "heading": "bogus"})["pose"]["heading"] is None
    assert describe(maze, {"row": "x", "col": 0})["pose"] is None
    assert describe(maze, {"row": 0, "col": 0})["cells_from_start"] == 0


def test_describe_reads_a_real_scan_map_whose_border_is_still_unknown():
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN, confidence=1.0)
    out = describe(occupancy_payload(maze, BRIDGE_POSE))
    assert (out["available"], out["part"]) == (True, PART_FRONTIER)
    assert (out["summary"]["reachable_cells"], out["frontier_total"]) == (2, 2)
    assert [item["cell"] for item in out["frontier"]] == [[0, 0], [1, 0]]
    assert out["exit_candidates"] == []
    # The other 14 cells hang behind UNKNOWN edges: one unexplored region, three doors into it.
    assert out["regions"] == [{"kind": "unknown", "cells": 14, "doors": 3, "sealing_walls": 0}]


def test_describe_lists_unexplored_regions_compactly():
    out = describe(build(PARTIAL_2X3), (0, 0, 0))
    assert out["regions"] == [{"kind": "unknown", "cells": 2, "doors": 1, "sealing_walls": 0}]
    sealed = describe(build(CORNER_WITH_SEALED_CELL), (0, 0, 0))
    assert sealed["regions"] == [{"kind": "unreachable", "cells": 1, "doors": 0, "sealing_walls": 2}]


def test_describe_degrades_honestly_on_placeholder_maps():
    assert describe({"rows": 8, "cols": 8, "pose": None, "map": None}) == {
        "available": False, "part": PART_UNKNOWN, "reason": "no map data yet"}
    blank = {"width": 80, "height": 80, "resolution": 0.05, "data": [0] * 6400}
    assert describe({"rows": 8, "cols": 8, "map": blank}) == {
        "available": False, "part": PART_UNKNOWN,
        "reason": "the map is not a readable maze lattice (placeholder or no walls yet)"}
    simulated = {"width": 8, "height": 8, "resolution": 0.35, "data": [100] * 24 + [0] * 40}
    assert describe({"rows": 8, "cols": 8, "map": simulated})["available"] is False
    assert describe({"rows": 8, "cols": 8, "map": {"width": 57, "height": 57, "data": [0] * 3249}})["available"] is False
    assert describe({"rows": 8, "cols": 8, "map": {"width": 57, "height": 57, "data": []}})["available"] is False
    assert describe({"rows": None, "cols": 8, "map": blank})["reason"] == "maze size is unknown"
    assert describe(42)["available"] is False
    assert describe(None)["available"] is False
    assert maze_map_from_occupancy(blank, 8, 8) is None
    assert maze_map_from_occupancy({"width": 57, "height": 57, "data": [0] * 3248}, 8, 8) is None


def test_occupancy_grid_inversion_covers_every_edge_state_and_wall_thickness():
    maze = MazeMap(4, 6, known_border=False)
    for r, c, direction, state in (
            (0, 0, Direction.NORTH, WallState.OPEN), (1, 0, Direction.EAST, WallState.WALL),
            (2, 3, Direction.SOUTH, WallState.OPEN), (0, 5, Direction.EAST, WallState.WALL),
            (3, 2, Direction.NORTH, WallState.WALL), (1, 4, Direction.WEST, WallState.OPEN)):
        maze.set_wall(r, c, direction, state, confidence=1.0)
    for resolution, cell_size, wall_thickness in ((0.365 / 7.0, 0.365, 0.02), (0.05, 0.20, 0.02),
                                                  (0.05, 0.25, 0.10), (0.1, 0.3, 0.05)):
        grid_map = export_occupancy_grid(maze, resolution=resolution, cell_size_m=cell_size,
                                         wall_thickness_m=wall_thickness)
        rebuilt = maze_map_from_occupancy(grid_map, 4, 6)
        assert {key: value for key, value in edges(rebuilt).items()} == {
            key: value for key, value in edges(maze).items()}


# --- 24. text sketch -------------------------------------------------------------------------
def test_part_at_and_render():
    analysis = label_parts(build(PERFECT_4X4), (0, 0))
    assert part_at(analysis, 3, 1)["part"] == PART_CORRIDOR
    assert part_at(analysis, 9, 9) is None
    assert render_ascii(analysis) == "\n".join([
        "+---+---+---+---+",
        "| L   |   |   D |",
        "+   +---+---+---+",
        "| T   D | L   L |",
        "+   +---+   +   +",
        "| T   T   L | D |",
        "+   +   +---+---+",
        "| @ | L   |   D |",
        "+---+---+---+---+",
    ])


@pytest.mark.parametrize("sketch", [
    CORRIDOR_1X4, CORNER_WITH_SEALED_CELL, T_JUNCTION, CROSSROAD, OPEN_ROOM, ROOM_WITH_UNKNOWN_EDGE,
    CORRIDOR_WITH_EXIT, RING, ROOM_2X3, CHAIN_BROKEN_BY_FRONTIER, RING_WITH_INNER_CORRIDOR, PERFECT_4X4,
    SPLIT_CORRIDOR, RING_WITH_TAIL, PARTIAL_2X3, TWO_UNKNOWNS,
])
def test_render_sketch_rebuilds_the_same_map(sketch):
    maze = build(sketch)
    rebuilt = build(render_ascii(label_parts(maze, None)) + "\n")
    assert edges(rebuilt) == edges(maze)
