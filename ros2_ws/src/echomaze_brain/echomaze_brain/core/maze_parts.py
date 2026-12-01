"""
echomaze_brain.core.maze_parts
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Smart Core V2, layer L2b: semantic "parts" of the maze, from rules only.

``label_parts`` reads the WALL / OPEN / UNKNOWN edges of a MazeMap and labels every
known cell (dead end, corridor, corner, junction, room, frontier) plus the regions
between them (corridor chains, loops, exit candidates, unknown and unreachable
regions). No learning, no I/O, no ROS, and it never writes the map.

Honesty rule: UNKNOWN stays UNKNOWN. A cell whose type depends on an unobserved edge
is a ``frontier`` and carries the types it could still resolve to; a cell with no
known edge at all stays ``unknown``. Nothing here guesses a wall or a passage.

``describe`` is the agent-facing entry point ("what part of the maze am I in?"): it
accepts the MazeMap itself, or the ``{"rows", "cols", "pose", "map"}`` payload the
UI bridge assembles from the brain's ``/map`` OccupancyGrid.
"""

from __future__ import annotations

from collections import deque
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from .maze_map import MazeMap
from .types import Direction, Pose, WallState

Cell = tuple[int, int]
_DIRS: tuple[Direction, ...] = (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST)
_RELATIVE = {0: "ahead", 1: "right", 2: "behind", 3: "left"}

PART_DEAD_END = "dead_end"
PART_CORRIDOR = "corridor"
PART_CORNER = "corner"
PART_JUNCTION3 = "junction3"
PART_JUNCTION4 = "junction4"
PART_ROOM = "room"
PART_FRONTIER = "frontier"
PART_ISOLATED = "isolated"
PART_UNKNOWN = "unknown"

# The labels a known cell gets when every edge is observed (frontier = some edge is still UNKNOWN).
PART_LABELS = (
    PART_DEAD_END, PART_CORRIDOR, PART_CORNER, PART_JUNCTION3, PART_JUNCTION4, PART_ROOM,
    PART_FRONTIER,
)
# Order of "how much opens up": used to sort the types an unsettled cell could become.
PART_ORDER = (
    PART_ISOLATED, PART_DEAD_END, PART_CORRIDOR, PART_CORNER, PART_JUNCTION3, PART_JUNCTION4,
)
_SHORT = {
    PART_DEAD_END: "D", PART_CORRIDOR: "|", PART_CORNER: "L", PART_JUNCTION3: "T",
    PART_JUNCTION4: "+", PART_ROOM: "O", PART_FRONTIER: "?", PART_ISOLATED: "X",
    PART_UNKNOWN: " ",
}
_FRIENDLY = {
    PART_DEAD_END: "dead end", PART_CORRIDOR: "straight corridor", PART_CORNER: "corner",
    PART_JUNCTION3: "T-junction (3 ways)", PART_JUNCTION4: "4-way crossroad",
    PART_ROOM: "open room", PART_FRONTIER: "unsettled cell", PART_ISOLATED: "sealed cell",
    PART_UNKNOWN: "unknown cell",
}
_DEGREE_TYPE = {0: PART_ISOLATED, 1: PART_DEAD_END, 3: PART_JUNCTION3, 4: PART_JUNCTION4}
_SCHEMA = "maze_parts.v1"


def _type_for(open_count: int, known_open: Sequence[Direction]) -> str:
    """Type of a cell with exactly ``open_count`` open passages (two known ones tell corner from corridor)."""
    if open_count == 2:
        return PART_CORRIDOR if known_open[0].turn_180() == known_open[1] else PART_CORNER
    return _DEGREE_TYPE[open_count]


def _possible_types(open_count: int, unknown_count: int, known_open: Sequence[Direction]) -> List[str]:
    """Every type the cell can still take, whatever the UNKNOWN edges turn out to be."""
    kinds = set()
    for extra in range(unknown_count + 1):
        total = open_count + extra
        if total == 2 and open_count < 2:
            kinds.update((PART_CORRIDOR, PART_CORNER))
        else:
            kinds.add(_type_for(total, known_open))
    return [kind for kind in PART_ORDER if kind in kinds]


def _components(nodes: Iterable[Cell], adjacency: Dict[Cell, Sequence[Cell]]) -> List[List[Cell]]:
    """Connected components over ``adjacency``, each sorted, in sorted discovery order."""
    node_set = set(nodes)
    seen: set = set()
    out: List[List[Cell]] = []
    for start in sorted(node_set):
        if start in seen:
            continue
        seen.add(start)
        component = [start]
        queue = deque([start])
        while queue:
            cell = queue.popleft()
            for neighbour in adjacency.get(cell, ()):
                if neighbour in node_set and neighbour not in seen:
                    seen.add(neighbour)
                    component.append(neighbour)
                    queue.append(neighbour)
        out.append(sorted(component))
    return out


def _beyond_sizes(root: Cell, open_adj: Dict[Cell, List[Cell]], reachable: set) -> Dict[Cell, int]:
    """For each reachable cell: how many other reachable cells can only be reached through it.

    On a tree map that is the size of the branch hanging off the cell away from the root; with
    loops it is the number of cells that would be cut off if the cell were removed. Iterative
    Tarjan low-link, so there is no recursion limit on big mazes.
    """
    disc = {root: 0}
    low = {root: 0}
    parent: Dict[Cell, Optional[Cell]] = {root: None}
    size: Dict[Cell, int] = {}
    beyond = dict.fromkeys(reachable, 0)
    timer = 1
    stack: List[Tuple[Cell, Any]] = [(root, iter(open_adj[root]))]
    while stack:
        cell, neighbours = stack[-1]
        descended = False
        for neighbour in neighbours:
            if neighbour not in reachable:
                continue
            if neighbour not in disc:
                parent[neighbour] = cell
                disc[neighbour] = low[neighbour] = timer
                timer += 1
                stack.append((neighbour, iter(open_adj[neighbour])))
                descended = True
                break
            if neighbour != parent[cell] and disc[neighbour] < low[cell]:
                low[cell] = disc[neighbour]
        if descended:
            continue
        stack.pop()
        above = parent[cell]
        size[cell] = 1 + sum(size[n] for n in open_adj[cell] if parent.get(n) == cell)
        if above is not None:
            if low[cell] < low[above]:
                low[above] = low[cell]
            if low[cell] >= disc[above]:
                beyond[above] += size[cell]
    beyond[root] = len(reachable) - 1
    return beyond


def label_parts(maze_map: MazeMap, root: Optional[Cell] = None) -> Dict[str, Any]:
    """Label every known cell and the regions of ``maze_map``. Pure: the map is only read.

    ``root`` (the robot's cell or the scan start) switches on reachability: which cells are
    reachable through confirmed passages, which unknown regions they border, and what is sealed
    off by confirmed walls. Without a root nothing is called reachable or unreachable.
    The result holds plain JSON types only.
    """
    height, width = maze_map.height, maze_map.width
    if root is not None:
        root = (int(root[0]), int(root[1]))
        if not maze_map.is_inside(*root):
            raise ValueError(f"root {root} is outside the {height}x{width} maze")

    cells = [(r, c) for r in range(height) for c in range(width)]
    edge_states: Dict[Cell, Dict[str, str]] = {}
    open_dirs: Dict[Cell, List[Direction]] = {}
    wall_dirs: Dict[Cell, List[Direction]] = {}
    unknown_dirs: Dict[Cell, List[Direction]] = {}
    open_adj: Dict[Cell, List[Cell]] = {}
    maybe_adj: Dict[Cell, List[Cell]] = {}
    for r, c in cells:
        opened, walled, unknown = [], [], []
        states: Dict[str, str] = {}
        open_neighbours, maybe_neighbours = [], []
        for direction in _DIRS:
            state, _confidence = maze_map.get_wall(r, c, direction)
            dr, dc = direction.delta
            neighbour = (r + dr, c + dc)
            inside = maze_map.is_inside(*neighbour)
            states[direction.label] = state.name
            if state == WallState.OPEN:
                opened.append(direction)
                if inside:
                    open_neighbours.append(neighbour)
            elif state == WallState.WALL:
                walled.append(direction)
            else:
                unknown.append(direction)
            if inside and state != WallState.WALL:
                maybe_neighbours.append(neighbour)
        edge_states[r, c] = states
        open_dirs[r, c] = opened
        wall_dirs[r, c] = walled
        unknown_dirs[r, c] = unknown
        open_adj[r, c] = open_neighbours
        maybe_adj[r, c] = maybe_neighbours

    # Rooms: a cell is a room cell when it belongs to a 2x2 block whose four inner edges are
    # all confirmed OPEN (the smallest open area wider than a corridor). Bigger rooms are unions.
    room_cells: set = set()
    for r in range(height - 1):
        for c in range(width - 1):
            if (Direction.NORTH in open_dirs[r, c] and Direction.EAST in open_dirs[r, c]
                    and Direction.EAST in open_dirs[r + 1, c]
                    and Direction.NORTH in open_dirs[r, c + 1]):
                room_cells.update(((r, c), (r + 1, c), (r, c + 1), (r + 1, c + 1)))

    parts: Dict[Cell, str] = {}
    possible: Dict[Cell, List[str]] = {}
    at_least: Dict[Cell, str] = {}
    for cell in cells:
        opened, walled, unknown = open_dirs[cell], wall_dirs[cell], unknown_dirs[cell]
        if not opened and not walled:
            part = PART_UNKNOWN
        elif not opened and not unknown:
            part = PART_ISOLATED
        elif cell in room_cells:
            part = PART_ROOM
        elif unknown:
            part = PART_FRONTIER
        else:
            part = _type_for(len(opened), opened)
        parts[cell] = part
        if unknown and (opened or walled):
            possible[cell] = _possible_types(len(opened), len(unknown), opened)
            at_least[cell] = possible[cell][0]

    # Reachability from the root: certain (confirmed passages) and possible (passages or UNKNOWN).
    reachable: Optional[set] = None
    distance: Dict[Cell, int] = {}
    beyond: Dict[Cell, int] = {}
    unknown_regions: List[List[Cell]] = []
    unreachable_regions: List[List[Cell]] = []
    if root is not None:
        reachable = {root}
        distance = {root: 0}
        queue = deque([root])
        while queue:
            cell = queue.popleft()
            for neighbour in open_adj[cell]:
                if neighbour not in reachable:
                    reachable.add(neighbour)
                    distance[neighbour] = distance[cell] + 1
                    queue.append(neighbour)
        maybe_reachable = {root}
        queue = deque([root])
        while queue:
            cell = queue.popleft()
            for neighbour in maybe_adj[cell]:
                if neighbour not in maybe_reachable:
                    maybe_reachable.add(neighbour)
                    queue.append(neighbour)
        beyond = _beyond_sizes(root, open_adj, reachable)
        unknown_regions = _components(maybe_reachable - reachable, maybe_adj)
        unreachable_regions = _components(set(cells) - maybe_reachable, maybe_adj)

    # Loops: one fundamental cycle per passage that is not in a breadth-first tree of its
    # component. A cell is on a loop when one of its passages lies on such a cycle.
    on_loop: set = set()
    loops: List[Dict[str, Any]] = []
    for component in _components(cells, open_adj):
        if len(component) < 2:
            continue
        start = root if root in component else component[0]
        parent: Dict[Cell, Optional[Cell]] = {start: None}
        order = [start]
        queue = deque([start])
        while queue:
            cell = queue.popleft()
            for neighbour in open_adj[cell]:
                if neighbour not in parent:
                    parent[neighbour] = cell
                    order.append(neighbour)
                    queue.append(neighbour)
        for cell in order:
            for neighbour in open_adj[cell]:
                if cell >= neighbour or parent.get(neighbour) == cell or parent.get(cell) == neighbour:
                    continue
                path_cell: List[Cell] = []
                walk: Optional[Cell] = cell
                while walk is not None:
                    path_cell.append(walk)
                    walk = parent[walk]
                ancestors = set(path_cell)
                path_neighbour: List[Cell] = []
                walk = neighbour
                while walk not in ancestors:
                    path_neighbour.append(walk)
                    walk = parent[walk]
                fork = walk
                cycle = set(path_cell[:path_cell.index(fork)]) | set(path_neighbour) | {fork}
                on_loop |= cycle
                loops.append({
                    "cells": [[r, c] for r, c in sorted(cycle)],
                    "length": path_cell.index(fork) + len(path_neighbour) + 1,
                    "chord": [[cell[0], cell[1]], [neighbour[0], neighbour[1]]],
                    "all_room": cycle <= room_cells,
                })

    # Corridor chains: maximal runs of fully observed corridor / corner cells, end to end. A chain
    # ends at a junction, a dead end, an unsettled cell, or an opening in the outer wall (exit).
    members = [cell for cell in cells if parts[cell] in (PART_CORRIDOR, PART_CORNER)]
    member_set = set(members)
    link = {cell: [n for n in open_adj[cell] if n in member_set] for cell in members}
    chain_of: Dict[Cell, str] = {}
    chains: List[Dict[str, Any]] = []
    for component in _components(members, link):
        closed = len(component) >= 4 and all(len(link[cell]) == 2 for cell in component)
        ends = [cell for cell in component if len(link[cell]) <= 1]
        current = component[0] if closed else min(ends)
        run = [current]
        previous: Optional[Cell] = None
        while True:
            step = [n for n in link[current] if n != previous and n not in run]
            if not step:
                break
            previous, current = current, step[0]
            run.append(current)
        tips = (run[0],) if len(run) == 1 else (run[0], run[-1])

        def tip_ends(tip: Cell) -> List[Dict[str, Any]]:
            ends: List[Dict[str, Any]] = []
            for direction in open_dirs[tip]:
                neighbour = (tip[0] + direction.delta[0], tip[1] + direction.delta[1])
                if not maze_map.is_inside(*neighbour):
                    ends.append({"cell": [tip[0], tip[1]], "part": "exit",
                                 "side": direction.label, "edges_known": True})
                elif neighbour not in member_set:
                    ends.append({"cell": [neighbour[0], neighbour[1]], "part": parts[neighbour],
                                 "edges_known": not unknown_dirs[neighbour]})
            return ends

        terminals = [] if closed else [end for tip in tips for end in tip_ends(tip)]
        chain_id = f"C{len(chains)}"
        for cell in run:
            chain_of[cell] = chain_id
        chains.append({
            "id": chain_id,
            "cells": [[r, c] for r, c in run],
            "length": len(run),
            "turns": sum(parts[cell] == PART_CORNER for cell in run),
            "closed": closed,
            "on_loop": any(cell in on_loop for cell in run),
            "reachable": None if reachable is None else any(cell in reachable for cell in run),
            "ends": terminals,
        })

    room_of: Dict[Cell, str] = {}
    rooms: List[Dict[str, Any]] = []
    for group in _components(room_cells, open_adj):
        room_id = f"M{len(rooms)}"
        for cell in group:
            room_of[cell] = room_id
        rooms.append({
            "id": room_id,
            "cells": [[r, c] for r, c in group],
            "size": len(group),
            "doors": [[r, c, d.label] for r, c in group for d in open_dirs[r, c]
                      if (r + d.delta[0], c + d.delta[1]) not in room_cells],
        })

    # Border edges: a confirmed opening is an exit candidate; an unobserved one may still be.
    exit_candidates: List[Dict[str, Any]] = []
    unknown_border: List[List[Any]] = []
    for r, c in cells:
        for direction in _DIRS:
            dr, dc = direction.delta
            if maze_map.is_inside(r + dr, c + dc):
                continue
            state, _confidence = maze_map.get_wall(r, c, direction)
            if state == WallState.OPEN:
                exit_candidates.append({
                    "cell": [r, c], "side": direction.label,
                    "reachable": None if reachable is None else (r, c) in reachable,
                })
            elif state == WallState.UNKNOWN:
                unknown_border.append([r, c, direction.label])

    # Regions outside the reachable set. Unknown regions: unexplored cells that an UNKNOWN edge
    # might still connect to it. Unreachable regions: sealed off by confirmed walls only.
    region_of: Dict[Cell, str] = {}
    region_kind: Dict[Cell, str] = {}
    regions: List[Dict[str, Any]] = []
    if reachable is not None:
        for index, group in enumerate(unknown_regions):
            region_id = f"U{index}"
            group_set = set(group)
            doors = [[r, c, d.label] for r, c in sorted(reachable) for d in unknown_dirs[r, c]
                     if (r + d.delta[0], c + d.delta[1]) in group_set]
            for cell in group:
                region_of[cell] = region_id
                region_kind[cell] = "unknown"
            regions.append({
                "id": region_id, "kind": "unknown", "size": len(group),
                "cells": [[r, c] for r, c in group],
                "known_cells": sum(parts[cell] != PART_UNKNOWN for cell in group),
                "doors": doors,
                "frontier_cells": [[r, c] for r, c in sorted({(door[0], door[1]) for door in doors})],
            })
        for index, group in enumerate(unreachable_regions):
            region_id = f"X{index}"
            group_set = set(group)
            for cell in group:
                region_of[cell] = region_id
                region_kind[cell] = "unreachable"
            regions.append({
                "id": region_id, "kind": "unreachable", "size": len(group),
                "cells": [[r, c] for r, c in group],
                "known_cells": sum(parts[cell] != PART_UNKNOWN for cell in group),
                "open_edges": sum(n in group_set for cell in group for n in open_adj[cell]) // 2,
                "sealing_walls": [[r, c, d.label] for r, c in sorted(reachable)
                                  for d in wall_dirs[r, c]
                                  if (r + d.delta[0], c + d.delta[1]) in group_set],
            })

    cell_records: Dict[str, Any] = {}
    for r, c in cells:
        cell = (r, c)
        cell_records[f"{r},{c}"] = {
            "part": parts[cell],
            "edges": edge_states[cell],
            "open": len(open_dirs[cell]),
            "wall": len(wall_dirs[cell]),
            "unknown": len(unknown_dirs[cell]),
            "open_dirs": [d.label for d in open_dirs[cell]],
            "unknown_dirs": [d.label for d in unknown_dirs[cell]],
            # True when all four edges are observed; only then is the type final (a room is final
            # earlier: its open block is confirmed even when an outer edge is still unobserved).
            "edges_known": not unknown_dirs[cell],
            "possible": possible.get(cell),
            "at_least": at_least.get(cell),
            "reachable": None if reachable is None else cell in reachable,
            "dist_from_root": distance.get(cell) if reachable is not None else None,
            "region": region_of.get(cell, "R") if reachable is not None else None,
            "region_kind": region_kind.get(cell, "reachable") if reachable is not None else None,
            "on_loop": cell in on_loop,
            "branch_cells": beyond.get(cell),
            "chain": chain_of.get(cell),
            "room": room_of.get(cell),
        }

    counts = {part: 0 for part in _SHORT}
    for cell in cells:
        counts[parts[cell]] += 1
    reachable_frontiers = None if reachable is None else sum(
        parts[cell] == PART_FRONTIER for cell in reachable)
    summary: Dict[str, Any] = {
        "cells": height * width,
        "known_cells": height * width - counts[PART_UNKNOWN],
        "dead_end": counts[PART_DEAD_END],
        "corridor": counts[PART_CORRIDOR],
        "corner": counts[PART_CORNER],
        "junction3": counts[PART_JUNCTION3],
        "junction4": counts[PART_JUNCTION4],
        "room": counts[PART_ROOM],
        "frontier": counts[PART_FRONTIER],
        "isolated": counts[PART_ISOLATED],
        "unknown": counts[PART_UNKNOWN],
        "reachable_cells": None if reachable is None else len(reachable),
        "frontier_reachable": reachable_frontiers,
        "explored_fraction": (None if reachable is None
                              else round(len(reachable) / float(height * width), 4)),
        # Nothing left to learn from the root: no reachable cell has an UNKNOWN edge (not even an
        # unobserved outer-wall edge, which could be an exit) and no UNKNOWN edge leaves the set.
        "fully_explored": None if reachable is None else (
            not any(unknown_dirs[cell] for cell in reachable) and not unknown_regions),
        "chains": len(chains),
        "loops": len(loops),
        "rooms": len(rooms),
        "exit_candidates": len(exit_candidates),
        "unknown_border_edges": len(unknown_border),
        "unknown_regions": len(unknown_regions),
        "unreachable_regions": len(unreachable_regions),
    }
    return {
        "schema": _SCHEMA,
        "rows": height,
        "cols": width,
        "known_border": bool(getattr(maze_map, "known_border", True)),
        "root": None if root is None else [root[0], root[1]],
        "summary": summary,
        "cells": cell_records,
        # label_grid[r][c]: row 0 is the south edge of the maze, NORTH is +r.
        "label_grid": [[_SHORT[parts[r, c]] for c in range(width)] for r in range(height)],
        "chains": chains,
        "rooms": rooms,
        "loops": loops,
        "exit_candidates": exit_candidates,
        "unknown_border_edges": unknown_border,
        "regions": regions,
    }


def part_at(analysis: Dict[str, Any], r: int, c: int) -> Optional[Dict[str, Any]]:
    """The cell record of ``(r, c)`` in a ``label_parts`` result, or None when outside the maze."""
    return analysis["cells"].get(f"{int(r)},{int(c)}")


def render_ascii(analysis: Dict[str, Any]) -> str:
    """Text sketch of a ``label_parts`` result, north on top and one letter per cell.

    Same shape as the input sketches of the tests: ``---`` / ``|`` wall, blank open, ``...`` /
    ``.`` unknown, ``@`` the root. ``build``-style readers can therefore rebuild the map from it.
    """
    records = analysis["cells"]
    grid = analysis["label_grid"]
    height, width = analysis["rows"], analysis["cols"]
    root = analysis["root"]
    lines: List[str] = []

    def edge(r: int, c: int, label: str) -> str:
        return records[f"{r},{c}"]["edges"][label]

    def horizontal(r: int, c: int, label: str) -> str:
        state = edge(r, c, label)
        return "---" if state == "WALL" else "   " if state == "OPEN" else "..."

    def vertical(r: int, c: int, label: str) -> str:
        state = edge(r, c, label)
        return "|" if state == "WALL" else " " if state == "OPEN" else "."

    for r in range(height - 1, -1, -1):
        lines.append("".join("+" + horizontal(r, c, "N") for c in range(width)) + "+")
        row = ""
        for c in range(width):
            mark = "@" if root == [r, c] else grid[r][c]
            row += vertical(r, c, "W") + " " + mark + " "
        lines.append(row + vertical(r, width - 1, "E"))
    lines.append("".join("+" + horizontal(0, c, "S") for c in range(width)) + "+")
    return "\n".join(lines)


def maze_map_from_occupancy(grid: Dict[str, Any], rows: int, cols: int) -> Optional[MazeMap]:
    """Rebuild the edge lattice from a ``/map`` OccupancyGrid rendered by ``export_occupancy_grid``.

    The exporter draws every edge as a strip (100 wall, 0 open, -1 unknown); one sample in the
    middle of each strip, away from the posts where strips cross, reads the edge back exactly.
    Returns None when the grid is not a maze lattice of ``rows`` x ``cols`` cells (a placeholder
    map, or a grid with no walls at all), so callers never get invented parts.
    """
    try:
        width, height = int(grid["width"]), int(grid["height"])
        data = grid["data"]
        rows, cols = int(rows), int(cols)
    except (KeyError, TypeError, ValueError):
        return None
    if rows < 1 or cols < 1 or width < 1 or height < 1 or len(data) != width * height:
        return None
    # export_occupancy_grid: width = cols * cells_per_block + wall_cells (same for the height).
    geometry = None
    for wall_cells in range(1, min(width // (cols + 1), height // (rows + 1)) + 1):
        if (width - wall_cells) % cols or (height - wall_cells) % rows:
            continue
        per_block = (width - wall_cells) // cols
        if per_block == (height - wall_cells) // rows and per_block >= wall_cells + 1:
            geometry = per_block, wall_cells
            break
    if geometry is None:
        return None
    per_block, wall_cells = geometry
    offset = (wall_cells + per_block - 1) // 2

    def sample(x: int, y: int) -> WallState:
        value = data[y * width + x]
        if value > 50:
            return WallState.WALL
        return WallState.OPEN if value == 0 else WallState.UNKNOWN

    maze = MazeMap(rows, cols, known_border=False)
    for r in range(rows + 1):
        for c in range(cols):
            state = sample(c * per_block + offset, r * per_block)
            if r < rows:
                maze.set_wall(r, c, Direction.SOUTH, state, confidence=0.0 if state == WallState.UNKNOWN else 1.0)
            else:
                maze.set_wall(rows - 1, c, Direction.NORTH, state, confidence=0.0 if state == WallState.UNKNOWN else 1.0)
    for r in range(rows):
        for c in range(cols + 1):
            state = sample(c * per_block, r * per_block + offset)
            if c < cols:
                maze.set_wall(r, c, Direction.WEST, state, confidence=0.0 if state == WallState.UNKNOWN else 1.0)
            else:
                maze.set_wall(r, cols - 1, Direction.EAST, state, confidence=0.0 if state == WallState.UNKNOWN else 1.0)

    stats = maze.get_stats()
    if stats["wall_edges"] == 0 and stats["unknown_edges"] == 0:
        return None      # every edge "open": a blank placeholder, not a maze
    border_open = all(
        maze.get_wall_state(r, c, d) == WallState.OPEN
        for r in range(rows) for c in range(cols) for d in maze.border_edges(r, c)
    )
    if border_open:
        return None      # no outer wall at all (neither confirmed nor unobserved): not a lattice
    maze.known_border = all(
        maze.get_wall_state(r, c, d) == WallState.WALL
        for r in range(rows) for c in range(cols) for d in maze.border_edges(r, c)
    )
    return maze


def _normalise_pose(pose: Any) -> Optional[Dict[str, Any]]:
    """Accept the bridge's pose dict, a Pose, or a (row, col[, heading]) tuple."""
    if pose is None:
        return None
    known, inside = True, True
    if isinstance(pose, Pose):
        row, col, heading = pose.r, pose.c, pose.heading
    elif isinstance(pose, dict):
        row, col = pose.get("row", pose.get("r")), pose.get("col", pose.get("c"))
        heading = pose.get("heading", pose.get("h"))
        known = bool(pose.get("pose_known", True)) and not bool(pose.get("pose_provisional", False))
        inside = bool(pose.get("inside_maze", True))
    elif isinstance(pose, (tuple, list)) and 2 <= len(pose) <= 3:
        row, col = pose[0], pose[1]
        heading = pose[2] if len(pose) == 3 else None
    else:
        return None
    try:
        row, col = int(row), int(col)
    except (TypeError, ValueError):
        return None
    if heading is not None and not isinstance(heading, Direction):
        try:
            text = str(heading).strip()
            heading = Direction(int(text) % 4) if text.lstrip("-+").isdigit() else Direction.from_str(text)
        except ValueError:
            heading = None
    return {"row": row, "col": col, "heading": heading, "known": known, "inside": inside}


def _join(items: Sequence[str]) -> str:
    if len(items) <= 1:
        return "".join(items)
    return ", ".join(items[:-1]) + " and " + items[-1]


def _names(labels: Sequence[str], heading: Optional[Direction]) -> List[str]:
    """Absolute direction names, each with the robot-relative side when the heading is known."""
    out = []
    for label in labels:
        direction = Direction.from_str(label)
        if heading is None:
            out.append(direction.name.lower())
        else:
            out.append(f"{direction.name.lower()} ({_RELATIVE[(int(direction) - int(heading)) % 4]})")
    return out


def _describe_cell(record: Dict[str, Any], heading: Optional[Direction]) -> str:
    part = record["part"]
    opened = _names(record["open_dirs"], heading)
    unknown = _names(record["unknown_dirs"], heading)
    walls = _names([label for label, state in record["edges"].items() if state == "WALL"], heading)
    if part == PART_DEAD_END:
        return f"Dead end: the only way out is {_join(opened)}."
    if part == PART_CORRIDOR:
        return f"Straight corridor: open {_join(opened)}; walls {_join(walls)}."
    if part == PART_CORNER:
        return f"Corner: the passage turns between {_join(opened)}."
    if part == PART_JUNCTION3:
        return f"T-junction with three openings: {_join(opened)}."
    if part == PART_JUNCTION4:
        return "Four-way crossroad: open in every direction."
    if part == PART_ROOM:
        return "Open room: the walls around here form a wider open area, not a passage."
    if part == PART_ISOLATED:
        return "Sealed cell: four confirmed walls and no passage."
    if part == PART_UNKNOWN:
        return "Unknown cell: no edge here has been observed yet."
    settled = "" if not opened else f" It is at least a {_FRIENDLY[record['at_least']]}"
    return (f"Not settled yet: {len(unknown)} edge{'s' if len(unknown) != 1 else ''} still unobserved "
            f"({_join(unknown)}).{settled}; it could still turn out to be "
            f"{_join([_FRIENDLY[kind] for kind in record['possible']])}.")


def describe(map_or_payload: Any, pose: Any = None, root: Optional[Cell] = None) -> Dict[str, Any]:
    """Answer "what part of the maze is the robot in?" in agent-friendly JSON types.

    ``map_or_payload`` is a MazeMap, or the bridge payload ``{"rows", "cols", "pose", "map"}``
    where ``map`` is the brain's ``/map`` OccupancyGrid. ``pose`` may be passed separately
    (Pose, ``(row, col[, heading])`` or a pose dict); the payload's pose is used otherwise.
    Reachability is measured from the robot's cell (or ``root``), so ``frontier`` lists the
    unexplored cells by travel distance and ``exit_candidates`` says which exits can be driven to.

    Always returns a dict. ``available`` is False, with a ``reason``, when the map is missing or
    is not a readable maze lattice; ``part`` is ``unknown`` when the robot's own cell is not
    trusted. Never raises on bad input and never invents structure.
    """
    if isinstance(map_or_payload, MazeMap):
        maze_map = map_or_payload
    elif isinstance(map_or_payload, dict):
        if pose is None:
            pose = map_or_payload.get("pose")
        grid = map_or_payload.get("map")
        maze_map = None
        if not isinstance(grid, dict) or "data" not in grid:
            return {"available": False, "part": PART_UNKNOWN, "reason": "no map data yet"}
        try:
            rows, cols = int(map_or_payload["rows"]), int(map_or_payload["cols"])
        except (KeyError, TypeError, ValueError):
            return {"available": False, "part": PART_UNKNOWN, "reason": "maze size is unknown"}
        maze_map = maze_map_from_occupancy(grid, rows, cols)
        if maze_map is None:
            return {"available": False, "part": PART_UNKNOWN,
                    "reason": "the map is not a readable maze lattice (placeholder or no walls yet)"}
    else:
        return {"available": False, "part": PART_UNKNOWN,
                "reason": f"expected a MazeMap or a map payload, got {type(map_or_payload).__name__}"}

    where = _normalise_pose(pose)
    here: Optional[Cell] = None
    if where is not None and where["known"] and where["inside"] and maze_map.is_inside(where["row"], where["col"]):
        here = where["row"], where["col"]
    if root is None:
        root = here
    elif not maze_map.is_inside(*root):
        return {"available": False, "part": PART_UNKNOWN, "reason": f"root {tuple(root)} is outside the maze"}
    analysis = label_parts(maze_map, root)

    out: Dict[str, Any] = {"available": True, "rows": maze_map.height, "cols": maze_map.width}
    out["pose"] = None if where is None else {
        "row": where["row"], "col": where["col"],
        "heading": None if where["heading"] is None else where["heading"].name,
        "known": where["known"], "inside_maze": where["inside"],
    }
    if here is None:
        if where is not None and not where["inside"]:
            out["part"] = "outside"
            out["description"] = "The robot is outside the maze."
        else:
            out["part"] = PART_UNKNOWN
            out["description"] = ("The robot's own cell is not known, so the part it is in cannot be named.")
    else:
        record = part_at(analysis, *here)
        assert record is not None
        out["part"] = record["part"]
        out["description"] = _describe_cell(record, where["heading"])
        out["edges"] = record["edges"]
        if record["possible"] is not None:
            out["possible"] = record["possible"]
        out["open_directions"] = record["open_dirs"]
        out["unknown_directions"] = record["unknown_dirs"]
        out["on_loop"] = record["on_loop"]
        out["cells_from_start"] = record["dist_from_root"]
        chain = next((c for c in analysis["chains"] if c["id"] == record["chain"]), None)
        if chain is not None:
            out["chain"] = {"length": chain["length"], "turns": chain["turns"], "closed": chain["closed"],
                            "ends": [end["part"] for end in chain["ends"]]}
        if record["room"] is not None:
            room = next(r for r in analysis["rooms"] if r["id"] == record["room"])
            out["room"] = {"cells": room["size"], "doors": len(room["doors"])}

    out["summary"] = analysis["summary"]
    # Unexplored cells the robot can stand in (reachable ones whenever reachability is known),
    # nearest first.
    frontier = []
    for key, record in analysis["cells"].items():
        if record["part"] == PART_FRONTIER and record["reachable"] is not False:
            r, c = (int(value) for value in key.split(","))
            frontier.append((r, c, record))
    if root is not None:
        frontier.sort(key=lambda item: (item[2]["dist_from_root"], item[0], item[1]))
    else:
        frontier.sort(key=lambda item: (item[0], item[1]))
    out["frontier"] = [{
        "cell": [r, c], "unknown": record["unknown_dirs"], "distance": record["dist_from_root"],
    } for r, c, record in frontier[:8]]
    out["frontier_total"] = len(frontier)
    out["exit_candidates"] = [{
        "cell": list(candidate["cell"]), "side": candidate["side"], "reachable": candidate["reachable"],
    } for candidate in analysis["exit_candidates"]]
    out["regions"] = [{
        "kind": region["kind"], "cells": region["size"],
        "doors": len(region.get("doors", [])), "sealing_walls": len(region.get("sealing_walls", [])),
    } for region in analysis["regions"]][:6]
    return out
