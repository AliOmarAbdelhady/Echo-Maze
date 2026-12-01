"""
echomaze_brain.core.flood_fill
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Breadth-first search / flood-fill distance calculations for micromouse maze solving.
"""

from __future__ import annotations
from collections import deque
from typing import Set, Tuple, Dict, List, Optional
from .types import Direction
from .maze_map import MazeMap

INF = 1_000_000_000


def flood_fill(
    maze_map: MazeMap,
    targets: Set[Tuple[int, int]],
    treat_unknown_as_open: bool = True,
) -> Dict[Tuple[int, int], int]:
    """
    Compute shortest distance from every cell in the maze to the nearest target.
    Passability of edges is determined by treat_unknown_as_open:
      True  -> UNKNOWN and OPEN edges are passable (optimistic exploration)
      False -> only confirmed OPEN edges are passable (known-path evaluation)
    """
    height, width = maze_map.height, maze_map.width
    distances: Dict[Tuple[int, int], int] = {}

    for r in range(height):
        for c in range(width):
            distances[(r, c)] = INF

    queue = deque()
    for tr, tc in targets:
        if 0 <= tr < height and 0 <= tc < width:
            distances[(tr, tc)] = 0
            queue.append((tr, tc))

    while queue:
        curr_r, curr_c = queue.popleft()
        curr_dist = distances[(curr_r, curr_c)]

        for nr, nc, _ in maze_map.get_neighbors(curr_r, curr_c, treat_unknown_as_open):
            if distances[(nr, nc)] > curr_dist + 1:
                distances[(nr, nc)] = curr_dist + 1
                queue.append((nr, nc))

    return distances


def find_shortest_path(
    maze_map: MazeMap,
    start: Tuple[int, int],
    targets: Set[Tuple[int, int]],
    treat_unknown_as_open: bool = True,
) -> Optional[List[Tuple[int, int]]]:
    """
    Find shortest cell path from start to nearest target.
    Returns list of (r, c) tuples, or None if no path exists.
    """
    if start in targets:
        return [start]

    distances = flood_fill(maze_map, targets, treat_unknown_as_open)
    if distances.get(start, INF) == INF:
        return None

    path = [start]
    curr = start

    # Follow gradient of strictly decreasing distances
    visited = {start}
    while curr not in targets:
        r, c = curr
        curr_dist = distances[curr]
        best_neighbor = None
        best_dist = curr_dist

        # Pick neighbor with lowest distance
        for nr, nc, _ in maze_map.get_neighbors(r, c, treat_unknown_as_open):
            if (nr, nc) not in visited:
                d = distances.get((nr, nc), INF)
                if d < best_dist:
                    best_dist = d
                    best_neighbor = (nr, nc)

        if best_neighbor is None or best_dist >= curr_dist:
            # Fallback tie-breaker if equal distance
            for nr, nc, _ in maze_map.get_neighbors(r, c, treat_unknown_as_open):
                d = distances.get((nr, nc), INF)
                if d < curr_dist:
                    best_neighbor = (nr, nc)
                    break

        if best_neighbor is None:
            return None

        path.append(best_neighbor)
        visited.add(best_neighbor)
        curr = best_neighbor

    return path
