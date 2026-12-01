"""
echomaze_brain.core.maze_map
~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Grid representation with consistent shared edges and Bayesian / majority-vote
wall confidence tracking.
"""

from __future__ import annotations
from dataclasses import dataclass
from typing import Tuple, Dict, List, Optional, Any
from .types import Direction, WallState, Pose, CellObservation


@dataclass
class EdgeData:
    """Internal state for a single shared wall edge."""
    state: WallState = WallState.UNKNOWN
    confidence: float = 0.0
    wall_votes: int = 0
    open_votes: int = 0

    def record_observation(self, is_wall: bool, weight: int = 1) -> bool:
        """
        Record observation and update state via majority vote and confidence.
        Returns True if the state changed.
        """
        if is_wall:
            self.wall_votes += weight
        else:
            self.open_votes += weight

        total = self.wall_votes + self.open_votes
        if total == 0:
            return False

        old_state = self.state
        if self.wall_votes > self.open_votes:
            self.state = WallState.WALL
            self.confidence = float(self.wall_votes) / float(total)
        elif self.open_votes > self.wall_votes:
            self.state = WallState.OPEN
            self.confidence = float(self.open_votes) / float(total)
        else:
            self.state = WallState.UNKNOWN
            self.confidence = 0.5

        return self.state != old_state


class MazeMap:
    """
    Consistent N x M maze map with shared edges.
    Height = N rows (0 to N-1, North is +r).
    Width = M cols (0 to M-1, East is +c).
    """

    def __init__(self, height: int, width: int, known_border: bool = True):
        """
        known_border=True (default): the outer border is pre-seeded as known walls.
        known_border=False: the border starts UNKNOWN so a gap (maze exit) can be
        detected by observation; it is never treated as passable by planners.
        """
        if height < 1 or width < 1:
            raise ValueError(f"Invalid maze dimensions: {height}x{width}")
        self.height = height
        self.width = width
        self.known_border = known_border

        # Horizontal walls: shape (height + 1, width)
        # h_walls[r][c] is the wall on South of cell (r, c), or North of (r-1, c)
        self._h_walls: List[List[EdgeData]] = [
            [EdgeData() for _ in range(width)] for _ in range(height + 1)
        ]

        # Vertical walls: shape (height, width + 1)
        # v_walls[r][c] is the wall on West of cell (r, c), or East of (r, c-1)
        self._v_walls: List[List[EdgeData]] = [
            [EdgeData() for _ in range(width + 1)] for _ in range(height)
        ]

        if not known_border:
            return

        # Mark outer boundaries as known WALL with confidence 1.0
        # South boundary (r = 0) and North boundary (r = height)
        for c in range(width):
            self._h_walls[0][c] = EdgeData(
                state=WallState.WALL, confidence=1.0, wall_votes=100, open_votes=0
            )
            self._h_walls[height][c] = EdgeData(
                state=WallState.WALL, confidence=1.0, wall_votes=100, open_votes=0
            )

        # West boundary (c = 0) and East boundary (c = width)
        for r in range(height):
            self._v_walls[r][0] = EdgeData(
                state=WallState.WALL, confidence=1.0, wall_votes=100, open_votes=0
            )
            self._v_walls[r][width] = EdgeData(
                state=WallState.WALL, confidence=1.0, wall_votes=100, open_votes=0
            )

    def _get_edge_ref(self, r: int, c: int, direction: Direction) -> EdgeData:
        """Internal helper to locate the unique EdgeData for (r, c, direction)."""
        if not (0 <= r < self.height and 0 <= c < self.width):
            raise IndexError(f"Cell ({r}, {c}) out of bounds ({self.height}x{self.width})")

        if direction == Direction.NORTH:
            return self._h_walls[r + 1][c]
        elif direction == Direction.SOUTH:
            return self._h_walls[r][c]
        elif direction == Direction.EAST:
            return self._v_walls[r][c + 1]
        elif direction == Direction.WEST:
            return self._v_walls[r][c]
        raise RuntimeError("Unreachable")

    def get_wall(self, r: int, c: int, direction: Direction) -> Tuple[WallState, float]:
        """Returns (state, confidence) for the specified edge."""
        edge = self._get_edge_ref(r, c, direction)
        return edge.state, edge.confidence

    def get_wall_state(self, r: int, c: int, direction: Direction) -> WallState:
        """Returns just the WallState for the specified edge."""
        return self._get_edge_ref(r, c, direction).state

    def set_wall(
        self,
        r: int,
        c: int,
        direction: Direction,
        state: WallState,
        confidence: float = 1.0,
    ) -> None:
        """Explicitly set an edge state and confidence."""
        edge = self._get_edge_ref(r, c, direction)
        edge.state = state
        edge.confidence = confidence
        if state == WallState.WALL:
            edge.wall_votes = max(edge.wall_votes, 20)
            edge.open_votes = 0
        elif state == WallState.OPEN:
            edge.open_votes = max(edge.open_votes, 20)
            edge.wall_votes = 0

    def is_passable(
        self, r: int, c: int, direction: Direction, treat_unknown_as_open: bool = False
    ) -> bool:
        """
        True if the robot can traverse from (r, c) in direction.
        Checks both edge state and grid boundaries.
        """
        dr, dc = direction.delta
        nr, nc = r + dr, c + dc
        if not (0 <= nr < self.height and 0 <= nc < self.width):
            return False

        state, _ = self.get_wall(r, c, direction)
        return state.is_passable(treat_unknown_as_open)

    def get_neighbors(
        self, r: int, c: int, treat_unknown_as_open: bool = False
    ) -> List[Tuple[int, int, Direction]]:
        """
        Returns list of accessible neighbors (nr, nc, direction).
        """
        neighbors = []
        for direction in (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST):
            if self.is_passable(r, c, direction, treat_unknown_as_open):
                dr, dc = direction.delta
                neighbors.append((r + dr, c + dc, direction))
        return neighbors

    def update_from_observation(
        self, pose: Pose, obs: CellObservation
    ) -> Dict[str, Any]:
        """
        Update map walls from cell observation (walls dict with 'L', 'F', 'R', optional 'B').
        Returns summary of changes and any strong contradictions detected.
        """
        r, c, heading = pose.r, pose.c, pose.heading
        changed_edges = []
        conflicts = []

        for rel_key, is_wall in obs.walls.items():
            if is_wall is None:
                continue  # UNKNOWN side = no evidence
            abs_dir = heading.relative_to_absolute(rel_key)
            edge = self._get_edge_ref(r, c, abs_dir)
            old_state = edge.state
            old_conf = edge.confidence

            # Boundary check contradiction: if an outer boundary is observed open
            dr, dc = abs_dir.delta
            nr, nc = r + dr, c + dc
            is_boundary = not (0 <= nr < self.height and 0 <= nc < self.width)
            if is_boundary and not is_wall and self.known_border:
                conflicts.append({
                    "r": r, "c": c, "dir": abs_dir.label,
                    "reason": "Observed open on outer maze boundary"
                })

            # Check if strongly contradicts established knowledge
            if old_conf >= 0.8 and (
                (old_state == WallState.WALL and not is_wall) or
                (old_state == WallState.OPEN and is_wall)
            ):
                conflicts.append({
                    "r": r, "c": c, "dir": abs_dir.label,
                    "old_state": old_state.name,
                    "obs_wall": is_wall,
                    "confidence": old_conf
                })

            # Update vote with observation confidence
            weight = max(1, int(round(obs.confidence * 2)))
            state_changed = edge.record_observation(is_wall, weight=weight)
            if state_changed:
                changed_edges.append((r, c, abs_dir, edge.state))

        return {
            "changed_edges": changed_edges,
            "conflicts": conflicts,
            "num_conflicts": len(conflicts),
        }

    def is_inside(self, r: int, c: int) -> bool:
        return 0 <= r < self.height and 0 <= c < self.width

    def border_edges(self, r: int, c: int) -> List[Direction]:
        """Directions of cell (r, c) whose edge lies on the outer border."""
        out = []
        for d in (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST):
            dr, dc = d.delta
            if not self.is_inside(r + dr, c + dc):
                out.append(d)
        return out

    def add_wall_evidence(self, r: int, c: int, direction: Direction, is_wall: bool, weight: int = 2) -> None:
        """Add evidence for one edge without an observation (e.g. a FWD stopped by an obstacle)."""
        self._get_edge_ref(r, c, direction).record_observation(is_wall, weight=weight)

    def get_stats(self) -> Dict[str, int]:
        """Counts of unknown, open, and wall edges (including outer boundary)."""
        unknown_count = 0
        open_count = 0
        wall_count = 0

        # Count h_walls
        for row in self._h_walls:
            for edge in row:
                if edge.state == WallState.UNKNOWN:
                    unknown_count += 1
                elif edge.state == WallState.OPEN:
                    open_count += 1
                elif edge.state == WallState.WALL:
                    wall_count += 1

        # Count v_walls
        for row in self._v_walls:
            for edge in row:
                if edge.state == WallState.UNKNOWN:
                    unknown_count += 1
                elif edge.state == WallState.OPEN:
                    open_count += 1
                elif edge.state == WallState.WALL:
                    wall_count += 1

        total = unknown_count + open_count + wall_count
        return {
            "total_edges": total,
            "unknown_edges": unknown_count,
            "open_edges": open_count,
            "wall_edges": wall_count,
        }

    def copy(self) -> MazeMap:
        """Deep copy of the maze map."""
        new_map = MazeMap(self.height, self.width, known_border=self.known_border)
        for r in range(self.height + 1):
            for c in range(self.width):
                e = self._h_walls[r][c]
                new_map._h_walls[r][c] = EdgeData(
                    state=e.state, confidence=e.confidence,
                    wall_votes=e.wall_votes, open_votes=e.open_votes
                )
        for r in range(self.height):
            for c in range(self.width + 1):
                e = self._v_walls[r][c]
                new_map._v_walls[r][c] = EdgeData(
                    state=e.state, confidence=e.confidence,
                    wall_votes=e.wall_votes, open_votes=e.open_votes
                )
        return new_map
