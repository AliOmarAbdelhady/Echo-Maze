"""
echomaze_brain.core.pose_tracker
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Tracks robot cell pose from primitive results and flags lost state on strong
map contradictions.
"""

from __future__ import annotations
from typing import Optional, List, Tuple
from .types import Pose, Direction, Primitive, CellObservation, WallState
from .maze_map import MazeMap


class PoseTracker:
    """
    Maintains estimated robot pose in cell coordinates (r, c) and cardinal heading.
    Updates pose deterministically on primitive completion.
    Detects when sensor observations strongly contradict the map ('lost' state).
    """

    def __init__(
        self,
        initial_pose: Optional[Pose] = None,
        conflict_threshold: float = 3.0,
    ):
        self.pose = initial_pose if initial_pose is not None else Pose(0, 0, Direction.NORTH)
        self.conflict_threshold = conflict_threshold
        self.conflict_score = 0.0
        self.is_lost = False
        self.history: List[Tuple[Pose, str]] = [(self.pose, "INIT")]

    @property
    def r(self) -> int:
        return self.pose.r

    @property
    def c(self) -> int:
        return self.pose.c

    @property
    def heading(self) -> Direction:
        return self.pose.heading

    def on_primitive_done(self, primitive: Primitive | str, count: int = 1) -> Pose:
        """
        Advance pose based on completed primitive motion.
        """
        if isinstance(primitive, str):
            primitive = Primitive(primitive)

        if primitive == Primitive.FWD_CELL:
            self.pose = self.pose.forward(count)
        elif primitive == Primitive.TURN_L90:
            for _ in range(count % 4):
                self.pose = self.pose.turn_left()
        elif primitive == Primitive.TURN_R90:
            for _ in range(count % 4):
                self.pose = self.pose.turn_right()
        elif primitive == Primitive.TURN_180:
            for _ in range(count % 2):
                self.pose = self.pose.turn_180()

        self.history.append((self.pose, str(primitive)))
        return self.pose

    execute_primitive = on_primitive_done

    def validate_observation(
        self, maze_map: MazeMap, obs: CellObservation
    ) -> bool:
        """
        Validate observation against the current map.
        Updates conflict_score. Returns True if consistent, False if lost.
        """
        for rel_key, is_wall in obs.walls.items():
            if is_wall is None:
                continue  # UNKNOWN side
            abs_dir = self.pose.heading.relative_to_absolute(rel_key)

            # Check boundary contradiction
            dr, dc = abs_dir.delta
            nr, nc = self.pose.r + dr, self.pose.c + dc
            is_outside = not (0 <= nr < maze_map.height and 0 <= nc < maze_map.width)

            if is_outside and not is_wall and not getattr(maze_map, "known_border", True):
                continue  # border is under investigation: an open edge may be the exit
            if is_outside and not is_wall:
                # Contradiction: saw open towards outer boundary
                self.conflict_score += 1.5
            elif not is_outside:
                wall_state, confidence = maze_map.get_wall(self.pose.r, self.pose.c, abs_dir)
                if confidence >= 0.8:
                    if wall_state == WallState.WALL and not is_wall:
                        self.conflict_score += 1.0 * confidence
                    elif wall_state == WallState.OPEN and is_wall:
                        self.conflict_score += 1.0 * confidence
                    else:
                        # Matches confirmed state: decay conflict score
                        self.conflict_score = max(0.0, self.conflict_score - 0.2)

        if self.conflict_score >= self.conflict_threshold:
            self.is_lost = True

        return not self.is_lost

    def set_pose(self, pose: Pose) -> None:
        """Force set pose (e.g. after relocalizing)."""
        self.pose = pose
        self.conflict_score = 0.0
        self.is_lost = False
        self.history.append((self.pose, "FORCE_SET"))

    def reset_lost(self) -> None:
        """Clear lost flag and reset conflict score."""
        self.conflict_score = 0.0
        self.is_lost = False
