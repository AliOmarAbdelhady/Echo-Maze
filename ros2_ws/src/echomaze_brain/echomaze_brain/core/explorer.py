"""
echomaze_brain.core.explorer
~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Micromouse flood-fill autonomous maze explorer with shortest-path proof.
Treats UNKNOWN as open, re-floods on wall changes, and continues exploration
until no unknown edge could possibly yield a shorter start->goal path.
"""

from __future__ import annotations
from enum import StrEnum
from typing import Set, Tuple, Dict, List, Optional
from .types import Direction, Primitive, PlannedAction, Pose, CellObservation, GoalConfig
from .maze_map import MazeMap
from .pose_tracker import PoseTracker
from .flood_fill import flood_fill, find_shortest_path, INF


class ExplorationStatus(StrEnum):
    EXPLORING_TO_GOAL = "EXPLORING_TO_GOAL"
    EXPLORING_SHORTCUTS = "EXPLORING_SHORTCUTS"
    RETURNING_TO_START = "RETURNING_TO_START"
    PROVEN = "PROVEN"
    UNREACHABLE_GOAL = "UNREACHABLE_GOAL"
    LOST = "LOST"
    HALTED = "HALTED"


class Explorer:
    """
    Autonomous Micromouse Explorer with mathematical shortest path proof.
    """

    def __init__(
        self,
        maze_map: MazeMap,
        goal_config: GoalConfig,
        start_pose: Optional[Pose] = None,
    ):
        self.map = maze_map
        self.goal = goal_config
        self.start_cell = (start_pose.r, start_pose.c) if start_pose else (0, 0)
        self.tracker = PoseTracker(start_pose if start_pose else Pose(0, 0, Direction.NORTH))
        self.status = ExplorationStatus.EXPLORING_TO_GOAL

        # Statistics
        self.steps_count = 0
        self.turns_count = 0
        self.cells_visited: Set[Tuple[int, int]] = {self.start_cell}
        self.best_known_path: Optional[List[Tuple[int, int]]] = None
        self.proven_shortest_path: Optional[List[Tuple[int, int]]] = None

    @property
    def pose(self) -> Pose:
        return self.tracker.pose

    @property
    def is_lost(self) -> bool:
        return self.tracker.is_lost

    def is_shortest_path_proven(self) -> bool:
        """
        Check if the start->goal path is mathematically proven.
        Proven when:
          D_known == D_opt (no remaining unknown edge could make it shorter)
          and D_known < INF.
        """
        d_known = find_shortest_path(
            self.map, self.start_cell, self.goal.target_cells, treat_unknown_as_open=False
        )
        d_opt = find_shortest_path(
            self.map, self.start_cell, self.goal.target_cells, treat_unknown_as_open=True
        )

        if d_known is None or d_opt is None:
            return False

        if len(d_known) == len(d_opt):
            self.best_known_path = d_known
            self.proven_shortest_path = d_known
            return True

        self.best_known_path = d_known
        return False

    def get_next_action(self, obs: CellObservation) -> PlannedAction:
        """
        Processes observation, updates map, and returns next single-step primitive.
        """
        # Validate observation for lost detection
        consistent = self.tracker.validate_observation(self.map, obs)
        if not consistent:
            self.status = ExplorationStatus.LOST
            return PlannedAction(Primitive.HALT)

        # Update map with new observation
        self.map.update_from_observation(self.pose, obs)
        self.cells_visited.add((self.pose.r, self.pose.c))

        curr_cell = (self.pose.r, self.pose.c)

        # Check if shortest path is proven
        proven = self.is_shortest_path_proven()

        if proven:
            if curr_cell == self.start_cell:
                self.status = ExplorationStatus.PROVEN
                return PlannedAction(Primitive.HALT)
            else:
                self.status = ExplorationStatus.RETURNING_TO_START
                target_cells = {self.start_cell}
                treat_unknown = False
        else:
            if self.status in (
                ExplorationStatus.EXPLORING_TO_GOAL,
                ExplorationStatus.EXPLORING_SHORTCUTS,
            ):
                if self.goal.is_goal(curr_cell[0], curr_cell[1]):
                    self.status = ExplorationStatus.RETURNING_TO_START
                    target_cells = {self.start_cell}
                    treat_unknown = True
                else:
                    target_cells = self.goal.target_cells
                    treat_unknown = True
            elif self.status == ExplorationStatus.RETURNING_TO_START:
                if curr_cell == self.start_cell:
                    self.status = ExplorationStatus.EXPLORING_TO_GOAL
                    target_cells = self.goal.target_cells
                    treat_unknown = True
                else:
                    target_cells = {self.start_cell}
                    treat_unknown = True
            elif self.status in (
                ExplorationStatus.PROVEN,
                ExplorationStatus.HALTED,
                ExplorationStatus.LOST,
            ):
                return PlannedAction(Primitive.HALT)
            else:
                target_cells = self.goal.target_cells
                treat_unknown = True

        # Flood fill towards targets
        distances = flood_fill(self.map, target_cells, treat_unknown_as_open=treat_unknown)
        curr_dist = distances.get(curr_cell, INF)

        if curr_dist == INF and not treat_unknown:
            # Fallback to optimistic navigation if strictly known path has gaps
            treat_unknown = True
            distances = flood_fill(self.map, target_cells, treat_unknown_as_open=True)
            curr_dist = distances.get(curr_cell, INF)

        if curr_dist == INF:
            self.status = ExplorationStatus.UNREACHABLE_GOAL
            return PlannedAction(Primitive.HALT)

        # Find best accessible neighbor
        neighbors = self.map.get_neighbors(curr_cell[0], curr_cell[1], treat_unknown_as_open=treat_unknown)
        if not neighbors:
            self.status = ExplorationStatus.UNREACHABLE_GOAL
            return PlannedAction(Primitive.HALT)

        # Tie-breaker: prefer straight forward, then left, then right, then turn 180
        def turn_penalty(direction: Direction) -> int:
            if direction == self.pose.heading:
                return 0
            elif direction in (self.pose.heading.turn_left(), self.pose.heading.turn_right()):
                return 1
            return 2

        sorted_neighbors = sorted(
            neighbors,
            key=lambda n: (distances.get((n[0], n[1]), INF), turn_penalty(n[2])),
        )

        best_nr, best_nc, best_dir = sorted_neighbors[0]
        best_dist = distances.get((best_nr, best_nc), INF)

        if best_dist == INF:
            self.status = ExplorationStatus.UNREACHABLE_GOAL
            return PlannedAction(Primitive.HALT)

        # Emit next action: turn if not facing, else forward 1 cell
        if best_dir == self.pose.heading:
            action = PlannedAction(Primitive.FWD_CELL, 1)
        elif best_dir == self.pose.heading.turn_left():
            action = PlannedAction(Primitive.TURN_L90)
            self.turns_count += 1
        elif best_dir == self.pose.heading.turn_right():
            action = PlannedAction(Primitive.TURN_R90)
            self.turns_count += 1
        else:
            action = PlannedAction(Primitive.TURN_180)
            self.turns_count += 1

        self.steps_count += 1
        # Advance pose tracker
        self.tracker.on_primitive_done(action.primitive, action.count)
        return action
