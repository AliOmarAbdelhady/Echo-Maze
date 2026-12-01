"""
echomaze_brain.core.markov_localizer
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Discrete grid Markov localiser (Bayesian histogram filter) over (rows, cols, 4).
Tracks joint probability tensor P(r, c, h) on partial MazeMap.

Acceptance criteria for unique resolution:
  p_1 >= 0.90
  p_2 <= 0.05
  p_1 / p_2 >= 18.0
Reject if recovery contradicts a CONFIRMED (certain_looks >= 2) wall.
UNKNOWN edges yield flat / uninformative likelihood (never a penalty).
"""

from __future__ import annotations

import logging
import math
from typing import Dict, List, Optional, Tuple
import numpy as np

from .types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState
from .maze_map import MazeMap
from .repo_paths import ACOUSTIC_MODEL_DEFAULT

logger = logging.getLogger("echomaze_brain.markov_localizer")


def _edge_key(r: int, c: int, direction: Direction) -> Tuple[int, int, Direction]:
    """Canonical edge key matching scan_explorer."""
    if direction == Direction.SOUTH:
        return (r - 1, c, Direction.NORTH)
    if direction == Direction.WEST:
        return (r, c - 1, Direction.EAST)
    return (r, c, direction)


class MarkovGridLocalizer:
    """
    Discrete 3D grid Markov localizer tracking P(r, c, h).
    """

    def __init__(
        self,
        rows: int,
        cols: int,
        cell_pitch_mm: float = 365.0,
        far_echo_k0_two_hypothesis: bool = True,
        ml_acoustic_model_path: Optional[str] = ACOUSTIC_MODEL_DEFAULT,
        ml_acoustic_weight: float = 0.0,
        ml_acoustic_shadow: bool = False,
    ):
        self.rows = int(rows)
        self.cols = int(cols)
        self.pitch = float(cell_pitch_mm)
        self.far_echo_k0_two_hypothesis = bool(far_echo_k0_two_hypothesis)
        self.ml_acoustic_model_path = ml_acoustic_model_path
        self.ml_acoustic_weight = float(ml_acoustic_weight)
        self.ml_acoustic_shadow = bool(ml_acoustic_shadow)
        self.markov_log: List[str] = []
        self._ml_evaluator = None
        self._ml_evaluator_failed = False
        # Shape: (rows, cols, 4) where index 4 corresponds to Direction(0..3)
        self.P = np.zeros((self.rows, self.cols, 4), dtype=np.float64)
        self._believed_pose: Optional[Pose] = None
        self._update_steps: int = 0
        self.initialize_uniform()
        self._disambiguation_step = 0

    def initialize_uniform(self) -> None:
        """Initialize uniform prior across all valid grid states."""
        self._believed_pose = None
        self._hypothesis_cells = None
        self._belief_contradicted = False
        self._update_steps = 0
        self.P.fill(1.0 / self.P.size)

    def initialize_prior(
        self,
        believed_pose: Optional[Pose] = None,
        sigma_cells: float = 1.5,
        hypothesis_cells: Optional[Iterable[Tuple[int, int]]] = None,
    ) -> None:
        """
        Initialize belief distribution.
        If believed_pose is None, uniform distribution.
        If believed_pose is given:
          - If hypothesis_cells is provided ({start_cell, adv_cell}), both cells have d=0
            (equal weight), and other cells have d = min distance to any hypothesis cell.
          - Otherwise, weight candidates by Manhattan distance d from believed_pose (0.3 ** d).
        """
        self._believed_pose = believed_pose
        self._hypothesis_cells = (
            set(hypothesis_cells)
            if (hypothesis_cells and self.far_echo_k0_two_hypothesis)
            else None
        )
        self._belief_contradicted = False
        self._update_steps = 0
        if believed_pose is None:
            self.initialize_uniform()
            return

        r0, c0, h0 = believed_pose.r, believed_pose.c, int(believed_pose.heading)
        hyp_list = list(self._hypothesis_cells) if self._hypothesis_cells else [(r0, c0)]
        for r in range(self.rows):
            for c in range(self.cols):
                d = min(abs(r - hr) + abs(c - hc) for hr, hc in hyp_list)
                w_spatial = 0.3 ** d
                for h in range(4):
                    w_heading = 1.0 if h == h0 else 0.05
                    self.P[r, c, h] = w_spatial * w_heading
        self._normalize()

    def _normalize(self) -> None:
        total = float(np.sum(self.P))
        if total > 0.0:
            self.P /= total
        else:
            self.initialize_uniform()

    def predict(
        self,
        action: PlannedAction,
        primitive_displacement: Optional[dict] = None,
        maze_map: Optional[MazeMap] = None,
        scan_evidence: Optional[dict] = None,
    ) -> None:
        """
        Apply motion transition P(s' | s, a) parameterized from Gazebo empirical statistics.
        Drops candidates whose edge ahead is a confirmed wall (or maze outer boundary).
        """
        if maze_map is None:
            maze_map = getattr(self, "_last_maze_map", None)
        if scan_evidence is None:
            scan_evidence = getattr(self, "_last_scan_evidence", None)

        self._prev_P = self.P.copy()
        self._prev_believed_pose = self._believed_pose

        P_next = np.zeros_like(self.P)

        if action.primitive == Primitive.FWD_CELL:
            count = max(1, action.count)
            # Process each unit forward step
            for _ in range(count):
                step_P = np.zeros_like(self.P)
                for r in range(self.rows):
                    for c in range(self.cols):
                        for h in range(4):
                            p_curr = self.P[r, c, h]
                            if p_curr <= 0.0:
                                continue
                            dir_h = Direction(h)
                            dr, dc = dir_h.delta
                            r1, c1 = r + dr, c + dc

                            # Check if motion is into a confirmed wall or out of bounds
                            is_wall = False
                            if not (0 <= r1 < self.rows and 0 <= c1 < self.cols):
                                is_wall = True
                            else:
                                if scan_evidence is not None:
                                    ev = scan_evidence.get(_edge_key(r, c, dir_h))
                                    if ev is not None and getattr(ev, "certain_looks", 0) >= 2 and getattr(ev, "wall", False):
                                        is_wall = True
                                if not is_wall and maze_map is not None:
                                    st, conf = maze_map.get_wall(r, c, dir_h)
                                    if st == WallState.WALL and conf >= 0.8:
                                        is_wall = True

                            if is_wall:
                                # Drop candidate whose edge ahead is a confirmed wall (or boundary)
                                continue

                            # Success (advance 1 cell)
                            step_P[r1, c1, h] += p_curr * 0.90
                            # Stall (remain in current cell)
                            step_P[r, c, h] += p_curr * 0.07

                            # Overshoot (2 cells)
                            r2, c2 = r + 2 * dr, c + 2 * dc
                            if 0 <= r2 < self.rows and 0 <= c2 < self.cols:
                                is_r2_wall = False
                                if scan_evidence is not None:
                                    ev2 = scan_evidence.get(_edge_key(r1, c1, dir_h))
                                    if ev2 is not None and getattr(ev2, "certain_looks", 0) >= 2 and getattr(ev2, "wall", False):
                                        is_r2_wall = True
                                if not is_r2_wall and maze_map is not None:
                                    st2, conf2 = maze_map.get_wall(r1, c1, dir_h)
                                    if st2 == WallState.WALL and conf2 >= 0.8:
                                        is_r2_wall = True
                                if is_r2_wall:
                                    step_P[r1, c1, h] += p_curr * 0.01
                                else:
                                    step_P[r2, c2, h] += p_curr * 0.01
                            else:
                                step_P[r1, c1, h] += p_curr * 0.01

                            # Lateral drift (0.01 left, 0.01 right)
                            dr_l, dc_l = dir_h.turn_left().delta
                            rl, cl = r + dr_l, c + dc_l
                            if 0 <= rl < self.rows and 0 <= cl < self.cols:
                                step_P[rl, cl, h] += p_curr * 0.01
                            else:
                                step_P[r, c, h] += p_curr * 0.01

                            dr_r, dc_r = dir_h.turn_right().delta
                            rr, cr = r + dr_r, c + dc_r
                            if 0 <= rr < self.rows and 0 <= cr < self.cols:
                                step_P[rr, cr, h] += p_curr * 0.01
                            else:
                                step_P[r, c, h] += p_curr * 0.01
                self.P = step_P
        elif action.primitive == Primitive.TURN_L90:
            for r in range(self.rows):
                for c in range(self.cols):
                    for h in range(4):
                        p_curr = self.P[r, c, h]
                        if p_curr <= 0.0:
                            continue
                        h_new = (h - 1) % 4
                        P_next[r, c, h_new] += p_curr * 0.98
                        P_next[r, c, h] += p_curr * 0.02
            self.P = P_next
        elif action.primitive == Primitive.TURN_R90:
            for r in range(self.rows):
                for c in range(self.cols):
                    for h in range(4):
                        p_curr = self.P[r, c, h]
                        if p_curr <= 0.0:
                            continue
                        h_new = (h + 1) % 4
                        P_next[r, c, h_new] += p_curr * 0.98
                        P_next[r, c, h] += p_curr * 0.02
            self.P = P_next
        elif action.primitive == Primitive.TURN_180:
            for r in range(self.rows):
                for c in range(self.cols):
                    for h in range(4):
                        p_curr = self.P[r, c, h]
                        if p_curr <= 0.0:
                            continue
                        h_new = (h + 2) % 4
                        P_next[r, c, h_new] += p_curr * 0.96
                        P_next[r, c, h] += p_curr * 0.04
            self.P = P_next

        if self._believed_pose is not None:
            if action.primitive == Primitive.FWD_CELL:
                count = max(1, action.count)
                for _ in range(count):
                    dr, dc = self._believed_pose.heading.delta
                    r1, c1 = self._believed_pose.r + dr, self._believed_pose.c + dc
                    if 0 <= r1 < self.rows and 0 <= c1 < self.cols:
                        self._believed_pose = Pose(r1, c1, self._believed_pose.heading)
            elif action.primitive == Primitive.TURN_L90:
                self._believed_pose = Pose(self._believed_pose.r, self._believed_pose.c, self._believed_pose.heading.turn_left())
            elif action.primitive == Primitive.TURN_R90:
                self._believed_pose = Pose(self._believed_pose.r, self._believed_pose.c, self._believed_pose.heading.turn_right())
            elif action.primitive == Primitive.TURN_180:
                self._believed_pose = Pose(self._believed_pose.r, self._believed_pose.c, self._believed_pose.heading.turn_180())

        self._normalize()

    def revert_predict(self) -> None:
        """Revert the most recent predict step if the action was refused/cancelled before execution."""
        if hasattr(self, "_prev_P") and self._prev_P is not None:
            self.P = self._prev_P.copy()
            self._believed_pose = getattr(self, "_prev_believed_pose", None)

    def _get_ml_evaluator(self):
        """Lazily load AcousticTreeEvaluator. If missing/invalid, logs a warning once and returns None."""
        if self._ml_evaluator is not None:
            return self._ml_evaluator
        if self._ml_evaluator_failed:
            return None
        if not self.ml_acoustic_model_path:
            return None
        try:
            from .ml_sensor_model import AcousticTreeEvaluator
            self._ml_evaluator = AcousticTreeEvaluator(self.ml_acoustic_model_path)
            return self._ml_evaluator
        except Exception as e:
            self._ml_evaluator_failed = True
            warn_msg = f"[ML] Failed to load acoustic model from {self.ml_acoustic_model_path}: {e}; falling back to hand rules"
            logger.warning(warn_msg)
            self.markov_log.append(warn_msg)
            return None

    def _ml_channel_likelihood(
        self,
        r: int,
        c: int,
        dir_f: Direction,
        p_ml: Dict[str, float],
        maze_map: MazeMap,
        scan_evidence: Optional[dict],
    ) -> float:
        """
        Likelihood of candidate edge ahead from learned ML acoustic classifier.
        UNKNOWN edges return 0.90 (neutral, matching rules).
        Confirmed WALL returns max(p_wall, 1e-4).
        Confirmed OPEN returns max(p_open + p_graze, 1e-4).
        """
        st = WallState.UNKNOWN
        conf = 0.0
        if scan_evidence is not None:
            ev = scan_evidence.get(_edge_key(r, c, dir_f))
            if ev is not None and ev.certain_looks >= 2:
                st = WallState.WALL if ev.wall else WallState.OPEN
                conf = 1.0

        if st == WallState.UNKNOWN:
            st, conf = maze_map.get_wall(r, c, dir_f)

        if st == WallState.UNKNOWN:
            return 0.90

        if st == WallState.WALL and conf >= 0.8:
            return max(float(p_ml.get("WALL", 0.0)), 1e-4)
        elif st == WallState.OPEN and conf >= 0.8:
            return max(float(p_ml.get("OPEN", 0.0)) + float(p_ml.get("GRAZE", 0.0)), 1e-4)

        return 1.0

    def update(
        self,
        obs: CellObservation,
        maze_map: MazeMap,
        scan_evidence: Optional[dict] = None,
    ) -> None:
        """
        Update belief tensor with acoustic sonar observations against partial MazeMap.
        UNKNOWN edges give flat 0.90 likelihood (neutral relative to matching confirmed edges).
        """
        self._update_steps += 1
        self._last_obs = obs
        self._last_maze_map = maze_map
        self._last_scan_evidence = scan_evidence

        if self._believed_pose is not None and not self._belief_contradicted:
            c_check = self.contradicts_confirmed_wall(self._believed_pose, obs, maze_map, scan_evidence)
            if c_check is True or c_check == "hard":
                self._belief_contradicted = True
        # Extract observed ranges
        front_mm: Optional[float] = None
        if obs.front_state and obs.front_state[0] == "echo":
            front_mm = obs.front_state[1]
        elif obs.walls.get("F") is True:
            front_mm = 61.0
        elif obs.walls.get("F") is False:
            front_mm = 1000.0

        left_mm: Optional[float] = None
        right_mm: Optional[float] = None
        if obs.side_mm:
            left_mm, right_mm = obs.side_mm
        if left_mm is None and "L" in obs.walls:
            left_mm = 100.0 if obs.walls["L"] is True else (465.0 if obs.walls["L"] is False else None)
        if right_mm is None and "R" in obs.walls:
            right_mm = 100.0 if obs.walls["R"] is True else (465.0 if obs.walls["R"] is False else None)

        heading_obs = obs.heading

        evaluator = None
        p_ml = None
        if self.ml_acoustic_shadow or self.ml_acoustic_weight > 0.0:
            evaluator = self._get_ml_evaluator()
            if evaluator is not None:
                from .ml_sensor_model import extract_acoustic_features
                feats = extract_acoustic_features(obs)
                p_ml = evaluator.predict_proba(feats, use_calibration=True)

        if self.ml_acoustic_shadow and evaluator is not None and p_ml is not None:
            # Shadow mode: compute rules, ML, and blend without altering behaviour (state tracks rules)
            w = self.ml_acoustic_weight if self.ml_acoustic_weight > 0.0 else 0.5
            P_rules = self.P.copy()
            P_ml = self.P.copy()
            P_blend = self.P.copy()

            for r in range(self.rows):
                for c in range(self.cols):
                    for h in range(4):
                        if self.P[r, c, h] <= 0.0:
                            continue

                        l_h = 1.0
                        if heading_obs is not None:
                            l_h = 0.98 if h == int(heading_obs) else 0.02

                        dir_f = Direction(h)
                        dir_l = dir_f.turn_left()
                        dir_r = dir_f.turn_right()

                        l_f_rule = self._channel_likelihood("F", r, c, dir_f, front_mm, maze_map, scan_evidence)
                        l_l = self._channel_likelihood("L", r, c, dir_l, left_mm, maze_map, scan_evidence)
                        l_r = self._channel_likelihood("R", r, c, dir_r, right_mm, maze_map, scan_evidence)

                        l_f_ml = self._ml_channel_likelihood(r, c, dir_f, p_ml, maze_map, scan_evidence)
                        l_f_blend = (1.0 - w) * l_f_rule + w * l_f_ml

                        P_rules[r, c, h] *= (l_h * l_f_rule * l_l * l_r)
                        P_ml[r, c, h] *= (l_h * l_f_ml * l_l * l_r)
                        P_blend[r, c, h] *= (l_h * l_f_blend * l_l * l_r)

            # Normalise copies to locate top candidate for shadow logging
            sr = np.sum(P_rules)
            sm = np.sum(P_ml)
            sb = np.sum(P_blend)
            pr_norm = P_rules / sr if sr > 0 else P_rules
            pm_norm = P_ml / sm if sm > 0 else P_ml
            pb_norm = P_blend / sb if sb > 0 else P_blend

            idx_rules = np.unravel_index(np.argmax(pr_norm), pr_norm.shape)
            idx_ml = np.unravel_index(np.argmax(pm_norm), pm_norm.shape)
            idx_blend = np.unravel_index(np.argmax(pb_norm), pb_norm.shape)

            shadow_msg = (
                f"[ML] shadow step {self._update_steps}: "
                f"rules top=({idx_rules[0]},{idx_rules[1]},{idx_rules[2]}) "
                f"ml top=({idx_ml[0]},{idx_ml[1]},{idx_ml[2]}) "
                f"blend top=({idx_blend[0]},{idx_blend[1]},{idx_blend[2]})"
            )
            logger.info(shadow_msg)
            self.markov_log.append(shadow_msg)

            self.P = P_rules
            self._normalize()

        elif self.ml_acoustic_weight > 0.0 and evaluator is not None and p_ml is not None:
            # Active ML blend mode
            w = self.ml_acoustic_weight
            for r in range(self.rows):
                for c in range(self.cols):
                    for h in range(4):
                        if self.P[r, c, h] <= 0.0:
                            continue

                        l_h = 1.0
                        if heading_obs is not None:
                            l_h = 0.98 if h == int(heading_obs) else 0.02

                        dir_f = Direction(h)
                        dir_l = dir_f.turn_left()
                        dir_r = dir_f.turn_right()

                        l_f_rule = self._channel_likelihood("F", r, c, dir_f, front_mm, maze_map, scan_evidence)
                        l_l = self._channel_likelihood("L", r, c, dir_l, left_mm, maze_map, scan_evidence)
                        l_r = self._channel_likelihood("R", r, c, dir_r, right_mm, maze_map, scan_evidence)

                        l_f_ml = self._ml_channel_likelihood(r, c, dir_f, p_ml, maze_map, scan_evidence)
                        l_f_blend = (1.0 - w) * l_f_rule + w * l_f_ml

                        self.P[r, c, h] *= (l_h * l_f_blend * l_l * l_r)

            self._normalize()

        else:
            # Standard rules update (w=0 or evaluator unavailable)
            for r in range(self.rows):
                for c in range(self.cols):
                    for h in range(4):
                        if self.P[r, c, h] <= 0.0:
                            continue

                        # Gyro heading likelihood
                        l_h = 1.0
                        if heading_obs is not None:
                            l_h = 0.98 if h == int(heading_obs) else 0.02

                        dir_f = Direction(h)
                        dir_l = dir_f.turn_left()
                        dir_r = dir_f.turn_right()

                        l_f = self._channel_likelihood("F", r, c, dir_f, front_mm, maze_map, scan_evidence)
                        l_l = self._channel_likelihood("L", r, c, dir_l, left_mm, maze_map, scan_evidence)
                        l_r = self._channel_likelihood("R", r, c, dir_r, right_mm, maze_map, scan_evidence)

                        self.P[r, c, h] *= (l_h * l_f * l_l * l_r)

            self._normalize()

    def _channel_likelihood(
        self,
        channel: str,
        r: int,
        c: int,
        direction: Direction,
        obs_mm: Optional[float],
        maze_map: MazeMap,
        scan_evidence: Optional[dict],
    ) -> float:
        """
        Likelihood for a single sensor channel against an edge.
        UNKNOWN edges return 1.0 (flat/uninformative, never a penalty).
        """
        # Determine edge state and confidence
        st = WallState.UNKNOWN
        conf = 0.0
        if scan_evidence is not None:
            ev = scan_evidence.get(_edge_key(r, c, direction))
            if ev is not None and ev.certain_looks >= 2:
                st = WallState.WALL if ev.wall else WallState.OPEN
                conf = 1.0

        if st == WallState.UNKNOWN:
            st, conf = maze_map.get_wall(r, c, direction)

        # Flat / neutral likelihood for UNKNOWN edge (0.90, neutral relative to matching confirmed edges)
        if st == WallState.UNKNOWN:
            return 0.90

        is_front = (channel == "F")
        exp_wall_mm = 61.0 if is_front else 100.0
        sigma = 35.0

        if st == WallState.WALL and conf >= 0.8:
            if obs_mm is None:
                # Expected near wall, but no echo returned -> penalty
                return 1e-4
            if is_front and obs_mm <= 180.0:
                diff = obs_mm - exp_wall_mm
                return 0.95 * math.exp(-(diff ** 2) / (2.0 * (sigma ** 2))) + 0.05
            elif not is_front and obs_mm <= 200.0:
                diff = obs_mm - exp_wall_mm
                return 0.95 * math.exp(-(diff ** 2) / (2.0 * (sigma ** 2))) + 0.05
            elif obs_mm > 300.0:
                # Contradicts confirmed wall: expected wall, observed open
                return 1e-4
            else:
                return 0.10

        elif st == WallState.OPEN and conf >= 0.8:
            if obs_mm is None or obs_mm > 300.0:
                # Open corridor expected, open observed
                return 0.90
            elif obs_mm <= 140.0:
                # Expected open, but observed near wall -> contradiction penalty
                return 1e-4
            else:
                return 0.50

        # Non-confident wall
        return 1.0

    def best_hypothesis(self) -> Tuple[Pose, float, float, float]:
        """
        Returns (best_pose, p1, p2, ratio).
        """
        idx = np.unravel_index(np.argmax(self.P), self.P.shape)
        p1 = float(self.P[idx])
        P_temp = self.P.copy()
        P_temp[idx] = -1.0
        p2 = float(np.max(P_temp))
        ratio = p1 / (p2 + 1e-12)
        pose = Pose(int(idx[0]), int(idx[1]), Direction(int(idx[2])))
        return pose, p1, p2, ratio

    def contradicts_confirmed_wall(
        self,
        pose: Pose,
        obs: CellObservation,
        maze_map: MazeMap,
        scan_evidence: Optional[dict] = None,
    ) -> bool | str:
        """
        Check if candidate pose contradicts confirmed walls.
        Hard contradiction (True): outer boundary edge or internal edge confirmed from >= 2 cell visits.
        Soft contradiction ('soft'): internal edge confirmed from < 2 cell visits.
        No contradiction: False.
        """
        if not (0 <= pose.r < maze_map.height and 0 <= pose.c < maze_map.width):
            return True

        channels = [
            ("F", pose.heading),
            ("L", pose.heading.turn_left()),
            ("R", pose.heading.turn_right()),
        ]

        found_contradiction = False
        found_hard = False

        for ch, d in channels:
            is_confirmed_wall = False
            is_confirmed_open = False
            ev = None
            if scan_evidence is not None:
                ev = scan_evidence.get(_edge_key(pose.r, pose.c, d))
                if ev is not None and ev.certain_looks >= 2:
                    if ev.wall:
                        is_confirmed_wall = True
                    else:
                        is_confirmed_open = True

            if not is_confirmed_wall and not is_confirmed_open:
                st, conf = maze_map.get_wall(pose.r, pose.c, d)
                if st == WallState.WALL and conf >= 0.8:
                    is_confirmed_wall = True
                elif st == WallState.OPEN and conf >= 0.8:
                    is_confirmed_open = True

            # Observation interpretation
            obs_sees_wall = False
            obs_sees_open = False
            if ch == "F":
                if obs.front_state and obs.front_state[0] == "echo":
                    val = obs.front_state[1]
                    if val is not None and val <= 180.0:
                        obs_sees_wall = True
                    elif val is not None and val > 300.0:
                        obs_sees_open = True
                elif obs.walls.get("F") is True:
                    obs_sees_wall = True
                elif obs.walls.get("F") is False:
                    obs_sees_open = True
            else:
                idx = 0 if ch == "L" else 1
                if obs.side_mm and obs.side_mm[idx] is not None:
                    val = obs.side_mm[idx]
                    if val is not None and val <= 200.0:
                        obs_sees_wall = True
                    elif val is not None and val > 300.0:
                        obs_sees_open = True
                elif obs.walls.get(ch) is True:
                    obs_sees_wall = True
                elif obs.walls.get(ch) is False:
                    obs_sees_open = True

            dr, dc = d.delta
            is_outer = not maze_map.is_inside(pose.r + dr, pose.c + dc)
            is_multi_visit = ev is not None and len(getattr(ev, "visit_cells", set())) >= 2
            is_hard = is_outer or is_multi_visit

            if is_confirmed_wall and obs_sees_open:
                logger.warning(
                    f"[MARKOV] candidate pose ({pose.r},{pose.c},{pose.heading.label}) "
                    f"contradicts confirmed WALL in direction {d.label} (hard={is_hard})"
                )
                found_contradiction = True
                if is_hard:
                    found_hard = True
            if is_confirmed_open and obs_sees_wall:
                logger.warning(
                    f"[MARKOV] candidate pose ({pose.r},{pose.c},{pose.heading.label}) "
                    f"contradicts confirmed OPEN in direction {d.label} (hard={is_hard})"
                )
                found_contradiction = True
                if is_hard:
                    found_hard = True

        if found_hard:
            return True
        if found_contradiction:
            return "soft"
        return False

    def is_resolved(
        self,
        obs: Optional[CellObservation] = None,
        maze_map: Optional[MazeMap] = None,
        scan_evidence: Optional[dict] = None,
    ) -> Tuple[bool, Optional[Pose], float, float, float]:
        """
        Acceptance criteria:
          1. Belief confirmation: If candidate #1 equals pre-recovery belief, p_1 >= 0.60,
             p_1 / p_2 >= 4.0, and no recovery observation contradicted it.
          2. Pose-moving resolution: Retain strict p_1 >= 0.90, p_2 <= 0.05, ratio >= 18.0.
          Reject if candidate contradicts confirmed wall.
          Multi-cell jump protection: A resolution > 1 cell from belief additionally requires >= 2 update steps.
        """
        pose, p1, p2, ratio = self.best_hypothesis()

        # Check belief confirmation
        is_belief = (self._believed_pose is not None and pose == self._believed_pose)
        if not is_belief and self._hypothesis_cells and self._believed_pose is not None:
            if (pose.r, pose.c) in self._hypothesis_cells and pose.heading == self._believed_pose.heading:
                is_belief = True
        if is_belief:
            contradicted = self._belief_contradicted
            if obs is not None and maze_map is not None:
                c = self.contradicts_confirmed_wall(pose, obs, maze_map, scan_evidence)
                if c is True or c == "hard":
                    contradicted = True
            if not contradicted and p1 >= 0.60 and ratio >= 4.0:
                return True, pose, p1, p2, ratio

        resolved = (p1 >= 0.90 and p2 <= 0.05 and ratio >= 18.0)

        if resolved and self._believed_pose is not None:
            d = abs(pose.r - self._believed_pose.r) + abs(pose.c - self._believed_pose.c)
            if d > 1 and self._update_steps < 2:
                resolved = False

        if resolved and obs is not None and maze_map is not None:
            c = self.contradicts_confirmed_wall(pose, obs, maze_map, scan_evidence)
            if c is True or c == "hard":
                # Hard reject candidate hypothesis (P = 0.0)
                idx = (pose.r, pose.c, int(pose.heading))
                self.P[idx] = 0.0
                self._normalize()
                pose_next, p1_next, p2_next, ratio_next = self.best_hypothesis()
                return False, None, p1_next, p2_next, ratio_next
            elif c == "soft":
                # Soft contradiction: apply 0.1 factor instead of hard rejection
                idx = (pose.r, pose.c, int(pose.heading))
                self.P[idx] *= 0.1
                self._normalize()
                pose_next, p1_next, p2_next, ratio_next = self.best_hypothesis()
                resolved_next = (p1_next >= 0.90 and p2_next <= 0.05 and ratio_next >= 18.0)
                if resolved_next:
                    if self._believed_pose is not None:
                        d_next = abs(pose_next.r - self._believed_pose.r) + abs(pose_next.c - self._believed_pose.c)
                        if d_next > 1 and self._update_steps < 2:
                            return False, None, p1_next, p2_next, ratio_next
                    return True, pose_next, p1_next, p2_next, ratio_next
                return False, None, p1_next, p2_next, ratio_next

        if resolved:
            return True, pose, p1, p2, ratio
        return False, None, p1, p2, ratio

    def plan_disambiguation_action(
        self,
        current_pose: Pose,
        maze_map: MazeMap,
        obs: Optional[CellObservation] = None,
        scan_evidence: Optional[dict] = None,
        excluded_headings: Optional[Set[Direction]] = None,
    ) -> Optional[PlannedAction]:
        """
        Select action to disambiguate multi-modal posterior.
        Steps 1-4: sweeps headings using consecutive TURN_L90 covering all 4 headings.
        After 4 turns: translation disambiguation step.
        Chooses a heading whose edge ahead is OPEN (or UNKNOWN-but-echo-far >= 300 mm,
        measured now) for ALL top candidates with P >= 0.05.
        Drives FWD_CELL x1 with normal front check.
        Excluded headings (e.g. refused by front check) are not considered for translation.
        """
        if obs is None:
            obs = getattr(self, "_last_obs", None)
        if scan_evidence is None:
            scan_evidence = getattr(self, "_last_scan_evidence", None)

        if self._disambiguation_step < 4:
            self._disambiguation_step += 1
            return PlannedAction(Primitive.TURN_L90)

        # After a full heading sweep (4 turns), attempt translation disambiguation
        # Find all candidates with P >= 0.05, ordered by probability descending
        candidates_with_p = []
        for r in range(self.rows):
            for c in range(self.cols):
                for h in range(4):
                    if self.P[r, c, h] >= 0.05:
                        candidates_with_p.append(((r, c, Direction(h)), float(self.P[r, c, h])))
        candidates_with_p.sort(key=lambda item: item[1], reverse=True)
        top_candidates = [item[0] for item in candidates_with_p]

        if not top_candidates:
            idx = np.unravel_index(np.argmax(self.P), self.P.shape)
            top_candidates = [(int(idx[0]), int(idx[1]), Direction(int(idx[2])))]

        # Check candidate headings: prioritize current heading, then smallest turns
        h_curr = current_pose.heading
        ordered_headings = [h_curr, h_curr.turn_left(), h_curr.turn_right(), h_curr.turn_180()]

        chosen_heading: Optional[Direction] = None
        for heading in ordered_headings:
            if excluded_headings is not None and heading in excluded_headings:
                continue

            # Candidate #1 (best hypothesis) MUST be valid to advance
            r0, c0, _ = top_candidates[0]
            dr, dc = heading.delta
            r1_0, c1_0 = r0 + dr, c0 + dc
            if not (0 <= r1_0 < self.rows and 0 <= c1_0 < self.cols):
                continue

            # Candidate #1 edge state
            is_wall_0 = False
            is_open_0 = False
            if scan_evidence is not None:
                ev0 = scan_evidence.get(_edge_key(r0, c0, heading))
                if ev0 is not None and getattr(ev0, "certain_looks", 0) >= 2:
                    if getattr(ev0, "wall", False):
                        is_wall_0 = True
                    else:
                        is_open_0 = True
            if not is_wall_0 and not is_open_0:
                st0, conf0 = maze_map.get_wall(r0, c0, heading)
                if st0 == WallState.WALL and conf0 >= 0.8:
                    is_wall_0 = True
                elif st0 == WallState.OPEN and conf0 >= 0.8:
                    is_open_0 = True

            if is_wall_0:
                continue

            if not is_open_0:
                # UNKNOWN edge: require echo-far >= 300 mm (or open classification), measured now
                if heading == current_pose.heading and obs is not None:
                    is_echo_far = False
                    if obs.front_state is not None:
                        if obs.front_state[0] == "blind":
                            is_echo_far = True
                        elif (
                            obs.front_state[0] == "echo"
                            and obs.front_state[1] is not None
                            and (obs.front_state[1] >= 300.0 or obs.walls.get("F") is False)
                        ):
                            is_echo_far = True
                    elif obs.walls.get("F") is False:
                        is_echo_far = True

                    if not is_echo_far:
                        continue
                else:
                    # Non-current heading with unknown edge cannot be confirmed clear from here
                    continue

            chosen_heading = heading
            break

        if chosen_heading is None:
            if getattr(self, "_translations_occurred", False) and self._disambiguation_step < 6:
                self._disambiguation_step += 1
                return PlannedAction(Primitive.TURN_L90)
            return None

        self._disambiguation_step += 1
        if chosen_heading == current_pose.heading:
            self._translations_occurred = True
            return PlannedAction(Primitive.FWD_CELL, 1)

        # Pivot toward chosen heading
        if chosen_heading == h_curr.turn_left():
            return PlannedAction(Primitive.TURN_L90)
        elif chosen_heading == h_curr.turn_right():
            return PlannedAction(Primitive.TURN_R90)
        else:
            return PlannedAction(Primitive.TURN_180)

    @property
    def hypothesis_cells(self) -> Optional[Set[Tuple[int, int]]]:
        return self._hypothesis_cells
