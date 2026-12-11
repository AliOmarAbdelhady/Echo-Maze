"""
echomaze_brain.core.navigator
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Goal-directed navigation for the two autonomous modes:

  * ESCAPE : robot is inside an unknown maze; find the exit (a gap in the outer
             border, detected by sonar) and drive out through it.
  * A_TO_B : drive from the current cell (A) to any chosen cell (B). Unknown
             edges are treated as open and the plan is recomputed (flood-fill)
             from every fresh observation, so newly seen walls cause replanning.

Pure Python, no ROS. The caller executes the returned primitive and then calls
``commit(action, success)``; the pose advances on a CONFIRMED success - and, after a
failed/aborted FWD, by exactly as much as the front-range evidence (pre/post ruler, else
the post reading vs the map bands, else side-wall transitions) says it really moved. A
failed/timed-out primitive is never assumed done and never guessed: the navigator stops,
asks for a fresh observation, and re-syncs its pose from it (or faults safely).
"""

from __future__ import annotations
import logging
import math
import time
from dataclasses import dataclass, field
from enum import StrEnum
from typing import Any, Dict, Iterable, List, Optional, Set, Tuple

logger = logging.getLogger(__name__)

from .types import (
    CellObservation,
    Direction,
    PlannedAction,
    Pose,
    Primitive,
    WallState,
)
from .maze_map import MazeMap
from .pose_tracker import PoseTracker
from .flood_fill import flood_fill, INF
from .scan_explorer import ScanExplorer, ScanOutcome, rear_anchor_source_range, reanchor_blind_step
from .front_check import (
    SidePostParams,
    check_side_post_transition,
    FrontBandParams,
    FrontClass,
    classify_front_reading,
    fold_offset_mm,
)
from .pose_uncertainty import centred_side_ranges


class NavMode(StrEnum):
    ESCAPE = "ESCAPE"
    A_TO_B = "A_TO_B"
    SCAN = "SCAN"


class TravelAnchor(StrEnum):
    KEEP = "keep"
    CORRECT = "correct"
    UNKNOWN = "unknown"


class NavStatus(StrEnum):
    NAVIGATING = "NAVIGATING"
    EXITING = "EXITING"          # confirmed exit, driving through it
    CONFIRMING_EXIT = "CONFIRMING_EXIT"  # crossed the believed border: verify outside with the side sonars
    ESCAPED = "ESCAPED"          # success (ESCAPE)
    ARRIVED = "ARRIVED"          # success (A_TO_B)
    NO_EXIT = "NO_EXIT"          # every border edge is a wall
    UNREACHABLE = "UNREACHABLE"  # goal cut off by known walls
    LOST = "LOST"
    FAULT = "FAULT"              # repeated primitive failures
    SCAN_COMPLETE = "SCAN_COMPLETE"
    SCAN_INCOMPLETE = "SCAN_INCOMPLETE"


TERMINAL = {
    NavStatus.ESCAPED, NavStatus.ARRIVED, NavStatus.NO_EXIT,
    NavStatus.UNREACHABLE, NavStatus.LOST, NavStatus.FAULT,
    NavStatus.SCAN_COMPLETE, NavStatus.SCAN_INCOMPLETE,
}

_DIRS = (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST)

# A translated Markov recovery may outlive a contradiction attached to its old pose. At
# exhaustion, accept the translated tracker pose only with a strong current posterior and
# a non-contradicting current observation; it remains provisional until a physical anchor.
_MARKOV_TRANSLATED_EXHAUSTION_MIN_P = 0.80
_MARKOV_TRANSLATED_EXHAUSTION_MIN_RATIO = 8.0


@dataclass
class _TrailEntry:
    """One observation plus the primitives that were CONFIRMED executed after it."""
    walls: Dict[str, Optional[bool]]
    prims: List[Tuple[Primitive, int]] = field(default_factory=list)


OBSTACLE_REASON = 1  # PrimitiveFailReason.OBSTACLE_BLOCKED
TRAVEL_UNVERIFIED_REASON = 7  # Whole-move blind FWD. Escape may track an estimated cell.
MIN_RELOC_EVIDENCE = 4   # confident wall comparisons needed before a relocalisation is trusted
DEFAULT_RECOVERY_ATTEMPTS = 4
MAX_OBSTACLE_RECOVERY_STOPS = 8
# A FWD that cannot leave its cell (no travel, blocker inside this cell) this many times in a row from the same
# believed pose: the world says the edge ahead is closed, whatever the map believed (owner report 2026-12-09:
# Escape drove into the same wall again and again, showing "running" while the car stood still).
STUCK_BLOCKS_TO_WALL = 2

# Partial-travel ruler after a failed FWD (see Navigator.commit). The front sonar measured
# at rest before and after the failed move gives the distance actually driven; the post
# reading alone is judged against the map's expected bands when the pre reading is missing.
# Ref: micromouse practice - front-sensor wall distance corrects longitudinal position error
# (https://micromouseonline.com/2011/10/12/using-the-front-sensors-for-triggering-turns),
# side wall-to-no-wall transitions correct position (http://micromouseusa.com/?p=828).
PARTIAL_TRAVEL_MARGIN_MM = 30.0   # noise margin of the pre/post ruler (TravelCheckParams.margin_mm)
PARTIAL_FRONT_STOP_MM = 50.0      # FRONT_STOP_MM geometry: centred reading before a wall (robot_config.h)
PARTIAL_EDGE_WINDOW_MM = 150.0    # firmware FWD_START_OFFSET_WINDOW_MM: plausible start offset
PARTIAL_BAND_MM = PARTIAL_EDGE_WINDOW_MM + PARTIAL_TRAVEL_MARGIN_MM   # half-width of every prediction band
PARTIAL_MAX_LOOKAHEAD = 2         # cells of confidently-known wall the band model scans ahead


class Navigator:
    def __init__(
        self,
        maze_map: MazeMap,
        mode: NavMode,
        start_pose: Pose,
        goal_cells: Optional[Iterable[Tuple[int, int]]] = None,
        exit_confirmations: int = 2,
        max_failures: int = DEFAULT_RECOVERY_ATTEMPTS,
        use_absolute_heading: bool = False,
        trail_len: int = 8,
        exit_echo_near_mm: float = 400.0,
        unverified_fwd_limit: int = 3,
        scan: Optional[ScanExplorer] = None,
        known_only: bool = False,
        far_echo_k0_two_hypothesis: bool = True,
        total_look_bound: bool = True,
        completion_seal_gate: bool = True,
        no_direct_open_to_wall: bool = True,
        reanchor_lateral_verify: bool = True,
        post_turn_close_front: Optional[bool] = None,
        fa_certain_max_sigma_mm: float = 90.0,
        scan_turn_retry_limit: int = 3,
        cell_pitch_mm: float = 365.0,
        gap_shift_mm: float = 0.0,
        **kwargs,
    ):
        self.map = maze_map
        # Owner geometry (core/geometry.py, 2026-12-09): the pitch and how much farther a centred robot is from
        # this cell's own walls than in the 350 mm reference maze. Every "near wall" reading below adds the shift.
        self._cell_pitch_mm = float(cell_pitch_mm)
        self._gap_shift_mm = float(gap_shift_mm)
        self.mode = NavMode(mode)
        self.scan = scan
        self.pose_certain: bool = True
        self.far_echo_k0_two_hypothesis = bool(kwargs.get("far_echo_k0_two_hypothesis", far_echo_k0_two_hypothesis))
        self.total_look_bound = bool(kwargs.get("total_look_bound", total_look_bound))
        self.completion_seal_gate = bool(kwargs.get("completion_seal_gate", completion_seal_gate))
        self.no_direct_open_to_wall = bool(kwargs.get("no_direct_open_to_wall", no_direct_open_to_wall))
        self.reanchor_lateral_verify = bool(kwargs.get("reanchor_lateral_verify", reanchor_lateral_verify))
        raw_post_turn = kwargs.get("post_turn_close_front", post_turn_close_front)
        self.post_turn_close_front = bool(self.reanchor_lateral_verify if raw_post_turn is None else raw_post_turn)
        self.fa_certain_max_sigma_mm = float(kwargs.get("fa_certain_max_sigma_mm", fa_certain_max_sigma_mm))
        self.scan_turn_retry_limit = max(0, int(kwargs.get("scan_turn_retry_limit", scan_turn_retry_limit)))
        if self.mode == NavMode.SCAN and (scan is None or scan.map is not maze_map):
            raise ValueError("SCAN needs a ScanExplorer on the navigation map")
        self.known_only = known_only
        self._blind_scan_source: Optional[Pose] = None
        self._blind_scan_probe = False
        self._blind_scan_looks = 0
        self.tracker = PoseTracker(start_pose)
        self.exit_confirmations = max(1, exit_confirmations)
        self.max_failures = max_failures
        # Requirement B (2026-11-19): a side echo counts as maze structure only within the
        # distance a wall of the robot's own cell / the doorway it stands in can be: one
        # cell pitch (365 mm) + the sensor-mount margin (~35 mm) = 400 mm. Farther echoes
        # are structure down a corridor or a room wall: NEUTRAL for the exit decision (a
        # real room has walls/furniture within the HC-SR04 4 m range - fixer#9's any-echo-
        # denies rule would never confirm an escape on the real floor).
        self.exit_echo_near_mm = exit_echo_near_mm
        # Requirement A: how many TRAVEL_UNVERIFIED FWDs in a row end in a SAFE FAULT.
        self.unverified_fwd_limit = max(1, unverified_fwd_limit)
        self.status = NavStatus.NAVIGATING

        self.goal_cells: Set[Tuple[int, int]] = set()
        if self.mode == NavMode.A_TO_B:
            self.goal_cells = {tuple(g) for g in (goal_cells or [])}
            if not self.goal_cells:
                raise ValueError("A_TO_B needs at least one goal cell")
            for r, c in self.goal_cells:
                if not maze_map.is_inside(r, c):
                    raise ValueError(f"goal cell ({r},{c}) outside {maze_map.height}x{maze_map.width} maze")
        # consecutive open observations per border edge (r, c, dir)
        self._exit_seen: Dict[Tuple[int, int, Direction], int] = {}
        self.exit_edge: Optional[Tuple[int, int, Direction]] = None
        self.consecutive_failures = 0
        self.needs_resync = False
        self._needs_obs = True   # never move on a cell without a fresh observation of it
        self._resync_waits = 0
        self._retry: Optional[PlannedAction] = None
        self._scan_failed_turn: Optional[Tuple[PlannedAction, Direction]] = None
        self.fault_reason = ""
        self.wants_reobserve = False   # caller should wait for a FRESH CellObs and call step again
        self.replans = 0
        self._last_plan: Optional[Tuple[int, int, Direction]] = None
        self.steps_count = 0
        self.use_absolute_heading = use_absolute_heading
        self._trail: List[_TrailEntry] = []
        self._trail_len = trail_len
        self.relocalizations = 0
        self._fwd_hyp = False             # last failure was a FWD: resolve moved/not-moved from evidence
        self._fwd_candidate: Optional[Pose] = None
        self.obstacle_blocks = 0
        self._stuck_blocks: Dict[Tuple[int, int, Direction], int] = {}
        # Partial-travel diagnostics after a failed FWD (front-range ruler / map bands; see commit()).
        self.partial_travel = {
            "measured": 0,      # ruler usable: pose decided from it
            "same_cell": 0,     # travelled < 50% of a cell
            "advanced": 0,      # travelled >= 50%: belief advanced one cell
            "ambiguous": 0,     # travelled within the margin of a half-cell: safe FAULT
            "unmeasured": 0,    # no ruler and no bands: fell back to wall-evidence resync
            "map_band": 0,      # no ruler: pose decided from the post reading vs map bands
        }
        self._arrival_pending = False
        self._arrival_source: Optional[Pose] = None
        self._arrival_probe = False
        self._arrival_looks = 0
        self._arrival_matches = 0
        self._last_score = (0, 0)         # (matches, mismatches) of the newest obs vs the map BEFORE update
        self._fresh_front_blocked = False  # final stationary safety gate before a FWD
        self._contradiction_rechecks = 0
        self._confirm_stage = 0           # 0/1 = drive the two clear-out cells, 2 = sample side sonars
        self._conf_ok = 0
        self._conf_bad = 0
        self._conf_tries = 0
        self._conf_verified_leg = False  # a DONE crossing/clear-out leg (front worked) = travel evidence
        self.unverified_fwd = 0
        self.pose_provisional = False
        self._possible_cells: Set[Tuple[int, int]] = set()
        self.markov_log: List[str] = []
        # Why-feed outbox (Smart Core V2 L4): plain-data events of the Markov recovery, drained by the brain
        # after step() and turned into decision records. Logging only: nothing in this file reads it.
        self.why_events: List[Dict[str, Any]] = []
        self._markov_localizer = None
        self._markov_recovery_steps = 0
        self._markov_translations: int = 0
        self._markov_recovery_turns_only: bool = True
        self._markov_refusals: int = 0
        self._markov_refused_headings: Set[Direction] = set()
        self._last_anchor_t: float = time.monotonic()
        self._markov_demotion_count: int = 0
        self._markov_corrected_pose_needs_anchor: bool = False
        self.clamped_recentre_looks: int = 0
        self.post_turn_close_front_looks: int = 0
        self._exhaustion_fallback_active: bool = False
        self._weak_wall_recoveries = 0
        self.two_hypothesis_marker: Optional[Set[Tuple[int, int]]] = None
        self.sigma_fa: float = 25.0
        self.sigma_lat: float = 5.0
        self.recent_front_mm: Optional[float] = None
        self.blanking_active: bool = False
        self.pose_log: List[str] = []      # notes about the looks of one step; the brain's navigation tick drains them

    def _reset_markov_recovery(self) -> None:
        self._markov_localizer = None
        self._markov_recovery_steps = 0
        self._markov_translations = 0
        self._markov_recovery_turns_only = True
        self._markov_refusals = 0
        self._markov_refused_headings = set()

    def _note_why(self, event: Dict[str, Any]) -> None:
        """Put one plain-data event on the why-feed outbox, bounded: a caller that never drains it (the pure-Python
        simulations) must not see it grow."""
        self.why_events.append(event)
        del self.why_events[:-64]

    def mark_anchor(self) -> None:
        """Record the timestamp of a trustworthy anchor (front-anchored FWD or accepted Markov resolution)."""
        self._last_anchor_t = time.monotonic()
        self.pose_provisional = False
        self.pose_certain = True
        self.unverified_fwd = 0
        self._exhaustion_fallback_active = False
        self._markov_refusals = 0
        self._markov_refused_headings = set()
        self._markov_corrected_pose_needs_anchor = False
        self.two_hypothesis_marker = None
        if getattr(self, "scan", None) is not None:
            self.scan.pose_provisional = False
            self.scan.two_hypothesis_marker = None

    def record_traversal(self, r: int, c: int, direction: Direction) -> None:
        """Forward traversal confirmation to ScanExplorer."""
        if self.scan is not None:
            self.scan.record_traversal(r, c, direction)
        if getattr(self, "scan", None) is not None:
            self.scan.two_hypothesis_marker = None

    def record_verified_traversal(self, r: int, c: int, direction: Direction) -> None:
        """A FWD with a CONSISTENT travel verdict crossed the edge (ZC-MARKOV).

        The front ruler says how far the robot moved, not from which cell. While the pose is provisional or a Markov
        recovery is running, the start cell is a belief, not a measured pose, so the crossing stays provisional (passable
        for planning, never written OPEN). batch-1795426103205798176 seed 551644 recorded a traversal from a cell the
        robot was not in and turned a correct WALL into a wrong OPEN."""
        if self.scan is None:
            return
        if self.pose_provisional or self._markov_localizer is not None:
            self.scan.record_provisional_traversal(r, c, direction, why="verified travel under a recovering pose")
        else:
            self.scan.record_traversal(r, c, direction)

    def _note_scan_crossing(self) -> None:
        """ZC-MARKOV: a SCAN FWD is about to advance the belief across the edge ahead; remember the crossing.
        No-op on an edge the map already states (ordinary scan travel); the explorer keeps it provisional otherwise."""
        if self.mode != NavMode.SCAN or self.scan is None:
            return
        pose = self.pose
        target = pose.forward()
        if not self.map.is_inside(pose.r, pose.c) or not self.map.is_inside(target.r, target.c):
            self._scan_incomplete("scan move left the configured maze bounds")
            return
        self.scan.record_provisional_traversal(pose.r, pose.c, pose.heading, why="unverified travel")

    # -- accessors ---------------------------------------------------------
    @property
    def pose(self) -> Pose:
        return self.tracker.pose

    @property
    def done(self) -> bool:
        return self.status in TERMINAL

    @property
    def verifying_arrival(self) -> bool:
        return self._arrival_probe and not self.done

    # -- wall evidence / relocalisation -------------------------------------
    def _score(self, pose: Pose, walls: Dict[str, Optional[bool]]) -> Tuple[int, int]:
        """(matches, mismatches) of an observation vs CONFIDENT map edges at ``pose``. UNKNOWN = no evidence."""
        if not self.map.is_inside(pose.r, pose.c):
            return 0, 0
        m = mm = 0
        for rel, w in walls.items():
            if w is None:
                continue
            d = pose.heading.relative_to_absolute(rel)
            st, conf = self.map.get_wall(pose.r, pose.c, d)
            if conf < 0.8 or st == WallState.UNKNOWN:
                continue
            if (st == WallState.WALL) == bool(w):
                m += 1
            else:
                mm += 1
        return m, mm

    def _reconfirm_provisional_pose(self, obs: CellObservation) -> None:
        """Reconfirm provisional pose via front echo against mapped band or matching map walls."""
        if not self.pose_provisional:
            return
        # 1. Front echo match against mapped band
        if obs.front_state and obs.front_state[0] == "echo":
            measured = obs.front_state[1]
            if measured is not None:
                here = (self.pose.r, self.pose.c)
                compatible = set()
                for cell in self._possible_cells | {here}:
                    candidate = Pose(*cell, self.pose.heading)
                    band = self._front_wall_band(candidate, self._cell_pitch_mm)
                    if band is None or band[0] <= measured <= band[1]:
                        compatible.add(cell)
                if compatible == {here} and self._front_wall_band(self.pose, self._cell_pitch_mm):
                    self.pose_provisional = False
                    self._possible_cells.clear()
                    self.unverified_fwd = 0
                    return
        # 2. Cell walls match existing map (A_TO_B mode only)
        if self.mode != NavMode.ESCAPE:
            m, mm = self._score(self.pose, obs.walls)
            if mm == 0 and m >= 1:
                self.pose_provisional = False
                self._possible_cells.clear()
                self.unverified_fwd = 0

    def _remember_possible_blind_positions(self) -> None:
        here = (self.pose.r, self.pose.c)
        self._possible_cells.add(here)
        self._possible_cells.update(self._translated_possible_cells(1))

    def _translated_possible_cells(self, cells: int) -> Set[Tuple[int, int]]:
        dr, dc = self.pose.heading.delta
        return {(r + dr * cells, c + dc * cells) for r, c in self._possible_cells}

    def _step_provisional(self, obs: Optional[CellObservation]) -> PlannedAction:
        """Use current sonar for motion, without assigning observations to grid cells."""
        if obs is None:
            self.wants_reobserve = True
            return PlannedAction(Primitive.HALT)
        if self.mode != NavMode.ESCAPE:
            here = (self.pose.r, self.pose.c)
            if here in self.goal_cells:
                m, mm = self._score(self.pose, obs.walls)
                if mm > 0:
                    self.fault_reason = "arrival not confirmed: observed walls contradict the map at the goal cell"
                    return self._halt(NavStatus.FAULT)
                self.pose_provisional = False
                return self._halt(NavStatus.ARRIVED)
            if self.unverified_fwd > self.unverified_fwd_limit:
                self.fault_reason = f"position estimated {self.unverified_fwd}x: confirm the robot position before driving to a target"
                return self._halt(NavStatus.FAULT)
            return self._descend(here, self.goal_cells, NavStatus.UNREACHABLE)

        p = self.pose
        facing_border = not self.map.is_inside(p.forward().r, p.forward().c)
        front_wall = self.expected_front_wall() is True or obs.walls.get("F") is True
        if facing_border and not front_wall and obs.front_state is None:
            self.wants_reobserve = True
            return PlannedAction(Primitive.HALT)
        front_clear = (obs.front_state == ("blind", None)
                       or (obs.front_state is not None and obs.front_state[0] == "echo"
                           and obs.front_state[1] is not None
                           and obs.front_state[1] > self.exit_echo_near_mm))
        if not front_wall and front_clear:
            if facing_border:
                # The body may already be straddling the doorway. A turn here can
                # hook the jamb. Keep the approach heading through the clear-outs.
                self.exit_edge = (p.r, p.c, p.heading)
                self.status = NavStatus.EXITING
            return PlannedAction(Primitive.FWD_CELL)

        local_walls = {p.heading.relative_to_absolute(rel)
                       for rel, wall in obs.walls.items() if wall is True}
        for heading in (p.heading, p.heading.turn_left(), p.heading.turn_right(), p.heading.turn_180()):
            if heading not in local_walls and self.map.is_passable(p.r, p.c, heading, True):
                return self._action_toward(heading)
        self.fault_reason = "position estimated: no observable path from the current cell"
        return self._halt(NavStatus.FAULT)

    def expected_front_wall(self) -> Optional[bool]:
        """Map prediction for the edge ahead of the CURRENT pose: True wall, False open, None unknown/outside."""
        p = self.pose
        if not self.map.is_inside(p.r, p.c):
            return None
        st, conf = self.map.get_wall(p.r, p.c, p.heading)
        if conf < 0.8 or st == WallState.UNKNOWN:
            return None
        return st == WallState.WALL

    def anchor_travel_mismatch(self, commanded: int, measured: int,
                               pre_mm: float, post_mm: float, pitch_mm: float) -> TravelAnchor:
        """Corroborate a ruler mismatch against an already mapped wall.

        A stable echo can come from a different surface, even after a STOP and retry.
        A hard correction needs the start and alternate finish to agree with the map
        while the commanded finish disagrees. No position is promoted from a provisional
        pose or while finishing an outward crossing.
        """
        if self.pose_provisional or self.status == NavStatus.CONFIRMING_EXIT:
            return TravelAnchor.KEEP
        end = self.pose
        start = end.forward(-commanded)
        alternate = start.forward(measured)
        lookahead = max(self.map.width, self.map.height) - 1
        end_band = self._front_wall_band(end, pitch_mm, lookahead)
        if end_band and end_band[0] <= post_mm <= end_band[1]:
            return TravelAnchor.KEEP
        start_band = self._front_wall_band(start, pitch_mm, lookahead)
        alternate_band = self._front_wall_band(alternate, pitch_mm, lookahead)
        if (end_band and start_band and alternate_band
                and start_band[0] <= pre_mm <= start_band[1]
                and alternate_band[0] <= post_mm <= alternate_band[1]):
            return TravelAnchor.CORRECT
        return TravelAnchor.UNKNOWN

    def apply_travel_correction(self, cells_commanded: int, cells_measured: int) -> bool:
        """The front-range ruler says the last FWD covered ``cells_measured`` cells, not ``cells_commanded``.
        Re-place the belief along the same heading. False (belief untouched) when that is impossible:
        negative/outside the maze, or the extra cells would cross an edge the map KNOWS is a wall."""
        if cells_measured < 0:
            return False
        end = self.pose
        start = Pose(end.r - end.heading.delta[0] * cells_commanded,
                     end.c - end.heading.delta[1] * cells_commanded, end.heading)
        target = start.forward(cells_measured)
        if not self.map.is_inside(target.r, target.c):
            return False
        for i in range(cells_measured):
            cur = start.forward(i)
            if not self.map.is_inside(cur.r, cur.c):
                return False
            st, conf = self.map.get_wall(cur.r, cur.c, cur.heading)
            if st == WallState.WALL and conf >= 0.8:
                return False
        if self.pose_provisional:
            self._possible_cells = self._translated_possible_cells(cells_measured - cells_commanded)
        self.tracker.set_pose(target)
        if self._trail and self._trail[-1].prims:
            prim, _ = self._trail[-1].prims[-1]
            self._trail[-1].prims[-1] = (prim, cells_measured)
        return True

    def fail_position_uncertain(self, reason: str) -> None:
        """Latch FAULT (final): no further autonomous motion."""
        if self.mode == NavMode.SCAN:
            self.pose_provisional = True
            self._scan_incomplete(reason)
            return
        self.fault_reason = reason
        self.status = NavStatus.FAULT

    def _push_trail(self, obs: CellObservation) -> None:
        self._trail.append(_TrailEntry(dict(obs.walls)))
        if len(self._trail) > self._trail_len:
            del self._trail[0]

    def relocalize(self) -> bool:
        """
        Find a (cell, heading) whose replayed motion + recent observations are consistent with the
        CONFIDENT part of the map. Returns True (and corrects the tracker) only with enough
        evidence and an unambiguous best answer; never guesses.
        """
        if not self._trail:
            return False
        scored: List[Tuple[int, Pose]] = []
        for r in range(self.map.height):
            for c in range(self.map.width):
                for h in Direction:
                    pose = Pose(r, c, h)
                    m_tot = mm_tot = 0
                    ok = True
                    for e in self._trail:
                        if not self.map.is_inside(pose.r, pose.c):
                            ok = False
                            break
                        m, mm = self._score(pose, e.walls)
                        m_tot += m
                        mm_tot += mm
                        if mm_tot:
                            ok = False
                            break
                        for prim, cnt in e.prims:
                            if prim == Primitive.FWD_CELL:
                                for _ in range(cnt):
                                    if not self.map.is_passable(pose.r, pose.c, pose.heading, True):
                                        ok = False
                                        break
                                    pose = pose.forward()
                                if not ok:
                                    break
                            elif prim == Primitive.TURN_L90:
                                pose = pose.turn_left()
                            elif prim == Primitive.TURN_R90:
                                pose = pose.turn_right()
                            elif prim == Primitive.TURN_180:
                                pose = pose.turn_180()
                        if not ok:
                            break
                    if ok and m_tot >= MIN_RELOC_EVIDENCE and self.map.is_inside(pose.r, pose.c):
                        scored.append((m_tot, pose))
        if not scored:
            return False
        top = max(s for s, _ in scored)
        ends = {p for s, p in scored if s == top}
        if self.pose in ends:
            chosen = self.pose
        elif len(ends) == 1:
            chosen = next(iter(ends))
        else:
            return False   # several equally consistent cells: never guess
        if chosen != self.pose:
            self.tracker.set_pose(chosen)
            self.relocalizations += 1
        else:
            self.tracker.reset_lost()
        return True

    # -- exits -------------------------------------------------------------
    def confirmed_exits(self) -> List[Tuple[int, int, Direction]]:
        return sorted(
            (k for k, n in self._exit_seen.items()
             if n >= self.exit_confirmations
             and self.map.get_wall_state(*k[:2], k[2]) != WallState.WALL),
            key=lambda k: (k[0], k[1], int(k[2])),
        )

    def _record_exit_evidence(self, obs: CellObservation) -> None:
        p = self.pose
        seen_now = set()
        for rel, is_wall in obs.walls.items():
            d = p.heading.relative_to_absolute(rel)
            dr, dc = d.delta
            if self.map.is_inside(p.r + dr, p.c + dc):
                continue
            key = (p.r, p.c, d)
            seen_now.add(key)
            if is_wall is True:
                self._exit_seen[key] = 0
                self.map.add_wall_evidence(p.r, p.c, d, True, weight=2)
            elif is_wall is False or is_wall is None:
                self._exit_seen[key] = self._exit_seen.get(key, 0) + 1
                # No echo is exit-candidate evidence, never OPEN map evidence. A
                # classified OPEN is fused reversibly instead of set_wall()'s
                # 20-vote lock. Binary Bayes/log-odds mapping likewise adds each
                # inverse-sensor observation rather than replacing the posterior:
                # https://courses.cs.washington.edu/courses/cse571/12wi/slides/07-occupancy-mapping.pdf
                if is_wall is False:
                    self.map.add_wall_evidence(p.r, p.c, d, False, weight=2)

    def _border_open_unconfirmed(self) -> Set[Tuple[int, int]]:
        """Perimeter cells whose border edge is UNKNOWN or open-but-unconfirmed."""
        cells = set()
        for r in range(self.map.height):
            for c in range(self.map.width):
                for d in self.map.border_edges(r, c):
                    st = self.map.get_wall_state(r, c, d)
                    if st == WallState.UNKNOWN:
                        cells.add((r, c))
                    elif st == WallState.OPEN and self._exit_seen.get((r, c, d), 0) < self.exit_confirmations:
                        cells.add((r, c))
        return cells

    # -- motion helpers ----------------------------------------------------
    def _action_toward(self, d: Direction) -> PlannedAction:
        h = self.pose.heading
        if d == h:
            if self._fresh_front_blocked:
                # A side flip can leave this edge UNKNOWN after the first correct front
                # observation. Optimistic flood-fill may still prefer it, but the final
                # stationary front look is a hard motion gate: wait and re-plan.
                # Sources: https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/
                # https://ieee.ics.uci.edu/micromouse/floodfill.html
                self._needs_obs = True
                self.wants_reobserve = True
                return PlannedAction(Primitive.HALT)
            return PlannedAction(Primitive.FWD_CELL, 1)
        if d == h.turn_left():
            return PlannedAction(Primitive.TURN_L90)
        if d == h.turn_right():
            return PlannedAction(Primitive.TURN_R90)
        return PlannedAction(Primitive.TURN_180)

    def _halt(self, status: Optional[NavStatus] = None) -> PlannedAction:
        if status is not None:
            self.status = status
        return PlannedAction(Primitive.HALT)

    # -- main step ---------------------------------------------------------
    def step(self, obs: Optional[CellObservation]) -> PlannedAction:
        """
        Consume an observation (None = no fresh data) and return the next
        primitive. HALT with ``wants_reobserve`` set means "stop, wait for a
        fresh CellObs, call step again"; HALT with a terminal status is final.
        """
        self.wants_reobserve = False
        if self.done:
            return self._halt()
        if self.verifying_arrival:
            return self._step_arrival_probe(obs)
        if self._blind_scan_source is not None:
            return self._step_blind_scan(obs)
        if self.mode == NavMode.SCAN:
            return self._step_scan(obs)

        # Safe recovery after a failed primitive: do not guess the pose.
        if self.needs_resync:
            if obs is not None:
                self.needs_resync = False
                self._resync_waits = 0
                self._needs_obs = False
                self._fresh_front_blocked = obs.walls.get("F") is True
                inside = self.map.is_inside(self.pose.r, self.pose.c)
                if self._fwd_hyp and inside:
                    # A failed FWD is ambiguous: did the robot move one cell or not?
                    # Require the forward-cell pattern twice; one noisy look cannot
                    # silently advance the belief (Probabilistic Robotics, ch. 8:
                    # https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf).
                    fwd = self.pose.forward()
                    if self.map.is_inside(fwd.r, fwd.c):
                        mb, mmb = self._score(self.pose, obs.walls)
                        mf, mmf = self._score(fwd, obs.walls)
                        if (mf - 3 * mmf) > (mb - 3 * mmb):
                            fwd_utility = mf - 3 * mmf
                            unique = mf >= 1 and all(
                                (r, c) == (fwd.r, fwd.c)
                                or (lambda s: s[0] - 3 * s[1])(
                                    self._score(Pose(r, c, fwd.heading), obs.walls)
                                ) < fwd_utility
                                for r in range(self.map.height)
                                for c in range(self.map.width)
                            )
                            if self._fwd_candidate == fwd:
                                if not unique:
                                    self._fwd_hyp = False
                                    self._fwd_candidate = None
                                    self._retry = None
                                    self._discard_soft_map_evidence()
                                    self.fault_reason = (
                                        "position uncertain after failed FWD: fresh wall pattern "
                                        "matches more than one cell")
                                    return self._halt(NavStatus.LOST)
                                source = self.pose
                                self.tracker.set_pose(fwd)
                                self._retry = None
                                self._fwd_hyp = False
                                self._fwd_candidate = None
                                self.unverified_fwd += 1
                                if self.mode == NavMode.A_TO_B:
                                    self._arrival_source = source
                            else:
                                self._fwd_candidate = fwd
                                self.needs_resync = True
                                self.wants_reobserve = True
                                return PlannedAction(Primitive.HALT)
                        else:
                            self._fwd_hyp = False
                            self._fwd_candidate = None
                self._fwd_hyp = False
                if self.status == NavStatus.CONFIRMING_EXIT:
                    return self._step_confirm_exit(obs)
                if self.pose_provisional:
                    self._reconfirm_provisional_pose(obs)
                    if self.pose_provisional:
                        self._retry = None
                        return self._step_provisional(obs)
                if self.map.is_inside(self.pose.r, self.pose.c) and not self.known_only:
                    self.map.update_from_observation(self.pose, obs)
                    if self.mode == NavMode.ESCAPE:
                        self._record_exit_evidence(obs)
                self._push_trail(obs)
                retry, self._retry = self._retry, None
                if (retry is not None and retry.primitive == Primitive.FWD_CELL
                        and obs.walls.get("F") is True):
                    retry = None  # fresh wall: re-plan; never blindly repeat the translation
                if retry is not None:
                    return retry          # re-sensed with a STOP: retry the SAME primitive once
                obs = None
                self._needs_obs = False
            else:
                self._resync_waits += 1
                if self._resync_waits >= self.max_failures:
                    self.fault_reason = self.fault_reason or "no fresh observation after failed primitive"
                    return self._halt(NavStatus.FAULT)  # cannot localize: stay stopped
                self.wants_reobserve = True
                return PlannedAction(Primitive.HALT)

        if self.status == NavStatus.CONFIRMING_EXIT:
            return self._step_confirm_exit(obs)

        if obs is None and self._needs_obs:
            self.wants_reobserve = True
            return PlannedAction(Primitive.HALT)

        if obs is not None:
            self._needs_obs = False
            self._fresh_front_blocked = obs.walls.get("F") is True
            if (self.use_absolute_heading and obs.heading is not None
                    and obs.heading != self.pose.heading and self.map.is_inside(self.pose.r, self.pose.c)):
                self.tracker.set_pose(Pose(self.pose.r, self.pose.c, obs.heading))  # look heading: gyro cardinal, already arbitrated by the sonars in the node
            if not self.map.is_inside(self.pose.r, self.pose.c):
                # Only ESCAPE's explicit EXITING/CONFIRMING states may operate
                # beyond the grid, and those states returned above. A failed scan
                # can otherwise hand A_TO_B an outside pose; fail closed instead of
                # indexing MazeMap with a negative cell.
                self.fault_reason = "position outside the configured maze grid"
                return self._halt(NavStatus.LOST)
            self._reconfirm_provisional_pose(obs)
            if self.pose_provisional:
                return self._step_provisional(obs)
            self._last_score = self._score(self.pose, obs.walls)
            self._push_trail(obs)
            if not self.tracker.validate_observation(self.map, obs):
                # Never overwrite the map from contradictions: first try to re-find our cell.
                if self._contradiction_rechecks == 0:
                    # One noisy look cannot end autonomy. Stop, discard the
                    # accumulated LOST latch, and require an independent stationary
                    # observation before relocalising or stopping.
                    self._contradiction_rechecks = 1
                    self.tracker.reset_lost()
                    self._needs_obs = True
                    self.wants_reobserve = True
                    return PlannedAction(Primitive.HALT)
                if self.pose_certain and not self.pose_provisional:
                    # A chain of verified whole-cell primitives (or a zero-travel
                    # front ruler after failure) is stronger discrete-position
                    # evidence than a repeated local wall pattern.  Corridors often
                    # contain identical patterns, so translating an anchored pose here
                    # creates a silent one-cell offset.  Keep the pose and let the
                    # normal reversible map update below revise soft sonar evidence;
                    # the fresh-front gate still prevents motion into a reported wall.
                    self.tracker.reset_lost()
                    self._contradiction_rechecks = 0
                elif self.relocalize():
                    self._last_score = self._score(self.pose, obs.walls)
                    self._contradiction_rechecks = 0
                else:
                    self.fault_reason = "pose lost: no cell is consistent with recent observations"
                    return self._halt(NavStatus.LOST)
            else:
                self._contradiction_rechecks = 0
            if (self.mode == NavMode.A_TO_B and (self.pose.r, self.pose.c) in self.goal_cells
                    and self._last_score == (0, 0) and self.unverified_fwd > 0):
                # A first look at the disputed cell must not create its own map evidence.
                return self._begin_arrival_probe()
            if not self.known_only:
                self.map.update_from_observation(self.pose, obs)
            if self.mode == NavMode.ESCAPE:
                self._record_exit_evidence(obs)

        here = (self.pose.r, self.pose.c)

        if self.mode == NavMode.A_TO_B:
            return self._step_a_to_b(here)
        return self._step_escape(here)

    @property
    def _front_stop_mm(self) -> float:
        """Centred front reading before a wall in the owner's maze (FRONT_STOP_MM + the gap shift)."""
        return PARTIAL_FRONT_STOP_MM + self._gap_shift_mm

    def _step_markov_recovery(self, obs: CellObservation) -> PlannedAction:
        if self._markov_localizer is None:
            from .markov_localizer import MarkovGridLocalizer
            self._markov_localizer = MarkovGridLocalizer(
                self.map.height,
                self.map.width,
                cell_pitch_mm=self._cell_pitch_mm,
                gap_shift_mm=self._gap_shift_mm,
                far_echo_k0_two_hypothesis=self.far_echo_k0_two_hypothesis,
            )
            self._markov_localizer.initialize_prior(
                believed_pose=self.pose,
                hypothesis_cells=(
                    self.two_hypothesis_marker
                    if self.far_echo_k0_two_hypothesis
                    else None
                ),
            )
            self._markov_recovery_steps = 0
            self._markov_translations = 0
            self._markov_recovery_turns_only = True
            self._markov_refusals = 0
            self._markov_refused_headings = set()

        scan_evidence = getattr(self.scan, "_evidence", None)
        self._markov_localizer.update(obs, self.map, scan_evidence=scan_evidence)
        if hasattr(self._markov_localizer, "markov_log") and self._markov_localizer.markov_log:
            self.markov_log.extend(self._markov_localizer.markov_log)
            self._markov_localizer.markov_log.clear()

        resolved, candidate_pose, p1, p2, ratio = self._markov_localizer.is_resolved(
            obs=obs, maze_map=self.map, scan_evidence=scan_evidence
        )

        if resolved and candidate_pose is not None:
            pre_pose = self.pose
            pose_moved = (
                candidate_pose.r != pre_pose.r
                or candidate_pose.c != pre_pose.c
                or candidate_pose.heading != pre_pose.heading
            )
            demoted_now = 0
            if pose_moved and self.mode == NavMode.SCAN and self.scan is not None:
                if self._markov_demotion_count >= 2:
                    self._note_why({
                        "event": "MARKOV_GAVE_UP", "outcome": "SCAN_INCOMPLETE", "steps": self._markov_recovery_steps,
                        "belief": (p1, p2), "ratio": ratio, "demotions": self._markov_demotion_count,
                        "best": (candidate_pose.r, candidate_pose.c, candidate_pose.heading.label),
                        "reason": "demotion cap exceeded (repeated Markov pose corrections)",
                    })
                    self._reset_markov_recovery()
                    return self._scan_incomplete("demotion cap exceeded (repeated Markov pose corrections)")
                demoted_count = self.scan.demote_edges_after(self._last_anchor_t)
                self._markov_demotion_count += 1
                demoted_now = demoted_count
                msg = f"[MARKOV] demoted {demoted_count} edges since anchor t={self._last_anchor_t:.3f} (event {self._markov_demotion_count}/2)"
                self.markov_log.append(msg)
                logger.info(msg)

            self._note_why({
                "event": "MARKOV_RESOLVED", "steps": self._markov_recovery_steps,
                "from": (pre_pose.r, pre_pose.c, pre_pose.heading.label),
                "to": (candidate_pose.r, candidate_pose.c, candidate_pose.heading.label),
                "belief": (p1, p2), "ratio": ratio,
                "demoted_edges": demoted_now, "demotions": self._markov_demotion_count,
            })
            self.tracker.set_pose(candidate_pose)
            self.pose_provisional = False
            self.pose_certain = True
            self.mark_anchor()
            if pose_moved and self.mode == NavMode.SCAN and self.scan is not None:
                # A Markov correction identifies the best discrete cell, but it is not an independent physical
                # anchor. Keep subsequent looks and traversals provisional until front/side geometry re-anchors
                # this pose; otherwise one wrong correction can write a chain of false OPEN edges.
                self.pose_provisional = True
                self.pose_certain = False
                self._exhaustion_fallback_active = True
                self._markov_corrected_pose_needs_anchor = True
                self.scan.pose_provisional = True
            self._reset_markov_recovery()
            self.markov_log.append(
                f"[MARKOV] Pose resolved to ({candidate_pose.r},{candidate_pose.c},{candidate_pose.heading.label}) "
                f"with P={p1:.3f} (2nd={p2:.3f}, ratio={ratio:.1f})"
            )
            if self.mode == NavMode.SCAN:
                return self._step_scan(obs)
            return PlannedAction(Primitive.HALT)

        max_steps = 6
        step_exhausted = (self._markov_recovery_steps >= max_steps)
        action = None
        if not step_exhausted:
            action = self._markov_localizer.plan_disambiguation_action(
                self.pose,
                self.map,
                obs=obs,
                scan_evidence=scan_evidence,
                excluded_headings=getattr(self, "_markov_refused_headings", None),
            )
            if action is None or action.primitive == Primitive.HALT:
                step_exhausted = True
            elif action.primitive == Primitive.FWD_CELL and getattr(self, "_markov_translations", 0) >= 2:
                step_exhausted = True

        if step_exhausted:
            steps_done = self._markov_recovery_steps
            best_pose, p1, p2, ratio = self._markov_localizer.best_hypothesis()
            is_belief = (best_pose == self.pose or (self._markov_localizer._believed_pose is not None and best_pose == self._markov_localizer._believed_pose))
            contradicted = getattr(self._markov_localizer, "_belief_contradicted", False)
            current_contradicted = False
            if obs is not None:
                c = self._markov_localizer.contradicts_confirmed_wall(best_pose, obs, self.map, scan_evidence)
                if c is True or c == "hard":
                    current_contradicted = True
            # `_belief_contradicted` is intentionally sticky during a stationary recovery,
            # but after an executed translation it describes the pre-translation pose. Do
            # not let that stale bit veto a strongly concentrated posterior at the tracker
            # pose when the fresh observation agrees. This is a measurement-update gate,
            # not a map-writing authority: the continuation below remains provisional until
            # front geometry physically re-anchors it (Probabilistic Robotics, ch. 7-8):
            # https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf
            translated_recovery = getattr(self, "_markov_translations", 0) > 0
            recovered_after_translation = (
                translated_recovery
                and is_belief
                and not current_contradicted
                and p1 >= _MARKOV_TRANSLATED_EXHAUSTION_MIN_P
                and ratio >= _MARKOV_TRANSLATED_EXHAUSTION_MIN_RATIO
            )
            contradicted = current_contradicted or (contradicted and not recovered_after_translation)

            gave_up = {
                "event": "MARKOV_GAVE_UP", "steps": steps_done, "of": max_steps,
                "belief": (p1, p2), "ratio": ratio,
                "best": (best_pose.r, best_pose.c, best_pose.heading.label),
                "belief_is_best": bool(is_belief), "contradicted": bool(contradicted),
                "recovered_after_translation": bool(recovered_after_translation),
            }
            if is_belief and not contradicted:
                self._note_why(dict(gave_up, outcome="CONTINUE_PROVISIONAL"))
                self._reset_markov_recovery()
                self._exhaustion_fallback_active = True
                self.pose_provisional = True
                self.pose_certain = False
                msg = (
                    f"[MARKOV] step exhaustion after {steps_done} steps: belief confirmed as candidate #1 "
                    f"({best_pose.r},{best_pose.c},{best_pose.heading.label}) uncontradicted (P={p1:.3f}, ratio={ratio:.1f}); "
                    f"continuing scan provisional until next front anchor"
                )
                self.markov_log.append(msg)
                logger.info(msg)
                if self.mode == NavMode.SCAN:
                    return self._step_scan_continue(obs)
                return PlannedAction(Primitive.HALT)

            reason = f"Markov recovery unresolved after {steps_done or max_steps} steps"
            self._note_why(dict(gave_up, outcome="SCAN_INCOMPLETE", reason=reason))
            self._reset_markov_recovery()
            return self._scan_incomplete(reason)

        top_pose, top_p1, top_p2, top_ratio = self._markov_localizer.best_hypothesis()
        step_log = (
            f"[MARKOV] step {self._markov_recovery_steps + 1} action={action.primitive.name} "
            f"top=({top_pose.r},{top_pose.c},{top_pose.heading.label}) P={top_p1:.3f} "
            f"(2nd={top_p2:.3f}, ratio={top_ratio:.1f})"
        )
        self.markov_log.append(step_log)
        logger.info(step_log)
        self._note_why({
            "event": "MARKOV_STEP", "step": self._markov_recovery_steps + 1, "of": max_steps,
            "action": action.primitive.name, "count": int(action.count),
            "best": (top_pose.r, top_pose.c, top_pose.heading.label), "belief": (top_p1, top_p2), "ratio": top_ratio,
        })

        if action.primitive == Primitive.FWD_CELL:
            self._markov_translations = getattr(self, "_markov_translations", 0) + 1
            self._markov_recovery_turns_only = False
        elif action.primitive not in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180):
            self._markov_recovery_turns_only = False

        self._markov_recovery_steps += 1
        self._markov_localizer.predict(action, maze_map=self.map, scan_evidence=scan_evidence)
        return action

    def on_fwd_refused(self, front_mm: Optional[float] = None, heading: Optional[Direction] = None) -> None:
        """Called when a planned FWD_CELL was refused before execution (e.g. by front safety check)."""
        if self._markov_localizer is None:
            return

        refused_h = heading if heading is not None else self.pose.heading
        if not hasattr(self, "_markov_refused_headings"):
            self._markov_refused_headings = set()
        self._markov_refused_headings.add(refused_h)

        if not hasattr(self, "_markov_refusals"):
            self._markov_refusals = 0

        if self._markov_refusals < 2:
            self._markov_refusals += 1
            self._markov_translations = max(0, getattr(self, "_markov_translations", 0) - 1)
            self._markov_recovery_steps = max(0, getattr(self, "_markov_recovery_steps", 0) - 1)
            if hasattr(self._markov_localizer, "revert_predict"):
                self._markov_localizer.revert_predict()
            if front_mm is not None and front_mm <= 105.0:
                from .types import CellObservation
                scan_evidence = getattr(self.scan, "_evidence", None)
                wall_obs = CellObservation(
                    walls={"F": True},
                    front_state=("echo", front_mm),
                    heading=refused_h,
                )
                self._markov_localizer.update(wall_obs, self.map, scan_evidence=scan_evidence)
                self._markov_recovery_steps += 1
        else:
            # After the cap of 2, refusals count as normal steps (no decrement)
            if hasattr(self._markov_localizer, "revert_predict"):
                self._markov_localizer.revert_predict()
            if front_mm is not None and front_mm <= 105.0:
                from .types import CellObservation
                scan_evidence = getattr(self.scan, "_evidence", None)
                wall_obs = CellObservation(
                    walls={"F": True},
                    front_state=("echo", front_mm),
                    heading=refused_h,
                )
                self._markov_localizer.update(wall_obs, self.map, scan_evidence=scan_evidence)

    def _step_scan(self, obs: Optional[CellObservation]) -> PlannedAction:
        if obs is None:
            self.wants_reobserve = True
            return self._halt()
        if self._markov_localizer is not None or (self.pose_provisional and not getattr(self, "_exhaustion_fallback_active", False)):
            return self._step_markov_recovery(obs)
        return self._step_scan_continue(obs)

    def _step_scan_continue(self, obs: CellObservation) -> PlannedAction:
        failed_turn = self._scan_failed_turn
        if self.use_absolute_heading and obs.heading is not None and obs.heading != self.pose.heading:
            self.tracker.set_pose(Pose(self.pose.r, self.pose.c, obs.heading))
        self._needs_obs = False
        self.needs_resync = False
        self._retry = None
        if failed_turn is not None:
            action, start_heading = failed_turn
            self._scan_failed_turn = None
            if not self.use_absolute_heading or obs.heading is None:
                self.pose_provisional = True
                return self._scan_incomplete("position uncertain after scan turn failed without absolute heading")
            expected_heading = {
                Primitive.TURN_L90: start_heading.turn_left(),
                Primitive.TURN_R90: start_heading.turn_right(),
                Primitive.TURN_180: start_heading.turn_180(),
            }[action.primitive]
            if obs.heading == start_heading:
                # The stationary gyro look proves that the failed primitive did not change cardinal heading.
                # Retry once, bounded by max_failures in commit(). Nav2 likewise uses bounded recovery/retry
                # after an execution failure: https://docs.nav2.org/behavior_trees/overview/nav2_specific_nodes.html
                return action
            # DONE may be lost after the physical turn. The absolute cardinal is authoritative, so retain it and
            # re-plan instead of repeating a turn that already happened. Markov localisation similarly updates
            # heading belief from each measurement: https://publications.ri.cmu.edu/pub_files/pub1/fox_dieter_1999_3/fox_dieter_1999_3.pdf
            self.consecutive_failures = 0
            if obs.heading != expected_heading:
                self.markov_log.append(
                    f"[SCAN] failed turn ended at measured heading {obs.heading.label}, "
                    f"not requested {expected_heading.label}; re-planning from the measured cardinal")
        if self._fwd_hyp:
            self.pose_provisional = True
            return self._scan_incomplete("position uncertain after a failed scan move")
        if not self.tracker.validate_observation(self.map, obs):
            self._push_trail(obs)
            if not self.relocalize():
                self.pose_provisional = True
                self._exhaustion_fallback_active = False
                return self._step_markov_recovery(obs)
        else:
            self._push_trail(obs)
        assert self.scan is not None
        if self.pose_provisional and obs is not None:
            fore_aft_ok = self._fore_aft_anchor_verified((self.pose.r, self.pose.c), self.pose.heading, obs, sigma_fa=getattr(self, "sigma_fa", 25.0))
            if (fore_aft_ok
                    and not self._markov_corrected_pose_needs_anchor
                    and self._lateral_ok_for_reanchor((self.pose.r, self.pose.c), self.pose.heading, obs)):
                self.mark_anchor()
        has_hyp_marker = (
            bool(getattr(self, "two_hypothesis_marker", None))
            if self.far_echo_k0_two_hypothesis
            else False
        )
        is_markov_unresolved = (self._markov_localizer is not None)
        # R34 (APPROVED FIX 1 B): a look is only as certain as the FORE-AFT position it is taken from. Side ranges
        # prove the lateral axis; with sigma_fa at/above fa_certain_max_sigma_mm the pose may be about the neighbouring
        # cell (944486: a head-on OPEN at 182 mm, a flank WALL of 104 mm at 139 mm), so the look is recorded uncertain:
        # it may still propose, it never promotes.
        fa_certain = self.sigma_fa < self.fa_certain_max_sigma_mm
        if self.pose_certain and not fa_certain:
            self.pose_log.append(
                f"[POSE] look uncertain: sigma_fa={self.sigma_fa:.0f} mm >= {self.fa_certain_max_sigma_mm:.0f} mm "
                f"(fa_certain_max_sigma_mm): fore-aft unanchored, the look may be about the neighbouring cell")
        effective_certain = (
            self.pose_certain
            and fa_certain
            and not has_hyp_marker
            and not self.pose_provisional
            and not is_markov_unresolved
            and not (self.clamped_recentre_looks > 0)
        )
        post_turn_close = (
            getattr(self, "post_turn_close_front_looks", 0) > 0
            if self.post_turn_close_front
            else False
        )
        self.scan.observe(
            self.pose,
            obs,
            pose_certain=effective_certain,
            pose_provisional=(self.pose_provisional or is_markov_unresolved),
            clamped_recentre=(self.clamped_recentre_looks > 0),
            two_hypothesis_marker=has_hyp_marker,
            post_turn_close=post_turn_close,
            sigma_fa=self.sigma_fa,
            sigma_lat=self.sigma_lat,
            recent_front_mm=self.recent_front_mm,
            blanking_active=self.blanking_active,
        )
        if getattr(self.scan, "pose_provisional", False):
            self.pose_provisional = True
        if self.clamped_recentre_looks > 0:
            self.clamped_recentre_looks -= 1
        if self.post_turn_close_front_looks > 0:
            self.post_turn_close_front_looks -= 1
        self.exit_edge = next(iter(self.scan.exits()), None)
        decision = self.scan.decide(self.pose, pose_certain=effective_certain)
        self.last_scan_decision = decision
        if decision.outcome == ScanOutcome.COMPLETE:
            if decision.reason:
                self.fault_reason = decision.reason
            return self._halt(NavStatus.SCAN_COMPLETE)
        if decision.outcome == ScanOutcome.INCOMPLETE:
            return self._scan_incomplete(decision.reason)
        self.wants_reobserve = decision.outcome == ScanOutcome.REOBSERVE
        return decision.action

    def _scan_incomplete(self, reason: str) -> PlannedAction:
        self.fault_reason = reason
        return self._halt(NavStatus.SCAN_INCOMPLETE if self.mode == NavMode.SCAN else NavStatus.FAULT)

    def _lateral_ok_for_reanchor(self, cell: Tuple[int, int], heading: Direction, obs: Optional[CellObservation]) -> bool:
        """True when side ranges confirm centring or honestly observe open flanks (no expected side wall missing)."""
        if obs is None:
            return not self.reanchor_lateral_verify
        side_l, side_r = (obs.side_mm if obs.side_mm is not None else (None, None))
        left_st = self.map.get_wall_state(cell[0], cell[1], heading.turn_left())
        right_st = self.map.get_wall_state(cell[0], cell[1], heading.turn_right())
        left_wall = True if left_st == WallState.WALL else (False if left_st == WallState.OPEN else None)
        right_wall = True if right_st == WallState.WALL else (False if right_st == WallState.OPEN else None)
        side_check = centred_side_ranges(side_l, side_r, 100.0 + self._gap_shift_mm, left_wall, right_wall)
        if side_check is False:
            return False
        if not self.reanchor_lateral_verify:
            return True
        if side_check is True:
            return True
        # side_check is None: allow open flanks only when no mapped side wall is missing and side sensors observed them.
        if left_wall is True or right_wall is True:
            return False
        has_side_ranges = (side_l is not None) or (side_r is not None)
        has_blind_sides = (
            obs.side_states is not None
            and any(st is not None and st[0] == "blind" for st in obs.side_states)
        )
        return has_side_ranges or has_blind_sides

    def _fore_aft_anchor_verified(self, cell: Tuple[int, int], heading: Direction,
                                  obs: Optional[CellObservation], tol_mm: float = 25.0,
                                  sigma_fa: Optional[float] = None) -> bool:
        """Consistency gate (R34): a stable front echo whose fold_offset_mm is within
        2*sigma_fa of the odometry prediction anchors fore-aft even past an UNKNOWN or
        OPEN edge. Reject unstable, dead, or ambiguous-band echoes, and reject echoes
        past/at the maze perimeter (open exit side) or contradicting mapped walls/open edges."""
        if obs is None or obs.front_stable is False:
            return False
        if obs.front_state is None or obs.front_state[0] != "echo" or obs.front_state[1] is None:
            return False
        front_mm = float(obs.front_state[1])
        if front_mm <= 0.0 or not math.isfinite(front_mm):
            return False

        band_params = FrontBandParams(nominal_mm=self._front_stop_mm, pitch_mm=self._cell_pitch_mm)
        cls = classify_front_reading(front_mm, band_params)
        if cls in (FrontClass.DEAD, FrontClass.AMBIGUOUS):
            return False

        f = fold_offset_mm(front_mm, band_params)
        allowed_tol = max(tol_mm, 2.0 * sigma_fa) if sigma_fa is not None else tol_mm
        allowed_tol = min(allowed_tol, self._cell_pitch_mm / 4.0)

        if abs(f) > allowed_tol:
            return False

        curr_r, curr_c = cell
        if not self.map.is_inside(curr_r, curr_c):
            return False

        k = max(0, int(round((front_mm - self._front_stop_mm) / self._cell_pitch_mm)))
        r, c = curr_r, curr_c
        for hop in range(k + 1):
            st, conf = self.map.get_wall(r, c, heading)
            if hop < k:
                if st == WallState.WALL and conf >= 0.8:
                    return False
                nxt = Pose(r, c, heading).forward()
                if not self.map.is_inside(nxt.r, nxt.c):
                    return False
                r, c = nxt.r, nxt.c
            else:
                if st == WallState.OPEN and conf >= 0.8:
                    return False
                if st == WallState.WALL and conf >= 0.8:
                    expected_mm = self._front_stop_mm + k * self._cell_pitch_mm
                    if abs(front_mm - expected_mm) > allowed_tol:
                        return False

        return True

    def _step_blind_scan(self, obs: Optional[CellObservation]) -> PlannedAction:
        source = self._blind_scan_source
        assert source is not None
        if obs is None:
            self.wants_reobserve = True
            return self._halt()
        if not self._blind_scan_probe:
            self._blind_scan_probe = True
            return self._action_toward(source.heading.turn_180())

        rear = obs.front_state
        cell = None
        probe_heading = source.heading.turn_180()
        if rear is not None and rear[0] == "echo" and obs.heading == probe_heading:
            cell = reanchor_blind_step(
                self.map, source, rear[1], pitch_mm=self._cell_pitch_mm,
                front_stop_mm=self._front_stop_mm,
                tolerance_mm=min(PARTIAL_BAND_MM, self._cell_pitch_mm / 3),
            )
        if cell is None:
            self._blind_scan_looks += 1
            if self.scan is not None:
                self.scan.pose_provisional = self.pose_provisional
            if self._blind_scan_looks >= self.unverified_fwd_limit:
                self._blind_scan_source = None
                self.pose_provisional = True
                if self.scan is not None:
                    self.scan.pose_provisional = True
                self.markov_log.append("[MARKOV] blind forward move has no rear anchor; triggering Markov recovery")
                return self._step_markov_recovery(obs)
            self.wants_reobserve = True
            return self._halt()

        self.tracker.set_pose(Pose(*cell, probe_heading))
        self._blind_scan_source = None

        # Root cause fix (R34): after an unverified travel, centred side ranges prove only
        # the lateral offset within the corridor, NOT which cell along the travel axis.
        # To clear provisional, require a fore-aft anchor too: a front echo consistent
        # with the lattice within 2*sigma_fa, plus lateral verification (positive side
        # centring, or open flanks with real side telemetry when no side wall is expected).
        fore_aft_ok = self._fore_aft_anchor_verified(cell, probe_heading, obs, sigma_fa=getattr(self, "sigma_fa", 25.0))
        if self.reanchor_lateral_verify:
            self.pose_provisional = not (fore_aft_ok and self._lateral_ok_for_reanchor(cell, probe_heading, obs))
        else:
            self.pose_provisional = not fore_aft_ok
        if self.scan is not None:
            self.scan.pose_provisional = self.pose_provisional

        self.needs_resync = False
        self._needs_obs = True
        if cell != (source.r, source.c):
            self.unverified_fwd = 0
        # The probe observation was taken while position was provisional.
        self.wants_reobserve = True
        return self._halt()

    def _step_confirm_exit(self, obs: Optional[CellObservation]) -> PlannedAction:
        """After crossing the believed border: drive the whole body CLEAR of the
        outer wall, then L and R must read OPEN twice in a row.

        Two full cells out, not one (design rule "completely out", measured
        2026-11-17: an escape ended with the banner "Escaped" while the robot
        centre was 3.5 mm INSIDE the outer-wall plane - the nose had crossed,
        the body had not). After the crossing FWD the centre sits ~half a pitch
        past the border-cell centre; each clear-out FWD adds a full pitch, so
        two of them put the centre >= one pitch past the border-cell centre =
        outer wall face + half the 250 mm body + ~50 mm margin. A blocked
        clear-out FWD (e.g. a wrongly-voted border edge that is really a wall)
        fails the primitive twice and latches a SAFE FAULT instead of a false
        ESCAPED."""
        if self._confirm_stage == 0 or self._confirm_stage == 1:
            return PlannedAction(Primitive.FWD_CELL, 1)
        if obs is None:
            self.wants_reobserve = True
            return PlannedAction(Primitive.HALT)
        self._needs_obs = True
        self._conf_tries += 1
        left, right = obs.walls.get("L"), obs.walls.get("R")
        # Bounded exit rule (requirement B, 2026-11-19). "Open" wall bits are not enough
        # (fixer#9, matrix s_mix_run2_003126): the bits map BOTH a blind channel and a
        # valid-but-far echo to "no wall" - measured live, the false-ESCAPED pose read a
        # far 815 mm echo down the exit row. But fixer#9's "no echo at all" fix would
        # NEVER confirm on the real floor (room walls / furniture within the HC-SR04 4 m
        # range echo like maze structure). Bounded instead: a side echo counts as maze
        # structure ONLY within exit_echo_near_mm (~one cell - the wall of the cell the
        # robot stands in / the doorway jambs); farther echoes are neutral. Neutral is
        # not "outside" though: the observation must also carry TRAVEL EVIDENCE - a DONE
        # crossing/clear-out leg (the front sonar worked during it, so the gates verified
        # the motion; a real room's far walls keep the front readable) or the measured
        # open-field signature (ALL channels blind; in an open field nothing can sit
        # jammed beside the robot without echoing). Without evidence the try cap ends in
        # a SAFE FAULT - the run2 pose (unverified legs + a constant far echo) must never
        # confirm. Old callers without raw states keep the fixer#9 rules (near = any
        # echo, evidence presumed).
        near = self._near_side_echo(obs)
        if left is True or right is True or near:
            self._conf_ok = 0
            self._conf_bad += 1
        elif self._outside_travel_evidence(obs):
            self._conf_ok += 1
        else:
            self._conf_ok = 0  # Require consecutive observations with affirmative evidence.
        if self._conf_ok >= 2:
            return self._halt(NavStatus.ESCAPED)
        if self._conf_bad >= 3 or self._conf_tries >= 8:
            self.fault_reason = ("escape not confirmed: side sonars still see near maze "
                                 "structure or walls, or the outside is not proven "
                                 "(no verified clear-out travel and no open-field "
                                 "all-blind observation)")
            return self._halt(NavStatus.FAULT)
        self.wants_reobserve = True
        return PlannedAction(Primitive.HALT)

    def _near_side_echo(self, obs: CellObservation) -> bool:
        """(B) A side echo NEARER than exit_echo_near_mm = maze structure beside the robot
        (the wall of its own cell / the doorway jambs: at most one pitch + mount margin
        away). With raw per-channel states a FAR echo is neutral; without them (old
        callers / unit tests) fixer#9's any-echo-denies rule is the conservative stand-in.
        """
        if obs.side_states is not None:
            for st in obs.side_states:
                if (st is not None and st[0] == "echo" and st[1] is not None
                        and st[1] <= self.exit_echo_near_mm):
                    return True
            return False
        if obs.side_echo is not None:
            return bool(obs.side_echo[0] or obs.side_echo[1])
        return False

    def _outside_travel_evidence(self, obs: CellObservation) -> bool:
        """(B) Far echoes being neutral means the observation alone cannot prove
        "outside" - the run2 pose (left 815 mm down the exit row, legs unverified) reads
        open too. Confirm only with travel evidence: a crossing/clear-out leg that
        completed DONE (its front sonar worked, so the firmware gates verified the move -
        on a real floor the room walls keep the front readable within 4 m), or the
        measured open-field signature (ALL of front+left+right blind). Raw states absent
        (old callers): presume evidence, keeping the fixer#9 wall-bit behaviour.
        """
        if self._conf_verified_leg:
            return True
        if obs.front_state is None and obs.side_states is None:
            return True  # Legacy observations without raw states.
        return (obs.front_state == ("blind", None)
                and obs.side_states == (("blind", None), ("blind", None)))

    def _begin_arrival_probe(self) -> PlannedAction:
        self.pose_provisional = True
        source = self._arrival_source
        if source is None or source.forward() != self.pose or rear_anchor_source_range(
            self.map, source, pitch_mm=self._cell_pitch_mm, front_stop_mm=self._front_stop_mm,
        ) is None:
            return self._refuse_arrival("unverified travel into unmapped goal cell")
        self._arrival_probe = True
        self._arrival_looks = 0
        self._arrival_matches = 0
        return PlannedAction(Primitive.TURN_180)

    def _refuse_arrival(self, reason: str) -> PlannedAction:
        self.fault_reason = f"arrival not confirmed: {reason}"
        return self._halt(NavStatus.FAULT)

    def _step_arrival_probe(self, obs: Optional[CellObservation]) -> PlannedAction:
        if obs is None:
            self.wants_reobserve = True
            return self._halt()
        source = self._arrival_source
        assert source is not None
        self._arrival_looks += 1
        heading = source.heading.turn_180()
        cell = None
        if obs.heading == heading and obs.front_state and obs.front_state[0] == "echo":
            cell = reanchor_blind_step(
                self.map, source, obs.front_state[1], pitch_mm=self._cell_pitch_mm,
                front_stop_mm=self._front_stop_mm,
                tolerance_mm=min(PARTIAL_BAND_MM, self._cell_pitch_mm / 3),
            )
        if cell == (source.r, source.c):
            return self._refuse_arrival("rear anchor places the robot before the goal")
        if cell is not None and cell in self.goal_cells and not self._score(Pose(*cell, heading), obs.walls)[1]:
            self._arrival_matches += 1
            if self._arrival_matches >= 2:
                self.tracker.set_pose(Pose(*cell, heading))
                self.pose_provisional = False
                self.unverified_fwd = 0
                return self._halt(NavStatus.ARRIVED)
        else:
            self._arrival_matches = 0
        if self._arrival_looks >= 3:
            return self._refuse_arrival("no unique settled rear range matched the goal")
        self.wants_reobserve = True
        return self._halt()

    def _step_a_to_b(self, here: Tuple[int, int]) -> PlannedAction:
        if here in self.goal_cells:
            m, mm = self._last_score
            if self.unverified_fwd > 0:
                return self._begin_arrival_probe()
            if mm == 0:
                self._arrival_pending = False
                return self._halt(NavStatus.ARRIVED)
            if not self._arrival_pending:
                self._arrival_pending = True      # one contradicting look may be noise: look again
                self._needs_obs = True
                self.wants_reobserve = True
                return PlannedAction(Primitive.HALT)
            self._arrival_pending = False
            if self.relocalize():
                here = (self.pose.r, self.pose.c)
                if here not in self.goal_cells:
                    return self._descend(here, self.goal_cells, NavStatus.UNREACHABLE)
                return self._halt(NavStatus.ARRIVED)
            self.fault_reason = "arrival not confirmed: observed walls contradict the map at the goal cell"
            return self._halt(NavStatus.FAULT)
        self._arrival_pending = False
        return self._descend(here, self.goal_cells, NavStatus.UNREACHABLE)

    def _step_escape(self, here: Tuple[int, int]) -> PlannedAction:
        r, c = here
        exits = self.confirmed_exits()
        here_exits = [e for e in exits if (e[0], e[1]) == here]
        if here_exits:
            self.exit_edge = here_exits[0]
            self.status = NavStatus.EXITING
            return self._action_toward(self.exit_edge[2])

        # Candidate exit right here that needs one more fresh look.  A no-echo
        # observation deliberately leaves the map edge UNKNOWN, but it is still
        # exit-candidate evidence and must be re-sampled before driving away.
        for d in self.map.border_edges(r, c):
            if (self.map.get_wall_state(r, c, d) != WallState.WALL
                    and self._exit_seen.get((r, c, d), 0) > 0
                    and self._exit_seen.get((r, c, d), 0) < self.exit_confirmations):
                if d == self.pose.heading.turn_180():
                    # L/F/R cannot re-observe an edge directly behind the car.
                    # Face the candidate instead of waiting forever for evidence
                    # that the current sensor geometry can never produce.
                    return PlannedAction(Primitive.TURN_180)
                self.wants_reobserve = True
                return PlannedAction(Primitive.HALT)

        # An unobserved border edge of this cell (sensors only cover L/F/R): face it.
        for d in self.map.border_edges(r, c):
            if self.map.get_wall_state(r, c, d) == WallState.UNKNOWN and d == self.pose.heading.turn_180():
                return PlannedAction(Primitive.TURN_180)

        if exits:
            act = self._descend(here, {(e[0], e[1]) for e in exits}, NavStatus.NO_EXIT, quiet=True)
            if act.primitive != Primitive.HALT or self.wants_reobserve:
                return act
            self.status = NavStatus.NAVIGATING
        targets = self._border_open_unconfirmed()
        targets.discard(here)  # everything observable here has been observed
        if not targets:
            if self._clear_weak_wall_evidence():
                targets = self._border_open_unconfirmed()
                targets.discard(here)
        if not targets:
            return self._halt(NavStatus.NO_EXIT)
        return self._descend(here, targets, NavStatus.NO_EXIT)

    def _clear_weak_wall_evidence(self) -> bool:
        """Demote soft sensor WALLs once before declaring no route/exit.

        A 2% side-class flip can otherwise seal a connected maze forever.  This is
        bounded map-layer clearing, analogous to Nav2's clear-and-replan recovery;
        it never authorizes blind motion because a fresh front WALL still gates FWD.
        The recovery may demote even a high-confidence wall: in an incomplete/old
        scanned map there is no provenance bit distinguishing a 20-vote sensor error
        from an explicit wall. Motion remains safe because every FWD is independently
        gated by the fresh front observation, and this recovery is bounded.

        Sources: https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/
        https://ieeexplore.ieee.org/document/9096193
        """
        recovery_budget = self.max_failures * (self.map.height + self.map.width)
        if self.known_only or self._weak_wall_recoveries >= recovery_budget:
            return False
        changed = False
        seen: Set[int] = set()
        for r in range(self.map.height):
            for c in range(self.map.width):
                for direction in Direction:
                    edge = self.map._get_edge_ref(r, c, direction)
                    if id(edge) in seen:
                        continue
                    seen.add(id(edge))
                    if edge.state == WallState.WALL:
                        edge.state = WallState.UNKNOWN
                        edge.confidence = 0.0
                        changed = True
        if changed:
            self._weak_wall_recoveries += 1
        return changed

    def _discard_soft_map_evidence(self) -> None:
        """Drop reversible sensor-only states when the cell assignment is unresolved.

        Once two cells remain equally plausible, retaining observations assigned
        since the failed move can preserve a wrong wall/open in the wrong cell.
        Explicit/verified edges carry the 20-vote anchor and remain intact.
        """
        seen: Set[int] = set()
        for r in range(self.map.height):
            for c in range(self.map.width):
                for direction in Direction:
                    edge = self.map._get_edge_ref(r, c, direction)
                    if id(edge) in seen:
                        continue
                    seen.add(id(edge))
                    if max(edge.wall_votes, edge.open_votes) < 20:
                        edge.state = WallState.UNKNOWN
                        edge.confidence = 0.0

    def _descend(self, here, targets, fail_status, quiet=False) -> PlannedAction:
        """One step down the optimistic flood-fill gradient toward ``targets``."""
        dist = flood_fill(self.map, set(targets), treat_unknown_as_open=not self.known_only)
        d_here = dist.get(here, INF)
        if d_here == INF or d_here == 0:
            if d_here == INF and fail_status in (NavStatus.NO_EXIT, NavStatus.UNREACHABLE):
                if self._clear_weak_wall_evidence():
                    return self._descend(here, targets, fail_status, quiet=quiet)
            if quiet:
                return PlannedAction(Primitive.HALT)
            return self._halt(fail_status)
        h = self.pose.heading

        def pen(d: Direction) -> int:
            if d == h:
                return 0
            return 1 if d in (h.turn_left(), h.turn_right()) else 2

        nbrs = self.map.get_neighbors(here[0], here[1], treat_unknown_as_open=not self.known_only)
        best = min(nbrs, key=lambda n: (dist.get((n[0], n[1]), INF), pen(n[2])), default=None)
        if best is None or dist.get((best[0], best[1]), INF) >= d_here:
            if quiet:
                return PlannedAction(Primitive.HALT)
            return self._halt(fail_status)
        nxt = (best[0], best[1], best[2])
        if self._last_plan is not None and self._last_plan[:2] != nxt[:2]:
            self.replans += 1  # next cell changed since the previous plan
        self._last_plan = nxt
        self.status = NavStatus.NAVIGATING
        return self._action_toward(best[2])

    # -- failed-FWD re-localisation (fix 3+4, 2026-11-17) --------------------
    def _resolve_partial_travel(self, pre_front_mm: Optional[float], post_front_mm: Optional[float],
                                cell_pitch_mm: float) -> Tuple[bool, Optional[int], Optional[float]]:
        """Re-localise after a FAILED FWD from the front-range evidence. Never assumes 0 travel.

        Evidence, strongest first:
          1. ruler: travelled = pre - post (medians taken at rest on both ends);
          2. map bands: the post-failure reading vs the map's confidently-known walls for
             the same-cell / one-cell-on hypotheses (works when the pre reading is missing);
          3. side-wall transitions of the re-sense observation (the caller's ``_fwd_hyp``
             score path; ref: http://micromouseusa.com/?p=828 wall-to-no-wall correction).
        <50% of a cell = same cell, >=50% = one cell on. Within the noise margin of a
        half-cell boundary, or the ruler and the bands disagreeing, = safe FAULT, counted
        in ``partial_travel``. Returns (decided, advanced_cells_or_None, travelled_mm_or_None).
        """
        ruler: Optional[float] = None
        if pre_front_mm is not None and post_front_mm is not None:
            t = pre_front_mm - post_front_mm
            # A failed forward command cannot create negative forward travel.
            # Therefore a larger post range is a noisy measurement of zero travel,
            # not missing evidence; discarding it lets repeated corridor patterns
            # falsely advance the pose.  Clamp the one-sided motion model at zero.
            ruler = max(0.0, t)
        band = (self._decide_from_map_bands(post_front_mm, cell_pitch_mm)
                if post_front_mm is not None else None)
        if ruler is not None and band is not None:
            # Independent cross-check: the ruler's same/advanced outcome must match the bands.
            if band != (1 if ruler / cell_pitch_mm >= 0.5 else 0):
                self.partial_travel["ambiguous"] += 1
                self.fault_reason = (
                    f"position uncertain: failed FWD travel {ruler:.0f} mm contradicts the map "
                    f"front bands (post-failure reading {post_front_mm:.0f} mm)")
                self.status = NavStatus.FAULT
                return False, None, None
        if ruler is not None:
            self.partial_travel["measured"] += 1
            pos = ruler / cell_pitch_mm
            # Boundaries between cells sit at (k + 0.5) cells of travel. Within the margin
            # of one the ruler cannot decide which side the robot is on: safe FAULT, counted.
            m = round(pos - 0.5)
            if abs(pos - (m + 0.5)) * cell_pitch_mm <= PARTIAL_TRAVEL_MARGIN_MM:
                self.partial_travel["ambiguous"] += 1
                self.fault_reason = (
                    f"position uncertain: failed FWD travel ambiguous "
                    f"({ruler:.0f} mm, {pos:.2f} cells)")
                self.status = NavStatus.FAULT
                return False, None, None
            advanced = int(pos + 0.5)               # boundaries crossed, half-up
            if not self._advance_belief(advanced, f"travelled {ruler:.0f} mm"):
                return False, None, None            # crossed a known wall / left the grid: FAULT latched
            self.partial_travel["advanced" if advanced else "same_cell"] += 1
            return True, advanced, ruler
        if band is not None:
            self.partial_travel["map_band"] += 1
            if band == 0:
                self.partial_travel["same_cell"] += 1
                return True, 0, None
            # A post-only band cannot distinguish real partial travel from a
            # wrong/old map wall. Preserve both cells and resolve from fresh
            # stationary looks before writing either cell or driving again.
            self.partial_travel["unmeasured"] += 1
            return False, None, None
        self.partial_travel["unmeasured"] += 1
        # No usable ruler (telemetry dead / no echo) and no confident bands: keep the
        # conservative not-moved belief. Score-based advancing proved noise-fragile here
        # (robust suite 2026-11-17: 8 silent one-cell errors with _fwd_hyp=True).
        return False, None, None

    def _advance_belief(self, advanced: int, evidence: str) -> bool:
        """Move the belief ``advanced`` cells along the heading after a partial-travel decision.
        False (safe FAULT latched, belief untouched) when that crosses an edge the map
        confidently knows is a wall or would leave the known grid while the move was blocked."""
        if advanced <= 0:
            return True
        target = self.pose
        for _ in range(advanced):
            if not self.map.is_inside(target.r, target.c):
                break
            st, conf = self.map.get_wall(target.r, target.c, target.heading)
            if st == WallState.WALL and conf >= 0.8:
                self.partial_travel["ambiguous"] += 1
                self.fault_reason = (
                    f"position uncertain: failed FWD ({evidence}) crosses an edge "
                    f"the map knows is a wall")
                self.status = NavStatus.FAULT
                return False
            target = target.forward()
        if not self.map.is_inside(target.r, target.c):
            # advanced out of the known grid while blocked: fail safe
            self.partial_travel["ambiguous"] += 1
            self.fault_reason = (
                f"position uncertain: failed FWD advanced {advanced} cell(s) "
                f"({evidence}) beyond the known grid")
            self.status = NavStatus.FAULT
            return False
        self.unverified_fwd += advanced
        if self.pose_provisional:
            self._possible_cells = self._translated_possible_cells(advanced)
        self.tracker.set_pose(target)
        return True

    def _front_wall_band(
        self, pose: Pose, cell_pitch_mm: float, lookahead: int = PARTIAL_MAX_LOOKAHEAD,
    ) -> Optional[Tuple[float, float]]:
        for k in range(lookahead + 1):
            cur = pose.forward(k)
            if not self.map.is_inside(cur.r, cur.c):
                return None
            st, conf = self.map.get_wall(cur.r, cur.c, pose.heading)
            if st == WallState.UNKNOWN or conf < 0.8:
                return None
            if st == WallState.WALL:
                centre = self._front_stop_mm + k * cell_pitch_mm
                return centre - PARTIAL_BAND_MM, centre + PARTIAL_BAND_MM
        return None

    def _decide_from_map_bands(self, post_front_mm: float, cell_pitch_mm: float) -> Optional[int]:
        """Which cell the robot stands in given ONLY the post-failure front reading, when the
        map confidently knows the walls ahead: 0 = same cell, 1 = one cell on, None = no
        statement (unknown edges, outside the grid, or an undecidable reading). Bands are
        ``front_stop + k*pitch +- PARTIAL_BAND_MM``: what a robot anywhere inside a cell
        reads against the k-th wall ahead."""
        here = self.pose
        fwd = here.forward()
        if not self.map.is_inside(fwd.r, fwd.c):
            return None              # probing beyond the border: a far reading proves nothing
        b0 = self._front_wall_band(here, cell_pitch_mm)
        b1 = self._front_wall_band(fwd, cell_pitch_mm)
        in0 = b0 is not None and b0[0] <= post_front_mm <= b0[1]
        in1 = b1 is not None and b1[0] <= post_front_mm <= b1[1]
        if in0 and not in1:
            return 0
        if in1 and not in0:
            return 1
        return None                  # both, neither or no bands: never guess

    def verify_side_post_travel(
        self,
        pre_l: Optional[float],
        post_l: Optional[float],
        pre_r: Optional[float],
        post_r: Optional[float],
        start_pose: Optional[Pose] = None,
        target_pose: Optional[Pose] = None,
        params: Optional[SidePostParams] = None,
    ) -> Tuple[bool, str, Optional[float], Optional[float]]:
        """Verify forward travel across a cell post using side-sonar step transitions."""
        start = start_pose or self.pose.forward(-1)
        target = target_pose or self.pose
        heading = start.heading
        start_l = self.map.get_wall(start.r, start.c, heading.turn_left()) if self.map.is_inside(start.r, start.c) else (WallState.UNKNOWN, 0.0)
        target_l = self.map.get_wall(target.r, target.c, heading.turn_left()) if self.map.is_inside(target.r, target.c) else (WallState.UNKNOWN, 0.0)
        start_r = self.map.get_wall(start.r, start.c, heading.turn_right()) if self.map.is_inside(start.r, start.c) else (WallState.UNKNOWN, 0.0)
        target_r = self.map.get_wall(target.r, target.c, heading.turn_right()) if self.map.is_inside(target.r, target.c) else (WallState.UNKNOWN, 0.0)

        p = params or SidePostParams()
        ok, side, pre_val, post_val = check_side_post_transition(
            pre_l, post_l, pre_r, post_r,
            start_l, target_l, start_r, target_r,
            p,
        )
        # Review 11-22: side-post evidence ONLY verifies this one move's travel. It never clears pose_provisional
        # or the candidate set (other evidence made the pose uncertain), never resets earlier unverified moves, and never
        # records edges. The caller just skips counting this move as unverified.
        return ok, side, pre_val, post_val

    def _note_stuck_block(self, key, travelled_mm: Optional[float], post_front_mm: Optional[float],
                          cell_pitch_mm: float) -> None:
        """Repeated zero-travel OBSTACLE blocks from one believed pose close the edge ahead (STUCK_BLOCKS_TO_WALL).
        Enough wall votes are added to outvote the stale OPEN, so the planner takes another route instead of
        re-commanding the same FWD until MAX_OBSTACLE_RECOVERY_STOPS faults the run."""
        stuck = (travelled_mm is not None and travelled_mm <= PARTIAL_TRAVEL_MARGIN_MM
                 and post_front_mm is not None and post_front_mm < self._front_stop_mm + cell_pitch_mm / 2)
        if not stuck:
            self._stuck_blocks.pop(key, None)
            return
        self._stuck_blocks[key] = self._stuck_blocks.get(key, 0) + 1
        r, c, heading = key
        if self._stuck_blocks[key] < STUCK_BLOCKS_TO_WALL or not self.map.is_inside(r, c):
            return
        edge = self.map._get_edge_ref(r, c, heading)
        self.map.add_wall_evidence(r, c, heading, True, weight=max(2, edge.open_votes - edge.wall_votes + 1))
        self._exit_seen[key] = 0

    def _vote_blocked_edge(self, start_pose: Pose, advanced: Optional[int],
                           travelled_mm: Optional[float], post_front_mm: Optional[float],
                           cell_pitch_mm: float, cells: int) -> None:
        """Wall evidence from an OBSTACLE-blocked FWD, ONLY when the measured front range
        puts the blocker at an edge ON the commanded path (fix 3, 2026-11-17).

        ``start_pose`` is the belief WHEN THE FWD WAS COMMANDED - not ``self.pose``, which
        ``_resolve_partial_travel`` may already have advanced one cell on; k is a distance
        from the START, so indexing it from the advanced pose would displace the vote.
        The blocker's distance from the START is implied = travelled + post. A wall at the
        k-th edge ahead reads implied ~= front_stop + k*pitch from ANY plausible start
        (the firmware's +-150 mm anchoring window, + noise). Vote only that k-th edge, and
        only when advanced <= k <= cells-1: a blocker implied at the DESTINATION stop
        geometry (k >= cells, e.g. ~415 mm for FWD x1) is the next cell's far wall seen
        PAST an open edge - the offset-start false block of soak seed 51 (implied 328 mm) -
        and must never vote, let alone seal an exit candidate; k < advanced is an edge the
        belief just CROSSED (the robot drove past it: the blocker is not there). Extra
        guards: the first edge is voted only when the pre-move observation actually saw a
        wall there (otherwise something appeared INSIDE the cell: an obstacle, not the
        edge), and an edge the map already believes OPEN is never voted by a collision
        (real observations outvote it)."""
        if travelled_mm is None or post_front_mm is None:
            return
        if not self.map.is_inside(start_pose.r, start_pose.c):
            return
        implied = travelled_mm + post_front_mm
        k = int((implied - self._front_stop_mm + cell_pitch_mm / 2) // cell_pitch_mm)
        residual = abs(implied - (self._front_stop_mm + k * cell_pitch_mm))
        if not ((advanced or 0) <= k <= cells - 1 and residual <= PARTIAL_BAND_MM):
            return
        target = start_pose.forward(k)
        if not self.map.is_inside(target.r, target.c):
            return
        if k == 0 and (not self._trail or self._trail[-1].walls.get("F") is not True):
            return    # no wall was seen at that edge before moving: the blocker appeared inside the cell
        # A geometrically verified edge stop is new direct evidence and must be
        # allowed to reverse an earlier false OPEN posterior. The guards above
        # exclude interior obstacles and edges already crossed by the robot.
        self.map.add_wall_evidence(target.r, target.c, start_pose.heading, True, weight=2)
        self._exit_seen[(target.r, target.c, start_pose.heading)] = 0   # never confirm an exit through a blocker

    def _commit_fwd_travel_unverified(self, action: "PlannedAction", why: str) -> None:
        """Requirement A (review 2026-11-19, S-MIX run2): the firmware ended the FWD
        with NO valid front echo the whole move. It must NEVER be a silent DONE-style
        advance (run2: six blind DONEs advanced the belief 3->6 on a robot that never
        moved, then "Escaped" 31 cm inside).

        LIVE-MEASURED GEOMETRY CONSTRAINT (2026-11-19, 4x4 seed 11, exit (3,3,E), live
        repro logs/soak matrix s_mix 023055 + a dedicated stack repro): the exit ROW is
        open all the way out, so the front ray LEAVES THE MAZE one or more cells before
        the exit cell - the traverse FWDs down that row are legitimately whole-move-blind
        (a ~1095 mm doorway-jamb echo, then nothing), and inside a uniform corridor the
        side sonars read the same near walls at every cell: NO sensor evidence can
        localize there. Freezing the belief (the literal "do not advance") makes such
        mazes un-escapable - measured: the run ends in this method's SAFE FAULT with the
        belief 3 cells behind the robot. Design that satisfies both the
        ESCAPE-works rule and requirement A's no-silent-advance rule:
          * SEARCH: advance the belief ONE cell PROVISIONALLY - never silently: the move
            is counted (``unverified_fwd``), logged by the caller, REFUSED when the map
            confidently knows the edge ahead is a wall (a jam), and it can never claim
            ESCAPED by itself: the escape claim is gated by the confirm stage below.
            A jam therefore walks the belief to the grid edge and into the confirm
            stage, which denies from the near/far side evidence -> SAFE FAULT, and a
            dead-sonar jam against a known wall faults at once.
          * EXITING crossing / CONFIRMING_EXIT clear-out: enter/advance the confirmation
            stage UNVERIFIED; the bounded side-echo rule + travel evidence at the
            observations decide ESCAPED vs SAFE FAULT (requirement B).
        A hard cap of twice the maze dimension bounds the provisional walk (a real
        traverse is at most rows+cols cells).
        """
        self.unverified_fwd += 1
        self.pose_provisional = True
        self._trail.clear()
        self.consecutive_failures = 0          # its own counted failure class, not the generic one
        self._fwd_hyp = False                  # never the score-based advance
        if self.status == NavStatus.EXITING:
            self.status = NavStatus.CONFIRMING_EXIT
            self._confirm_stage = 0
            self._conf_ok = self._conf_bad = self._conf_tries = 0
            self._conf_verified_leg = False    # the crossing itself was unverified
            self._trail.clear()
            return
        if self.status == NavStatus.CONFIRMING_EXIT:
            self._confirm_stage = min(self._confirm_stage + 1, 2)
            self._trail.clear()
            return
        # SEARCH: provisional, never-silent advance (see the docstring).
        cap = 2 * (self.map.height + self.map.width)
        tgt = self.pose.forward()
        edge_known_wall = False
        if self.map.is_inside(self.pose.r, self.pose.c):
            st, conf = self.map.get_wall(self.pose.r, self.pose.c, self.pose.heading)
            edge_known_wall = (st == WallState.WALL and conf >= 0.8)
        if edge_known_wall or self.unverified_fwd > cap:
            self.fault_reason = (
                f"FWD travel unverified {self.unverified_fwd}x "
                f"({'against a known wall' if edge_known_wall else 'too many blind moves'}; "
                f"front sonar blind for whole moves: jammed or faulty) - {why}")
            self.status = NavStatus.FAULT
            return
        if not self.map.is_inside(tgt.r, tgt.c):
            # the provisional walk crossed the believed-open border: judge OUTSIDE by
            # the confirm stage (bounded side echo + travel evidence), never by the
            # advance itself.
            self.status = NavStatus.CONFIRMING_EXIT
            self._confirm_stage = 0
            self._conf_ok = self._conf_bad = self._conf_tries = 0
            self._conf_verified_leg = False
            self._trail.clear()
            return
        self._remember_possible_blind_positions()
        self.tracker.set_pose(tgt)             # provisional: counted, logged, confirm-gated
        self.needs_resync = True               # STOP + fresh observation before planning on

    # -- execution feedback -------------------------------------------------
    def commit(self, action: PlannedAction, success: bool, reason: str = "", link_lost: bool = False,
               reason_code: Optional[int] = None, pre_front_mm: Optional[float] = None,
               post_front_mm: Optional[float] = None, cell_pitch_mm: Optional[float] = None,
               full_move: bool = False) -> None:
        """
        Report the outcome of the primitive returned by ``step``.

        A failed primitive is NEVER assumed done: the pose/heading belief is kept and the caller
        re-senses with a STOP. Policy:
          * LINK_LOST: FAULT 'link lost' at once, never retried.
          * FWD_CELL stopped by an OBSTACLE: first re-place the belief from the partial-travel
            evidence (``_resolve_partial_travel``: pre/post front ruler, else the post reading
            vs the map bands; <50% of a cell = same cell, >=50% = one cell on, ambiguous =
            safe FAULT). Wall evidence is added ONLY when the measured front range puts the
            blocker at an edge ON the commanded path (``_vote_blocked_edge``); a collision
            NEVER seals an exit candidate. Then replan (not a fault).
          * other failed FWD (timeout / abort): the same partial-travel decision when front
            data exists (fix 4: after ANY failed FWD); unmeasured failures fall back to the
            side-wall-transition score on the re-sense, retry once.
          * failed turn: re-sense, retry once. A second consecutive failure -> FAULT.
        FAULT is final: the user must re-arm / restart.
        """
        if action.primitive == Primitive.HALT:
            return
        if cell_pitch_mm is not None:
            self._cell_pitch_mm = float(cell_pitch_mm)
        cell_pitch_mm = self._cell_pitch_mm     # every helper below gets the owner's pitch, never None
        if not success and link_lost:
            self.consecutive_failures += 1
            self.fault_reason = "link lost"
            self.status = NavStatus.FAULT
            return
        if not success:
            why = reason or "primitive failed"
            if self.verifying_arrival:
                self._refuse_arrival(f"rear probe turn failed ({why})")
                return
            if self.mode == NavMode.SCAN and action.primitive != Primitive.FWD_CELL:
                self.consecutive_failures += 1
                if self.consecutive_failures > self.scan_turn_retry_limit:
                    self.pose_provisional = True
                    self._scan_incomplete(
                        f"scan turn failed {self.consecutive_failures} times ({why})")
                    return
                # Do not guess whether a timeout happened before or after the physical turn. Stop and consume the
                # next stationary absolute-heading observation; _step_scan_continue either accepts the measured
                # cardinal or retries once when the heading proves the robot did not turn.
                self._scan_failed_turn = (action, self.pose.heading)
                self.needs_resync = True
                self._needs_obs = True
                return
            if action.primitive == Primitive.FWD_CELL and (self.mode == NavMode.SCAN or self.known_only):
                if self.mode == NavMode.SCAN and (pre_front_mm is not None or post_front_mm is not None):
                    # The brain supplies stationary pre/post medians for failed primitives too. Use that physical
                    # ruler before escalating to blind re-localisation: equal ranges prove no motion, while a clear
                    # >half-cell delta advances the belief and records only the measured crossing. Markov/grid
                    # localisation is the fallback for genuinely missing/ambiguous evidence, not the first response.
                    # See Probabilistic Robotics ch. 7-8 (measurement update before active disambiguation):
                    # https://docs.ufpr.br/~danielsantos/ProbabilisticRobotics.pdf
                    start_pose = self.pose
                    decided, advanced, _travelled_mm = self._resolve_partial_travel(
                        pre_front_mm, post_front_mm, cell_pitch_mm)
                    if self.status == NavStatus.FAULT:
                        self.status = NavStatus.SCAN_INCOMPLETE
                        return
                    if decided:
                        self._fwd_hyp = False
                        self._fwd_candidate = None
                        self._blind_scan_source = None
                        self.pose_provisional = False
                        self.pose_certain = True
                        if self.scan is not None:
                            self.scan.pose_provisional = False
                        for cell_index in range(advanced or 0):
                            crossed = start_pose.forward(cell_index)
                            self.record_verified_traversal(crossed.r, crossed.c, crossed.heading)
                        self.unverified_fwd = 0
                        self.needs_resync = True
                        self._needs_obs = True
                        self._retry = None
                        return
                if (
                    self.mode == NavMode.SCAN
                    and action.count == 1
                    and reason_code == TRAVEL_UNVERIFIED_REASON
                    and full_move
                ):
                    tgt = self.pose.forward(action.count)
                    edge_known_wall = False
                    if self.map.is_inside(self.pose.r, self.pose.c):
                        st, conf = self.map.get_wall(self.pose.r, self.pose.c, self.pose.heading)
                        edge_known_wall = (st == WallState.WALL and conf >= 0.8)
                    if self.map.is_inside(tgt.r, tgt.c) and not edge_known_wall:
                        self.consecutive_failures = 0
                        self.obstacle_blocks = 0
                        self.unverified_fwd += 1
                        self.steps_count += 1
                        if self._trail:
                            self._trail[-1].prims.append((action.primitive, action.count))
                        self._note_scan_crossing()
                        self.tracker.on_primitive_done(action.primitive, action.count)
                        self._needs_obs = True
                        return
                self.unverified_fwd += 1
                self.pose_provisional = True
                if self.scan is not None:
                    self.scan.pose_provisional = True
                self._trail.clear()
                if self.unverified_fwd > self.unverified_fwd_limit:
                    self._scan_incomplete("position uncertain: repeatedly unverified forward travel")
                    return
                self._blind_scan_source = self.pose
                self._blind_scan_probe = False
                self._blind_scan_looks = 0
                return
            if action.primitive == Primitive.FWD_CELL and reason_code == TRAVEL_UNVERIFIED_REASON:
                self._commit_fwd_travel_unverified(action, why)
                return
            if action.primitive == Primitive.FWD_CELL and reason_code == OBSTACLE_REASON:
                self.obstacle_blocks += 1
                start_pose = self.pose          # belief when the FWD was commanded (vote edge)
                cells = max(1, action.count)
                # --- partial travel: never assume 0 travel after a blocked FWD ---
                decided, advanced, travelled_mm = self._resolve_partial_travel(
                    pre_front_mm, post_front_mm, cell_pitch_mm)
                if self.done:                   # ambiguous evidence latched a safe FAULT
                    return
                # With only post-failure evidence, preserve same-cell/one-cell
                # hypotheses for stationary re-looks; do not translate or write
                # the map from the post-only band itself.
                self._fwd_hyp = not decided and post_front_mm is not None
                self._fwd_candidate = None
                # --- wall evidence only when the blocker sits at an edge's geometry ---
                if not self.pose_provisional:
                    self._vote_blocked_edge(start_pose, advanced, travelled_mm, post_front_mm,
                                            cell_pitch_mm, cells)
                key = (start_pose.r, start_pose.c, start_pose.heading)
                self._note_stuck_block(key, travelled_mm, post_front_mm, cell_pitch_mm)
                if key in self._exit_seen:
                    # A collision NEVER seals an exit candidate: just drop its confirmations.
                    self._exit_seen[key] = 0
                if self.exit_edge == key:
                    self.exit_edge = None
                    self.status = NavStatus.NAVIGATING
                if self.obstacle_blocks >= MAX_OBSTACLE_RECOVERY_STOPS:
                    self.fault_reason = f"FWD_CELL blocked repeatedly ({why})"
                    self.status = NavStatus.FAULT
                    return
                self.needs_resync = True
                self._retry = None   # plan again with the new wall evidence
                return
            # Any OTHER failed FWD: partial travel from the same evidence when the front
            # data exists (fix 4: after ANY failed or aborted FWD); only a fully unmeasured
            # failure keeps the score-based moved/not-moved fallback on the re-sense.
            decided, advanced, _ = (False, None, None)
            if action.primitive == Primitive.FWD_CELL and (
                    pre_front_mm is not None or post_front_mm is not None):
                decided, advanced, _ = self._resolve_partial_travel(
                    pre_front_mm, post_front_mm, cell_pitch_mm)
                if self.done:
                    return
            self.consecutive_failures += 1
            # Generic timeouts are retried within the same bounded budget even while
            # exiting. A real wall is reported through OBSTACLE_BLOCKED and remains
            # governed by the obstacle gate; link loss is final above. This avoids
            # turning two no-motion timeouts into a false position-ambiguous FAULT.
            failure_limit = self.max_failures
            if self.consecutive_failures >= failure_limit:
                failure_count = (
                    "twice" if self.consecutive_failures == 2
                    else f"{self.consecutive_failures} times")
                if action.primitive == Primitive.FWD_CELL:
                    pos_note = "" if decided else "; position ambiguous"
                    self.fault_reason = (
                        f"{action.primitive} failed {failure_count} ({why}){pos_note}")
                else:
                    self.fault_reason = f"{action.primitive} failed {failure_count} ({why})"
                self.status = NavStatus.FAULT
                return
            self.needs_resync = True
            self._retry = None if advanced else action   # advanced: re-plan, never re-drive blindly
            self._fwd_hyp = action.primitive == Primitive.FWD_CELL and not decided
            self._fwd_candidate = None
            return
        self.consecutive_failures = 0
        self.obstacle_blocks = 0
        if action.primitive == Primitive.FWD_CELL:
            if self.mode == NavMode.A_TO_B:
                self._arrival_source = (
                    self.pose if action.count == 1 and not self.pose_provisional and not self.unverified_fwd else None
                )
            self.unverified_fwd = 0
            if self.pose_provisional:
                self._possible_cells = self._translated_possible_cells(action.count)
            self._note_scan_crossing()
        elif action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180):
            if self.post_turn_close_front and post_front_mm is not None and post_front_mm < 60.0:
                self.post_turn_close_front_looks = 2
                if self.scan is not None:
                    self.scan.post_turn_close_front_looks = 2
        self.steps_count += 1
        if self._trail:
            self._trail[-1].prims.append((action.primitive, action.count))
        self.tracker.on_primitive_done(action.primitive, action.count)
        self._needs_obs = True
        if self.status == NavStatus.CONFIRMING_EXIT and action.primitive == Primitive.FWD_CELL:
            # Each completed clear-out FWD advances the stage; stage 2 starts the
            # side-sonar confirmation (see _step_confirm_exit). DONE also means the front
            # sonar worked during the leg, so the firmware gates verified the travel -
            # requirement B travel evidence for the confirmation.
            self._conf_verified_leg = True
            self._confirm_stage = min(self._confirm_stage + 1, 2)
            self._trail.clear()
            return
        if self.status == NavStatus.EXITING and action.primitive == Primitive.FWD_CELL:
            if not self.map.is_inside(self.pose.r, self.pose.c):
                # Crossed the believed border. NOT escaped yet: sensors must confirm outside.
                self.status = NavStatus.CONFIRMING_EXIT
                self._confirm_stage = 0
                self._conf_ok = self._conf_bad = self._conf_tries = 0
                self._conf_verified_leg = True     # the DONE crossing verified its travel
