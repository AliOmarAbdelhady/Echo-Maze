"""Nearest-frontier exploration of confirmed-open edges in a finite maze."""

import itertools
import time
from dataclasses import dataclass, field
from enum import StrEnum

from .flood_fill import INF, flood_fill
from .maze_map import MazeMap
from .types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState


Cell = tuple[int, int]
Edge = tuple[int, int, Direction]


class ScanOutcome(StrEnum):
    MOVE = "MOVE"
    REOBSERVE = "REOBSERVE"
    COMPLETE = "COMPLETE"
    INCOMPLETE = "INCOMPLETE"


@dataclass(frozen=True)
class ScanDecision:
    outcome: ScanOutcome
    action: PlannedAction = PlannedAction(Primitive.HALT)
    reason: str = ""


@dataclass
class _EdgeEvidence:
    wall: bool
    looks: int
    disputed: bool
    certain_looks: int = 0
    updated_t: float = 0.0
    visit_cells: set[tuple[int, int]] = field(default_factory=set)


def _edge(r: int, c: int, direction: Direction) -> Edge:
    """One key for an undirected edge, including edges on the perimeter."""
    if direction == Direction.SOUTH:
        return r - 1, c, Direction.NORTH
    if direction == Direction.WEST:
        return r, c - 1, Direction.EAST
    return r, c, direction


class ScanExplorer:
    """Confirm edges at trusted poses, and plan one primitive at a time."""

    def __init__(
        self,
        maze: MazeMap,
        root: Cell,
        max_front_looks: int = 4,
        max_blind_looks: int = 3,
        *,
        flank_walls: bool = True,
        max_uncertain_front_looks: int = 3,
        max_total_looks: int | None = None,
        far_echo_k0_two_hypothesis: bool = True,
        total_look_bound: bool = True,
        completion_seal_gate: bool = True,
        no_direct_open_to_wall: bool = True,
        reanchor_lateral_verify: bool = True,
        post_turn_close_front: bool | None = None,
        **kwargs,
    ):
        if "max_uncertain_looks" in kwargs:
            max_uncertain_front_looks = kwargs["max_uncertain_looks"]
        if "max_total_looks" in kwargs:
            max_total_looks = kwargs["max_total_looks"]
        if not maze.is_inside(*root):
            raise ValueError("scan start is outside the maze")
        if maze.known_border:
            # BUG-3 review (R30b): the guard is load-bearing. A pre-seeded perimeter is never UNKNOWN, so it is
            # never a frontier and the scan can claim COMPLETE without ever observing the border - the exit gap
            # would stay a pre-seeded (unverified, possibly wrong) WALL. Scan with known_border=False
            # (brain_node always does); only re-localisation helpers may run on a known map.
            raise ValueError(
                "scan needs a map with an unknown perimeter (known_border=False): a pre-seeded border "
                "would let the scan COMPLETE without discovering the exit"
            )
        if max_front_looks < 2:
            raise ValueError("scan needs at least two front looks per edge")
        self.map = maze
        self.root = root
        self.max_front_looks = max_front_looks
        self.max_uncertain_front_looks = max(1, int(max_uncertain_front_looks))
        self.max_total_looks = (
            max(1, int(max_total_looks))
            if max_total_looks is not None
            else max(6, max_front_looks + 2)
        )
        self.flank_walls = flank_walls
        # Batch-7 RCA (b): hard bound on blind (no-echo) head-on looks of ONE edge. Blind looks never count into
        # ``_front_looks`` (batch-1 pins that), so they need their own budget: after ``max_blind_looks`` REOBSERVEs the
        # edge is parked as UNRESOLVED (never OPEN, never a frontier) and the scan continues elsewhere.
        self.max_blind_looks = max(1, int(max_blind_looks))
        self.complete = False
        self.pose_provisional: bool = False
        self.clamped_recentre_looks: int = 0
        self.post_turn_close_front_looks: int = 0
        self.far_echo_k0_two_hypothesis = bool(kwargs.get("far_echo_k0_two_hypothesis", far_echo_k0_two_hypothesis))
        self.total_look_bound = bool(kwargs.get("total_look_bound", total_look_bound))
        self.completion_seal_gate = bool(kwargs.get("completion_seal_gate", completion_seal_gate))
        self.no_direct_open_to_wall = bool(kwargs.get("no_direct_open_to_wall", no_direct_open_to_wall))
        self.reanchor_lateral_verify = bool(kwargs.get("reanchor_lateral_verify", reanchor_lateral_verify))
        raw_post_turn = kwargs.get("post_turn_close_front", post_turn_close_front)
        self.post_turn_close_front = bool(self.reanchor_lateral_verify if raw_post_turn is None else raw_post_turn)
        self.fa_certain_max_sigma_mm = float(kwargs.get("fa_certain_max_sigma_mm", 90.0))
        self.lateral_untrusted_sigma_mm = float(kwargs.get("lateral_untrusted_sigma_mm", 100.0))
        self._traversed_edges: set[Edge] = set()
        self._edges_ever_open: set[Edge] = set()
        self._edges_ever_disputed: set[Edge] = set()
        self._edges_flipped: set[Edge] = set()
        self._edges_certain_head_on_looks: dict[Edge, int] = {}
        self.two_hypothesis_marker = None
        self._evidence: dict[Edge, _EdgeEvidence] = {}
        self._front_looks: dict[Edge, int] = {}
        self._uncertain_front_looks: dict[Edge, int] = {}
        self._pose_certain: bool = True
        self._front_echo_seen = False
        # R34 defence in depth: head-on OPEN commits (edge -> (directed pose, pose-change count, front mm)) and the pose-change clock.
        self._head_on_open_commits: dict[Edge, tuple[tuple[int, int, Direction], int, float | None]] = {}
        self._pose_changes: int = 0
        self._last_obs_pose: tuple[int, int, Direction] | None = None
        self._probe_counts: dict[Edge, int] = {}
        # Batch-7 RCA (P-A): probe credit = (reported back-off mm, directed pose it was earned at). Kept until the pose or
        # heading changes (NOT consumed by the first look), honoured for interior and border edges.
        self._probe_credit: dict[Edge, tuple[float, tuple]] = {}
        self._blind_looks: dict[Edge, int] = {}
        self._post_probe_blind: dict[Edge, int] = {}
        self._border_no_echo_looks: dict[Edge, int] = {}
        self._border_substitute_edge: Edge | None = None
        self._obs_visit_cell: Cell | None = None
        self._visit_close_front: dict[Direction, float] = {}
        self._border_guard_logged: set[tuple[Cell, Direction]] = set()
        self._unresolved_non_frontier: set[Edge] = set()
        self._unresolved_reasons: dict[Edge, str] = {}
        # ZC-MARKOV (2026-11-27): edges the robot crossed WITHOUT a trusted pose - recovery FWDs whose travel verdict was
        # NO_DATA / MISMATCH / far-echo, and verified traversals recorded while the pose was recovering. Passable for
        # reachability and travel planning only: never written to the map, still UNKNOWN, still a frontier, dropped as
        # soon as the map states the edge. Without them ``decide`` ended "current cell disconnected from scan start"
        # behind the robot's own path in 11 of 18 audited scans (batch-1795801288024559433 seed 495787).
        self._provisional_edges: dict[Edge, str] = {}
        # Edges believed OPEN on camera-less evidence that repeatedly STALLED the robot (trusted k=0 travel): never re-promoted,
        # never a frontier, never planned through, and the scan can no longer claim COMPLETE while one is reachable.
        self._blocked_edges: dict[Edge, str] = {}
        # R3 (2026-11-20 replay RCA): the pivots executed during the CURRENT cell visit. Every pivot
        # scrubs the chassis (415 measured: mean 27.8 mm, p90 57, max 112; per visit 1/2/3 turns
        # accumulate to p90 47/68/100 mm), so the look policy must not waste them: back-to-back
        # pivots that cancel (TURN_180 x2, L90+R90) and L90-180-180-L90 chains were measured in the
        # batch-7 replays (A1: 540 deg of pivots in one cell, A3: 9 x TURN_180 in the scan).
        self._visit_cell: Cell | None = None
        self._visit_heading: Direction | None = None
        self._visit_prev_heading: Direction | None = None   # heading before the last pivot this visit
        self._edge_revision = 0
        self.edge_log: list[str] = []         # drained + logged by brain_node (diagnostics: which looks set each edge)
        self._gate_demoted: set[Edge] = set()   # walls demoted once by the A2 completion gate
        self._pivot_revision = 0
        self._travel_target: Cell | None = None
        self._travel_dir_hint: Direction | None = None
        self._reanchor_detour_used: bool = False
        self._reanchor_target: tuple[int, int, Direction] | None = None
        self._reanchor_steps: int = 0
        self.reason: str = ""

    def _clear_visit_close_front(self) -> None:
        self._obs_visit_cell = None
        self._visit_close_front.clear()
        self._border_guard_logged.clear()

    def reset_retries(self) -> None:
        """Allow another look after an explicit Resume without clearing the map (stalled edges get a fresh chance too)."""
        self._front_looks.clear()
        self._uncertain_front_looks.clear()
        self._blocked_edges.clear()
        self._blind_looks.clear()
        self._post_probe_blind.clear()
        self._border_no_echo_looks.clear()
        self._clear_visit_close_front()
        self._unresolved_non_frontier.clear()
        self._unresolved_reasons.clear()
        self._provisional_edges.clear()      # ZC-MARKOV: a new scan trusts no crossing of the previous one
        self._reanchor_detour_used = False
        self._reanchor_target = None
        self._reanchor_steps = 0

    def record_probe(self, r: int, c: int, direction: Direction, displaced_mm: float = 40.0) -> None:
        """Record that the firmware's bounded post-turn reverse (back-off) was executed for this directed pose.

        The credit stays valid until the pose or heading changes; a new probe starts a fresh blind-look window.
        """
        key = _edge(r, c, direction)
        if displaced_mm >= 30.0:
            self._probe_credit[key] = (displaced_mm, (r, c, direction))
            self._blind_looks[key] = 0
            self._post_probe_blind[key] = 0
        self._probe_counts[key] = self._probe_counts.get(key, 0) + 1
        if self._probe_counts[key] > 2:
            self._probe_credit.pop(key, None)
            self.mark_unresolved(r, c, direction, "more than 2 back-off probes on the same edge without a resolution")

    def probe_credit_mm(self, r: int, c: int, direction: Direction) -> float:
        entry = self._probe_credit.get(_edge(r, c, direction))
        return entry[0] if entry is not None and entry[1] == (r, c, direction) else 0.0

    def blind_looks(self, r: int, c: int, direction: Direction) -> int:
        return self._blind_looks.get(_edge(r, c, direction), 0)

    def mark_unresolved(self, r: int, c: int, direction: Direction, why: str) -> None:
        """Park an edge as UNRESOLVED: stays UNKNOWN, is never a frontier again, and the scan can no longer claim COMPLETE."""
        key = _edge(r, c, direction)
        self._unresolved_non_frontier.add(key)
        self._unresolved_reasons[key] = why
        self._probe_credit.pop(key, None)
        self.reason = "unresolved edges: " + "; ".join(
            f"{k[:2]}{k[2].name[0]}: {self._unresolved_reasons.get(k, '?')}"
            for k in sorted(self._open_unresolved(), key=lambda e: (e[0], e[1], int(e[2]))))

    def _edge_state(self, edge: Edge) -> WallState:
        """Map state of a NORMALISED edge key. ``_edge`` maps a SOUTH/WEST border edge to a cell one outside the grid
        ((-1, c, NORTH) / (r, -1, EAST)); the map only answers for in-bounds cells, so ask from the inside cell instead."""
        r, c, d = edge
        if not self.map.is_inside(r, c):
            if d == Direction.NORTH:
                return self.map.get_wall_state(r + 1, c, Direction.SOUTH)
            if d == Direction.EAST:
                return self.map.get_wall_state(r, c + 1, Direction.WEST)
        return self.map.get_wall_state(r, c, d)

    def _open_unresolved(self) -> list[Edge]:
        """Unresolved edges that are still UNKNOWN on the map (later evidence - a traversal, a wall look - clears them)."""
        return [e for e in self._unresolved_non_frontier if self._edge_state(e) == WallState.UNKNOWN]

    def observe(
        self,
        pose: Pose,
        obs: CellObservation,
        *,
        trusted: bool = True,
        displaced_mm: float = 0.0,
        pose_certain: bool = True,
        pose_provisional: bool = False,
        clamped_recentre: bool = False,
        two_hypothesis_marker: bool = False,
        post_turn_close: bool = False,
        sigma_fa: float | None = None,
        sigma_lat: float | None = None,
        recent_front_mm: float | None = None,
        blanking_active: bool = False,
    ) -> None:
        """Consume one fresh, stationary observation in the supplied pose frame."""
        r, c, heading = pose.as_tuple()
        if not trusted or self.complete or not self.map.is_inside(r, c):
            return
        here = (r, c)
        if self._obs_visit_cell != here:
            self._clear_visit_close_front()
            self._obs_visit_cell = here
        for front_val in (
            obs.front_state[1] if (obs.front_state is not None and obs.front_state[1] is not None) else None,
            recent_front_mm,
        ):
            if front_val is not None and front_val <= 60.0:
                prev = self._visit_close_front.get(heading)
                self._visit_close_front[heading] = front_val if prev is None else min(prev, front_val)
        if self._last_obs_pose != (r, c, heading):
            self._pose_changes += 1
            self._last_obs_pose = (r, c, heading)
        is_provisional = pose_provisional or getattr(self, "pose_provisional", False)
        is_clamped_recentre = clamped_recentre or getattr(self, "clamped_recentre_looks", 0) > 0
        has_hyp_marker = (
            (two_hypothesis_marker or bool(getattr(self, "two_hypothesis_marker", None)))
            if self.far_echo_k0_two_hypothesis
            else False
        )
        effective_certain = (
            pose_certain
            and not has_hyp_marker
            and not is_provisional
            and not is_clamped_recentre
        )
        self._pose_certain = effective_certain
        if obs.front_state is not None and obs.front_state[0] == "echo":
            self._front_echo_seen = True

        border = self.map.border_edges(r, c)
        key = _edge(r, c, heading)
        is_border_head_on = heading in border
        # A probe credit only lives at the directed pose it was earned at: any pose/heading change drops it.
        here_pose = (r, c, heading)
        for k in [k for k, (_, p) in self._probe_credit.items() if p != here_pose]:
            del self._probe_credit[k]
        credit = self._probe_credit.get(key)
        effective_disp = max(displaced_mm, credit[0] if credit is not None else 0.0)
        is_probed = (effective_disp >= 30.0)

        # Check post-probe resolutions on boundary edges (Review requirement 2)
        if is_border_head_on and is_probed:
            # Case 1: valid echo <= 120 mm after probe -> WALL look
            if obs.front_state is not None and obs.front_state[0] == "echo":
                echo_mm = obs.front_state[1]
                if echo_mm is not None and echo_mm <= 120.0 and effective_certain:
                    self.record_wall(r, c, heading)   # verified wall only from a certain pose (A2)
                    return
            # Case 2: second blind look after probe (displacement >= 30 mm) and sides give valid echo
            is_blind_after_probe = (
                obs.front_state is not None
                and (obs.front_state[0] == "blind" or (obs.front_state[1] is not None and obs.front_state[1] <= 20.0))
            )
            sides_valid = (obs.side_echo is None) or any(obs.side_echo)
            if is_blind_after_probe and sides_valid:
                if not effective_certain:
                    # Require pose_certain for Case 2 exit promotion.
                    # If the pose is not certain, count the blind and uncertain looks so exploration
                    # is bounded, and drop probe credit once max_blind_looks is reached.
                    self._blind_looks[key] = self._blind_looks.get(key, 0) + 1
                    front = (r, c, heading)
                    self._uncertain_front_looks[front] = self._uncertain_front_looks.get(front, 0) + 1
                    if self._blind_looks[key] >= self.max_blind_looks:
                        self._probe_credit.pop(key, None)
                    return
                # Edge resolves OPEN (exit/far, NOT traversable for boundary)
                self.map.set_wall(r, c, heading, WallState.OPEN, confidence=1.0)
                self._edges_ever_open.add(key)
                self._provisional_edges.pop(key, None)     # ZC-MARKOV: surveyed by the blind-after-probe rule
                self._evidence[key] = _EdgeEvidence(
                    wall=False, looks=2, disputed=False, certain_looks=2,
                    updated_t=time.monotonic(), visit_cells={(r, c)},
                )
                return

        # Blind = firmware/bridge invalid flag (no echo / sentinel) or below physical deadband (<= 20 mm, robot_config.h:131)
        is_front_blind = (
            obs.front_state is not None
            and (obs.front_state[0] == "blind" or (obs.front_state[1] is not None and obs.front_state[1] <= 20.0))
        )
        if (obs.front_state is not None and obs.front_state[0] == "echo" and not is_front_blind
                and key in self._post_probe_blind):
            self._post_probe_blind[key] = 0      # a valid head-on echo contradicts the "blind after probe" chain
        if not is_front_blind:
            self._border_no_echo_looks.pop(key, None)
        if (is_front_blind and self.map.get_wall_state(r, c, heading) == WallState.UNKNOWN
                and key not in self._blocked_edges and key not in self._unresolved_non_frontier):
            self._blind_looks[key] = self._blind_looks.get(key, 0) + 1
            # Batch-7 RCA (P-A) probe closure for INTERIOR edges. After the firmware's reverse the nose is >= ~31 mm from any
            # wall that put it into the dead zone, so a wall would echo; blind before (the back-off trigger) AND blind after
            # the reverse therefore means no wall. Needs a real no-echo (not a <= 20 mm reading: that means the reverse did
            # not move the nose), valid side echoes, and two fresh looks (border edges keep their immediate rule above).
            is_no_echo = obs.front_state is not None and obs.front_state[0] == "blind"
            is_real_no_echo = is_no_echo and obs.front_state[1] is None
            sides_valid = (obs.side_echo is None) or any(obs.side_echo)
            dr, dc = heading.delta
            is_both_inside = self.map.is_inside(r, c) and self.map.is_inside(r + dr, c + dc)
            if is_border_head_on and not is_probed:
                sigma_axes_ok = (
                    sigma_fa is not None
                    and sigma_lat is not None
                    and sigma_fa < self.fa_certain_max_sigma_mm
                    and sigma_lat < self.lateral_untrusted_sigma_mm
                )
                close_front_mm = self._visit_close_front.get(heading)
                if is_real_no_echo and effective_certain and sigma_axes_ok and sides_valid:
                    if blanking_active or close_front_mm is not None:
                        self._border_no_echo_looks.pop(key, None)
                        reasons = []
                        if close_front_mm is not None:
                            reasons.append(f"front reading {close_front_mm:.1f} mm <= 60 mm on {heading.name} in this cell visit")
                        if blanking_active:
                            reasons.append("blanking heuristic active")
                        if (here, heading) not in self._border_guard_logged:
                            self._border_guard_logged.add((here, heading))
                            self.edge_log.append(
                                f"edge ({r},{c},{heading.name}) border_exit_certain_pose withheld: {'; '.join(reasons)}"
                            )
                    elif self._border_substitute_edge is not None and self._border_substitute_edge != key:
                        cnt = self._border_no_echo_looks.get(key, 0) + 1
                        self._border_no_echo_looks[key] = cnt
                        if cnt >= 2:
                            sr, sc, sd = self._border_substitute_edge
                            self._border_no_echo_looks.pop(key, None)
                            self.mark_unresolved(
                                r, c, heading,
                                f"second border blind candidate withheld: ({sr},{sc},{sd.name}) already promoted via border_exit_certain_pose",
                            )
                            self.edge_log.append(
                                f"edge ({r},{c},{heading.name}) withheld/UNRESOLVED: border_exit_certain_pose limit (1/scan) already used on ({sr},{sc},{sd.name})"
                            )
                        return
                    else:
                        cnt = self._border_no_echo_looks.get(key, 0) + 1
                        self._border_no_echo_looks[key] = cnt
                        if cnt >= 2:
                            self.map.set_wall(r, c, heading, WallState.OPEN, confidence=1.0)
                            self._edges_ever_open.add(key)
                            self._provisional_edges.pop(key, None)
                            self._evidence[key] = _EdgeEvidence(
                                wall=False, looks=cnt, disputed=False, certain_looks=cnt,
                                updated_t=time.monotonic(), visit_cells={(r, c)},
                            )
                            self._border_substitute_edge = key
                            self._border_no_echo_looks.pop(key, None)
                            self._blind_looks.pop(key, None)
                            self._edge_revision += 1
                            self.edge_log.append(
                                f"edge ({r},{c},{heading.name}) := OPEN looks={cnt} certain_looks={cnt} via border_exit_certain_pose"
                            )
                            return
                else:
                    self._border_no_echo_looks.pop(key, None)
            if not is_border_head_on and is_both_inside and is_no_echo and sides_valid:
                if is_probed:
                    self._post_probe_blind[key] = self._post_probe_blind.get(key, 0) + 1
                    if self._post_probe_blind[key] >= 2:
                        self.map.set_wall(r, c, heading, WallState.OPEN, confidence=1.0)
                        self._edges_ever_open.add(key)
                        self._provisional_edges.pop(key, None)     # ZC-MARKOV: surveyed blind after the probe
                        self._evidence[key] = _EdgeEvidence(
                            wall=False, looks=2, disputed=False, certain_looks=2,
                            updated_t=time.monotonic(), visit_cells={(r, c)},
                        )
                        self._blind_looks.pop(key, None)
                        self._post_probe_blind.pop(key, None)
                        return
                elif effective_certain and self._blind_looks[key] >= 2:
                    # FIX 1 (Round 23, seed 944486): Interior blind look fallback.
                    # When an interior edge (both cells inside the grid) has had >= 2 blind front looks
                    # without probe credit, pose_certain is True and heading is aligned, it resolves OPEN.
                    # A wall one cell ahead would echo within sonar range (1200 mm > 365 mm pitch),
                    # and FWD keeps its front check. Never applied to border edges.
                    looks_cnt = self._blind_looks[key]
                    self.map.set_wall(r, c, heading, WallState.OPEN, confidence=1.0)
                    self._edges_ever_open.add(key)
                    self._provisional_edges.pop(key, None)     # ZC-MARKOV: surveyed by the interior blind-look rule
                    self._evidence[key] = _EdgeEvidence(
                        wall=False, looks=looks_cnt, disputed=False, certain_looks=looks_cnt,
                        updated_t=time.monotonic(), visit_cells={(r, c)},
                    )
                    self.edge_log.append(
                        f"edge ({r},{c},{heading.name}) := OPEN looks={looks_cnt} "
                        f"certain_looks={looks_cnt} via interior blind look (no probe credit)"
                    )
                    self._blind_looks.pop(key, None)
                    return

        is_post_turn_close = (
            (post_turn_close or getattr(self, "post_turn_close_front_looks", 0) > 0)
            if self.post_turn_close_front
            else False
        )

        front_echo_mm = (
            obs.front_state[1]
            if (obs.front_state is not None and obs.front_state[0] == "echo")
            else None
        )
        is_close_front_echo = (front_echo_mm is not None and front_echo_mm < 60.0)
        # Broadened Addendum B: close front echo while provisional/clamped, or any head-on look within 2 looks
        # after a turn with post-turn front < 60 mm counts as uncertain.
        close_front_uncertain = (
            (is_close_front_echo and (is_provisional or is_clamped_recentre))
            or is_post_turn_close
        )

        if (not is_front_blind and self.map.get_wall_state(r, c, heading) == WallState.UNKNOWN
                and key not in self._blocked_edges):
            front = (r, c, heading)
            if effective_certain and not close_front_uncertain:
                self._front_looks[front] = self._front_looks.get(front, 0) + 1
            else:
                self._uncertain_front_looks[front] = self._uncertain_front_looks.get(front, 0) + 1

        border = self.map.border_edges(r, c)
        for rel, wall in obs.walls.items():
            direction = heading.relative_to_absolute(rel)
            if _edge(r, c, direction) in self._blocked_edges:
                continue   # a stalled edge is only re-opened by a verified traversal elsewhere, never by more looks
            is_border = direction in border
            head_on = direction == heading

            # A missing observation on an unconfirmed border edge clears pending looks
            if is_border and head_on and wall is None:
                prior = self._evidence.get(_edge(r, c, direction))
                if prior is not None and not prior.wall and prior.looks < 2:
                    prior.looks = 0

            # BLIND != CLEAR: a physical deadband reading (<= 20 mm) must never promote to OPEN.
            # An interior no-echo (> 4 m) must not auto-promote to OPEN without another look.
            if head_on and not wall:
                if is_front_blind:
                    continue

            # Perimeter OPEN only from a valid far reading beyond exit threshold on 2 looks,
            # or a verified traversal. Flank glance can never mark perimeter OPEN.
            if is_border and not head_on and not wall:
                continue

            if wall is None:
                continue

            flank_mm = None
            if not head_on and rel in ("L", "R") and obs.side_mm is not None:
                flank_mm = obs.side_mm[0 if rel == "L" else 1]
            look_certain = effective_certain
            if head_on and close_front_uncertain:
                look_certain = False
            if is_provisional or is_clamped_recentre:
                look_certain = False
            contradiction = head_on and wall and self._contradicts_recent_head_on_open(r, c, heading, front_echo_mm)
            if contradiction:
                look_certain = False
                self.pose_provisional = True
            self._record(r, c, direction, wall, head_on, is_border, look_certain, flank_mm)
            if head_on:
                if not wall and self.map.get_wall_state(r, c, direction) == WallState.OPEN:
                    self._head_on_open_commits[_edge(r, c, direction)] = ((r, c, heading), self._pose_changes, front_echo_mm)
                elif wall and not contradiction:
                    self._head_on_open_commits.pop(_edge(r, c, direction), None)

        if getattr(self, "clamped_recentre_looks", 0) > 0:
            self.clamped_recentre_looks -= 1
        if getattr(self, "post_turn_close_front_looks", 0) > 0:
            self.post_turn_close_front_looks -= 1

    # R34: a head-on OPEN committed from this very directed pose that a head-on WALL now contradicts, a few turns later,
    # with a front range that changed by far more than any noise or fore-aft scrub can explain (replay 1795426103 seed
    # 551644: OPEN at 413 mm, then WALL at 56 mm after a right+left turn pair, true edge OPEN; the robot had scrubbed
    # into the neighbouring row and read ITS wall). The walls did not move: the robot did. Such a look says "my pose is
    # wrong", never "the edge flipped".
    CONTRADICTION_RANGE_MM = 150.0       # ~0.4 pitch: far above sonar noise (few mm) and one pivot's fore-aft scrub
    CONTRADICTION_MAX_POSE_CHANGES = 6   # "within the last few primitives"

    def _contradicts_recent_head_on_open(self, r: int, c: int, heading: Direction, front_mm: float | None) -> bool:
        commit = self._head_on_open_commits.get(_edge(r, c, heading))
        if commit is None or front_mm is None:
            return False
        commit_pose, commit_clock, commit_mm = commit
        if commit_pose != (r, c, heading) or commit_mm is None:
            return False
        if self._pose_changes - commit_clock > self.CONTRADICTION_MAX_POSE_CHANGES:
            return False
        if abs(front_mm - commit_mm) < self.CONTRADICTION_RANGE_MM:
            return False
        self.edge_log.append(
            f"conflict: edge ({r},{c},{heading.name}) was OPEN head-on at {commit_mm:g} mm and reads WALL at {front_mm:g} mm "
            f"{self._pose_changes - commit_clock} pose change(s) later from the same pose; the range moved, the wall did not: "
            f"look uncertain, marking pose provisional")
        return True

    def _record(
        self, r: int, c: int, direction: Direction, wall: bool, head_on: bool, is_border: bool, certain: bool = True, flank_mm: float | None = None,
    ) -> None:
        key = _edge(r, c, direction)
        evidence = self._evidence.get(key)
        state = WallState.WALL if wall else WallState.OPEN
        previous = self.map.get_wall_state(r, c, direction)

        if not wall:
            self._edges_ever_open.add(key)
        if wall and head_on and certain:
            self._edges_certain_head_on_looks[key] = self._edges_certain_head_on_looks.get(key, 0) + 1

        # FIX B: A traversed edge can never become WALL; log a conflict and set pose provisional instead.
        if self.no_direct_open_to_wall and key in self._traversed_edges and wall:
            self.edge_log.append(
                f"conflict: traversed edge ({r},{c},{direction.name}) observed as WALL; keeping OPEN, marking pose provisional"
            )
            self.pose_provisional = True
            return

        # FIX B: No direct OPEN -> WALL flip.
        # An edge that is OPEN with >= 2 certain looks must never go straight to WALL.
        # A contradicting WALL look moves it to DISPUTED/UNKNOWN (conf 0) and requires >= 2 fresh
        # certain head-on looks from a verified pose before it becomes WALL.
        if self.no_direct_open_to_wall and previous == WallState.OPEN and wall:
            self._edges_ever_disputed.add(key)
            self._edges_flipped.add(key)
            self.map.set_wall(r, c, direction, WallState.UNKNOWN, confidence=0.0)
            self._edge_revision += 1
            fresh_certain = int(certain and head_on)
            self._evidence[key] = _EdgeEvidence(
                wall=True, looks=1, disputed=True,
                certain_looks=fresh_certain,
                updated_t=time.monotonic(), visit_cells={(r, c)},
            )
            self.edge_log.append(
                f"edge ({r},{c},{direction.name}) disputed: previously OPEN, moved to UNKNOWN (looks=1, certain={fresh_certain})"
            )
            return

        if evidence is None:
            evidence = _EdgeEvidence(
                wall, 1, False, int(certain),
                updated_t=time.monotonic(), visit_cells={(r, c)},
            )
            self._evidence[key] = evidence
        elif evidence.disputed and not head_on:
            return
        elif evidence.wall != wall:
            self._edges_ever_disputed.add(key)
            evidence = _EdgeEvidence(
                wall, int(head_on), True,
                certain_looks=int(certain and head_on),
                updated_t=time.monotonic(), visit_cells={(r, c)},
            )
            self._evidence[key] = evidence
        else:
            evidence.looks += 1
            evidence.certain_looks += int(certain)
            evidence.updated_t = time.monotonic()
            evidence.visit_cells.add((r, c))

        flank_valid = (self.flank_walls and not head_on and wall and certain and flank_mm is not None
                       and 40.0 <= flank_mm <= 180.0)
        # Flank evidence is wall-only and only valid in the adjacent-wall band.
        if not head_on and not flank_valid:
            return
        # OPEN needs 2 consistent affirmative looks for interior edges too.
        # A flank-only glance can never create OPEN alone.
        if not head_on and not (flank_valid and evidence.looks >= 2 and evidence.certain_looks >= 2):
            return
        required = 2
        # Promotion needs at least one look from a CERTAIN pose (replay 1795244705 seed 495787: an OPEN edge was promoted
        # from two uncertain looks -> pose/map contradiction). Uncertain-only evidence keeps the edge UNKNOWN, so it stays a
        # frontier and is re-looked after a re-centre (bounded by max_front_looks -> honest INCOMPLETE).
        required_certain = 2 if wall else 1      # F3 (AGY review): same bar as the completion gate
        if evidence.looks >= required and evidence.certain_looks >= required_certain:
            if previous != state:
                if previous in (WallState.OPEN, WallState.WALL) and state in (WallState.OPEN, WallState.WALL):
                    self._edges_flipped.add(key)
                self.map.set_wall(r, c, direction, state)
                self._provisional_edges.pop(key, None)     # ZC-MARKOV: surveyed - a real edge now, nothing to bridge
                self._edge_revision += 1
                message = (f"edge ({r},{c},{direction.name}) := WALL via flank {flank_mm:g} mm"
                           if flank_valid else
                           f"edge ({r},{c},{direction.name}) := {state.name} looks={evidence.looks} "
                           f"certain_looks={evidence.certain_looks} via {'head-on' if head_on else 'flank'}")
                self.edge_log.append(message)
            evidence.disputed = False
        elif previous != WallState.UNKNOWN and previous != state:
            self._edges_ever_disputed.add(key)
            self._edges_flipped.add(key)
            self.map.set_wall(r, c, direction, WallState.UNKNOWN, confidence=0.0)

    def record_traversal(self, r: int, c: int, direction: Direction) -> None:
        """Record an independently verified forward traversal across an edge as confirmed OPEN."""
        previous = self.map.get_wall_state(r, c, direction)
        key = _edge(r, c, direction)
        self._edges_ever_open.add(key)
        if previous == WallState.WALL:
            self._edges_ever_disputed.add(key)
            self._edges_flipped.add(key)
        self.map.set_wall(r, c, direction, WallState.OPEN, confidence=1.0)
        self._traversed_edges.add(key)
        self._provisional_edges.pop(key, None)     # ZC-MARKOV: now a real OPEN edge, nothing left to bridge
        self._evidence[key] = _EdgeEvidence(
            wall=False, looks=2, disputed=False, certain_looks=2,
            updated_t=time.monotonic(), visit_cells={(r, c)},
        )
        self._unresolved_non_frontier.discard(key)
        self._unresolved_reasons.pop(key, None)
        if self._obs_visit_cell == (r, c):
            self._clear_visit_close_front()
        self._edge_revision += 1

    def record_wall(self, r: int, c: int, direction: Direction) -> None:
        """Record an independently verified wall (e.g. from a trusted k=0 travel mismatch) as confirmed WALL."""
        previous = self.map.get_wall_state(r, c, direction)
        key = _edge(r, c, direction)
        self._edges_certain_head_on_looks[key] = max(self._edges_certain_head_on_looks.get(key, 0), 2)
        if previous == WallState.OPEN:
            self._edges_ever_disputed.add(key)
            self._edges_flipped.add(key)
        self.map.set_wall(r, c, direction, WallState.WALL, confidence=1.0)
        self._evidence[key] = _EdgeEvidence(
            wall=True, looks=2, disputed=False, certain_looks=2,
            updated_t=time.monotonic(), visit_cells={(r, c)},
        )
        self._provisional_edges.pop(key, None)     # ZC-MARKOV: the robot cannot have crossed a verified wall
        self.edge_log.append(f"edge ({r},{c},{direction.name}) := WALL via record_wall (verified)")
        self._unresolved_non_frontier.discard(key)
        self._unresolved_reasons.pop(key, None)
        self._edge_revision += 1

    def demote_edges_after(self, since_t: float) -> int:
        """Demote to UNKNOWN every edge whose evidence changed after since_t, except outer boundary."""
        demoted = 0
        to_demote = []
        for key, ev in list(self._evidence.items()):
            r, c, direction = key
            dr, dc = direction.delta
            is_outer = not self.map.is_inside(r, c) or not self.map.is_inside(r + dr, c + dc)
            if is_outer:
                continue
            if ev.updated_t > since_t:
                to_demote.append(key)

        for key in to_demote:
            r, c, direction = key
            dr, dc = direction.delta
            self.map.set_wall(r, c, direction, WallState.UNKNOWN, confidence=0.0)
            self._evidence.pop(key, None)
            self._unresolved_non_frontier.discard(key)
            self._unresolved_reasons.pop(key, None)
            if key in self._traversed_edges:
                # ZC-MARKOV: the robot did cross this edge, but the pose correction that demotes it also doubts the cells
                # it was recorded from: keep it passable for planning only (batch-1795362794356875429 seed 495787).
                self._provisional_edges[key] = "demoted by a pose correction"
            self._front_looks.pop((r, c, direction), None)
            self._front_looks.pop((r + dr, c + dc, direction.turn_180()), None)
            self._uncertain_front_looks.pop((r, c, direction), None)
            self._uncertain_front_looks.pop((r + dr, c + dc, direction.turn_180()), None)
            self._edge_revision += 1
            self.edge_log.append(f"edge ({r},{c},{direction.name}) := UNKNOWN via demote_edges_after")
            demoted += 1

        return demoted

    def block_edge(self, r: int, c: int, direction: Direction, why: str = "") -> None:
        """Stop planning through an edge whose forward move keeps stalling.

        The edge is demoted to UNKNOWN (never WALL: the stall may be a mis-positioned robot against a corner, and inventing a
        wall is a false map edge), its evidence is dropped so later looks cannot re-promote it, and it is excluded from the
        frontier set. ``decide`` then reports INCOMPLETE instead of COMPLETE when nothing else is left.
        """
        key = _edge(r, c, direction)
        self._blocked_edges[key] = why or "forward move stalled repeatedly"
        self.map.set_wall(r, c, direction, WallState.UNKNOWN, confidence=0.0)
        self._evidence.pop(key, None)
        self._front_looks.pop((r, c, direction), None)
        self._uncertain_front_looks.pop((r, c, direction), None)
        self._provisional_edges.pop(key, None)     # ZC-MARKOV: a blocked edge is not passable for planning either
        self.reason = "forward blocked at an edge believed open: " + "; ".join(self._blocked_edges.values())

    def demote_open_edge(self, r: int, c: int, direction: Direction) -> None:
        """A mapped-OPEN edge contradicted by a fresh at-rest reading: back to UNKNOWN with no evidence, so it takes two fresh looks again."""
        key = _edge(r, c, direction)
        self.map.set_wall(r, c, direction, WallState.UNKNOWN, confidence=0.0)
        self._evidence.pop(key, None)
        self._front_looks.pop((r, c, direction), None)
        self._uncertain_front_looks.pop((r, c, direction), None)

    def is_blocked(self, r: int, c: int, direction: Direction) -> bool:
        return _edge(r, c, direction) in self._blocked_edges

    def record_provisional_traversal(self, r: int, c: int, direction: Direction, why: str = "unverified travel") -> bool:
        """Note that the robot crossed (r, c, direction) without a trusted pose (ZC-MARKOV).

        The map is NOT touched: the edge keeps its state and stays a frontier, so the scan cannot complete over it.
        The crossing is passable for reachability and travel planning only, and only while the map says UNKNOWN:
        any WALL, at any confidence, blocks it (planning through a suspected wall would send a FWD into it).
        False when there is nothing to bridge: the map already states the edge (OPEN or WALL, at any confidence)."""
        key = _edge(r, c, direction)
        state, _confidence = self.map.get_wall(r, c, direction)
        if state != WallState.UNKNOWN:
            self._provisional_edges.pop(key, None)
            return False
        self._provisional_edges[key] = why
        if self._obs_visit_cell == (r, c):
            self._clear_visit_close_front()
        return True

    def is_provisional(self, r: int, c: int, direction: Direction) -> bool:
        """True while the crossing is noted and the map does not state the edge yet (ZC-MARKOV)."""
        return self._provisionally_passable(r, c, direction)

    def _provisionally_passable(self, r: int, c: int, direction: Direction) -> bool:
        key = _edge(r, c, direction)
        if key not in self._provisional_edges or key in self._blocked_edges or key in self._unresolved_non_frontier:
            return False
        state, _confidence = self.map.get_wall(r, c, direction)
        return state == WallState.UNKNOWN

    def _provisional_reach(self, reachable: set[Cell]) -> set[Cell]:
        """Cells joined to ``reachable`` by OPEN or provisional crossings (ZC-MARKOV)."""
        extra: set[Cell] = set()
        pending = list(reachable)
        while pending:
            r, c = pending.pop()
            for direction in Direction:
                if (
                    self.map.get_wall_state(r, c, direction) != WallState.OPEN
                    and not self._provisionally_passable(r, c, direction)
                ):
                    continue
                dr, dc = direction.delta
                neighbour = (r + dr, c + dc)
                if self.map.is_inside(*neighbour) and neighbour not in reachable and neighbour not in extra:
                    extra.add(neighbour)
                    pending.append(neighbour)
        return extra

    def _planning_map(self) -> MazeMap:
        """The map with provisional crossings passable: the view used for distances and travel neighbours (ZC-MARKOV).
        A copy - ``self.map`` is what gets published, completed on and written."""
        planning = self.map.copy()
        for r in range(self.map.height):
            for c in range(self.map.width):
                for direction in Direction:
                    if self._provisionally_passable(r, c, direction):
                        planning.set_wall(r, c, direction, WallState.OPEN, confidence=1.0)
        return planning

    def _reachable(self) -> set[Cell]:
        distances = flood_fill(self.map, {self.root}, treat_unknown_as_open=False)
        return {cell for cell, distance in distances.items() if distance < INF}

    def _frontiers(self, reachable: set[Cell]) -> dict[Cell, list[Direction]]:
        frontiers = {}
        for r, c in reachable:
            missing = [
                d for d in Direction
                if self.map.get_wall_state(r, c, d) == WallState.UNKNOWN
                and _edge(r, c, d) not in self._unresolved_non_frontier
                and _edge(r, c, d) not in self._blocked_edges
            ]
            if missing:
                frontiers[r, c] = missing
        return frontiers

    @staticmethod
    def _ordered_directions(heading: Direction) -> tuple[Direction, ...]:
        return heading, heading.turn_left(), heading.turn_right(), heading.turn_180()

    @staticmethod
    def _rot_cost(a: Direction, b: Direction) -> int:
        """Pivot angle between two headings in degrees (0/90/90/180)."""
        diff = (int(b) - int(a)) % 4
        return (0, 90, 180, 90)[diff]

    def _note_visit(self, heading: Direction, here: Cell) -> None:
        """Track the executed pivots of the CURRENT cell visit (R3).

        ``decide`` sees the pose AFTER the brain executed the previous action, so a heading change
        inside the same cell was a pivot: remember the heading it came from so the planner can refuse
        to schedule the cancelling twin (180+180, L90+R90). A cell change starts a fresh visit."""
        if self._visit_cell != here:
            self._visit_cell = here
            self._visit_heading = heading
            self._visit_prev_heading = None
            self._pivot_revision = self._edge_revision
        elif heading != self._visit_heading:
            self._visit_prev_heading = self._visit_heading
            self._visit_heading = heading

    def _flank_wall_proposed(self, cell: Cell, d: Direction) -> bool:
        """True when a side-sonar glance already proposed WALL for this edge (head-on must still confirm)."""
        evidence = self._evidence.get(_edge(cell[0], cell[1], d))
        return evidence is not None and evidence.wall

    def _plan_look_tour(self, heading: Direction, candidates: list[Direction]) -> Direction | None:
        """R3: first target of the look tour that minimises the TOTAL pivot angle of this cell visit.

        The tour visits every candidate unknown edge once, rotating one way around the compass (a
        minimal tour on 4 cardinal headings never reverses), so consecutive pivots can never cancel.
        A candidate whose edge already has a side-sonar WALL proposal is visited LAST among
        equal-cost tours (the doctrine still requires the head-on look to confirm; the ordering
        just spends scarce pivots on edges that may be OPEN first). Returns None when every
        remaining candidate would cancel the pivot that just ran: the cell is left (or the scan
        honestly ends INCOMPLETE) instead of burning ~2 x 30 mm of scrub on a look-back."""
        priority = self._ordered_directions(heading)
        prev = self._visit_prev_heading
        best: tuple[tuple, tuple[Direction, ...]] | None = None
        for perm in itertools.permutations(candidates):
            seq = (heading, *perm)
            if prev is not None and seq[1] == prev:   # F4 rejected: the cancelling-pivot guard is the A2 drift fix
                continue   # the first pivot would undo the last executed one (180+180 / L90+R90)
            if any(seq[i + 1] == seq[i - 1] for i in range(1, len(seq) - 1)):
                continue   # a later pivot pair cancels inside the tour
            cost = sum(self._rot_cost(seq[i], seq[i + 1]) for i in range(len(seq) - 1))
            key = (
                cost,
                1 if self._flank_wall_proposed(self._visit_cell, perm[0]) else 0,   # side-sonar proposals later
                priority.index(perm[0]),
                tuple(priority.index(d) for d in perm),
            )
            if best is None or key < best[0]:
                best = (key, perm)
        return best[1][0] if best else None

    @classmethod
    def _toward(cls, heading: Direction, target: Direction) -> ScanDecision:
        index = cls._ordered_directions(heading).index(target)
        primitive = (Primitive.FWD_CELL, Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180)[index]
        return ScanDecision(ScanOutcome.MOVE, PlannedAction(primitive))

    def _guard_cancelling_pivot(self, decision: ScanDecision, heading: Direction) -> ScanDecision:
        if decision.outcome != ScanOutcome.MOVE or decision.action.primitive not in (
            Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180
        ):
            return decision
        primitive = decision.action.primitive
        target = heading.turn_left() if primitive == Primitive.TURN_L90 else (
            heading.turn_right() if primitive == Primitive.TURN_R90 else heading.turn_180())
        if self._visit_prev_heading == target:
            if self._edge_revision == self._pivot_revision:
                return ScanDecision(ScanOutcome.REOBSERVE, reason="[SCAN] cancelling pivot suppressed")
            self._pivot_revision = self._edge_revision
            return ScanDecision(decision.outcome, decision.action,
                                "[SCAN] cancelling pivot allowed: edge state changed")
        self._pivot_revision = self._edge_revision
        return decision

    def _total_front_looks(self, r: int, c: int, d: Direction) -> int:
        return self._front_looks.get((r, c, d), 0) + self._uncertain_front_looks.get((r, c, d), 0)

    def _plan_wall_reanchor(
        self,
        here: Cell,
        heading: Direction,
        reachable: set[Cell],
        planning: MazeMap,
    ) -> ScanDecision | None:
        """Fix C: Travel to the nearest reachable mapped WALL to re-anchor (once per uncertain episode)."""
        if self._reanchor_target is not None:
            tr, tc, td = self._reanchor_target
            if (tr, tc) not in reachable or self.map.get_wall_state(tr, tc, td) != WallState.WALL:
                self._reanchor_target = None
        if self._reanchor_target is None:
            dist_from_here = flood_fill(planning, {here}, treat_unknown_as_open=False)
            best: tuple[tuple[int, int, int, int, int], tuple[int, int, Direction]] | None = None
            for r, c in reachable:
                if (r, c) == here:
                    continue
                d_cell = dist_from_here.get((r, c), INF)
                if d_cell >= INF:
                    continue
                for d in Direction:
                    if self.map.get_wall_state(r, c, d) != WallState.WALL:
                        continue
                    score = (d_cell, 0, r, c, int(d))
                    if best is None or score < best[0]:
                        best = (score, (r, c, d))
            if best is None:
                return None
            self._reanchor_target = best[1]
            self._reanchor_steps = 0

        tr, tc, td = self._reanchor_target
        if here == (tr, tc) and heading == td:
            return None
        max_steps = max(len(reachable) * 2 + 4, 8)
        if self._reanchor_steps >= max_steps:
            return None
        self._reanchor_steps += 1
        if here == (tr, tc):
            self._pivot_revision = self._edge_revision
            return ScanDecision(
                ScanOutcome.MOVE,
                self._toward(heading, td).action,
                reason=f"re-anchor detour to mapped wall ({tr},{tc},{td.name})",
            )
        distance = flood_fill(planning, {(tr, tc)}, treat_unknown_as_open=False)
        absolute_order = (heading, self._travel_dir_hint, Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST)
        ranks = {d: i for i, d in enumerate(dict.fromkeys(d for d in absolute_order if d is not None))}
        neighbors = planning.get_neighbors(*here)
        if not neighbors:
            return None
        nr, nc, direction = min(neighbors, key=lambda step: (distance[step[:2]], ranks[step[2]]))
        if distance.get((nr, nc), INF) >= INF:
            return None
        self._travel_dir_hint = direction
        self._pivot_revision = self._edge_revision
        return ScanDecision(
            ScanOutcome.MOVE,
            self._toward(heading, direction).action,
            reason=f"re-anchor detour toward mapped wall ({tr},{tc},{td.name})",
        )

    def _edge_lookable(self, r: int, c: int, d: Direction, *, pose_certain: bool = True) -> bool:
        edge = (r, c, d)
        if _edge(r, c, d) in self._unresolved_non_frontier:
            return False
        if self._front_looks.get(edge, 0) >= self.max_front_looks:
            return False
        if not pose_certain:
            return self._uncertain_front_looks.get(edge, 0) < self.max_uncertain_front_looks
        return True

    def decide(self, pose: Pose, *, trusted: bool = True, pose_certain: bool | None = None) -> ScanDecision:
        """Choose a local sensing orientation or move toward the nearest frontier."""
        if not trusted:
            return ScanDecision(ScanOutcome.REOBSERVE)
        if pose_certain is None:
            pose_certain = self._pose_certain
        if pose_certain:
            self._reanchor_detour_used = False
            self._reanchor_target = None
            self._reanchor_steps = 0
        r, c, heading = pose.as_tuple()
        here = r, c
        self._note_visit(heading, here)
        if self._travel_target is not None and self._visit_cell != here:
            self._travel_target = None
            self._travel_dir_hint = None
        reachable = self._reachable()
        planning = self.map
        if self._provisional_edges:
            # ZC-MARKOV: the robot may stand behind an edge it crossed without a trusted pose. Such crossings are passable
            # for this decision only: they stay UNKNOWN on the map, so they are frontiers to survey and the completion
            # gate below still refuses to seal over them.
            reachable = reachable | self._provisional_reach(reachable)
            planning = self._planning_map()
        if here not in reachable:
            return ScanDecision(ScanOutcome.INCOMPLETE, reason=(
                self.reason if self._blocked_edges else "current cell disconnected from scan start"))
        frontiers = self._frontiers(reachable)
        if not frontiers:
            if self._blocked_edges:
                return ScanDecision(ScanOutcome.INCOMPLETE, reason=self.reason or "forward blocked at an edge believed open")
            if self._open_unresolved():
                # Honest end state (design question Q1): a scan with a parked edge is INCOMPLETE, never silently COMPLETE.
                return ScanDecision(ScanOutcome.INCOMPLETE, reason=self.reason or "unresolved edges")
            # A reachable cell is not complete until every boundary wall has independent,
            # certain-pose confirmation. This prevents a single displaced look sealing R.
            # A2 defence: a WALL whose looks came only from uncertain poses (certain_looks < 2) may not seal R.
            # Walls with no scan evidence (pre-seeded map/fixtures) and verified walls (record_wall) are not gated.
            # An unconfirmed wall is demoted to UNKNOWN ONCE so the explorer re-looks it (bounded by max_front_looks);
            # a second failure ends the scan INCOMPLETE - never COMPLETE.
            unconfirmed = []
            for cell in reachable:
                for d in Direction:
                    if self.map.get_wall_state(*cell, d) != WallState.WALL:
                        continue
                    ev = self._evidence.get(_edge(*cell, d))
                    if ev is not None and ev.wall and ev.certain_looks < 2:
                        unconfirmed.append((cell, d))
            if unconfirmed:
                for cell, d in unconfirmed:
                    key = _edge(*cell, d)
                    if key in self._gate_demoted:
                        return ScanDecision(ScanOutcome.INCOMPLETE,
                                            reason=f"wall edge {cell} {d.name} lacks two certain-pose looks")
                for cell, d in unconfirmed:
                    key = _edge(*cell, d)
                    self._gate_demoted.add(key)
                    self.edge_log.append(f"edge ({cell[0]},{cell[1]},{d.name}) demoted to UNKNOWN by the completion gate")
                    self.map.set_wall(*cell, d, WallState.UNKNOWN, confidence=0.0)
                    self._evidence.pop(key, None)
                    self._edge_revision += 1
                return self.decide(pose, trusted=trusted, pose_certain=pose_certain)
            # Refined FIX A: Completion gate.
            # When the grid size is known (rows x cols), COMPLETE with unreachable cells is allowed
            # ONLY when EVERY sealing edge (each edge between the reachable set and an unreachable cell)
            # is a WALL that:
            #   (a) never held OPEN or DISPUTED evidence and was never flipped, and
            #   (b) has >= 2 certain head-on looks, or is the known outer border.
            # If any sealing edge fails that, return INCOMPLETE 'map partitioned: N of M reachable; weak sealing edge(s) ...'.
            if self.completion_seal_gate:
                total_cells = self.map.height * self.map.width
                if len(reachable) < total_cells:
                    weak_edges: list[str] = []
                    seen_sealing: set[Edge] = set()
                    for cr, cc in sorted(reachable):
                        for cd in Direction:
                            dr, dc = cd.delta
                            nr, nc = cr + dr, cc + dc
                            if self.map.is_inside(nr, nc) and (nr, nc) not in reachable:
                                key = _edge(cr, cc, cd)
                                if key in seen_sealing:
                                    continue
                                seen_sealing.add(key)
                                state = self.map.get_wall_state(cr, cc, cd)
                                reasons = []
                                if state != WallState.WALL:
                                    reasons.append(f"state={state.name}")
                                if key in self._edges_ever_open:
                                    reasons.append("held OPEN evidence")
                                if key in self._edges_ever_disputed:
                                    reasons.append("held DISPUTED evidence")
                                if key in self._edges_flipped:
                                    reasons.append("was flipped")
                                ev = self._evidence.get(key)
                                if ev is not None and (ev.disputed or not ev.wall):
                                    reasons.append("disputed or non-wall evidence")

                                head_on_looks = self._edges_certain_head_on_looks.get(key, 0)
                                ev = self._evidence.get(key)
                                certain_looks = ev.certain_looks if ev is not None else 0
                                is_known_outer = (
                                    not (self.map.is_inside(cr, cc) and self.map.is_inside(nr, nc))
                                    and getattr(self.map, "known_border", False)
                                )
                                if head_on_looks < 2 and certain_looks < 2 and not is_known_outer:
                                    reasons.append(f"{max(head_on_looks, certain_looks)} certain look(s) < 2")

                                if reasons:
                                    weak_edges.append(f"({cr},{cc},{cd.name}): {'; '.join(reasons)}")
                                    self.edge_log.append(
                                        f"weak sealing edge ({cr},{cc},{cd.name}): {'; '.join(reasons)}"
                                    )
                                else:
                                    self.edge_log.append(
                                        f"strong sealing edge ({cr},{cc},{cd.name}): WALL with {max(head_on_looks, certain_looks)} certain looks"
                                    )

                    if weak_edges:
                        self.reason = (
                            f"map partitioned: {len(reachable)} of {total_cells} reachable; "
                            f"weak sealing edge(s) {', '.join(weak_edges)}"
                        )
                        return ScanDecision(ScanOutcome.INCOMPLETE, reason=self.reason)

                    self.edge_log.append(
                        f"completion gate passed with {len(reachable)}/{total_cells} cells: "
                        f"all {len(seen_sealing)} sealing edges strongly confirmed WALL"
                    )

            self.complete = True
            return ScanDecision(ScanOutcome.COMPLETE)

        targets = {
            cell for cell, directions in frontiers.items()
            if any(self._edge_lookable(*cell, d, pose_certain=pose_certain) for d in directions)
        }
        if not targets:
            if not pose_certain and not self._reanchor_detour_used:
                certain_targets = {
                    cell for cell, directions in frontiers.items()
                    if any(self._edge_lookable(*cell, d, pose_certain=True) for d in directions)
                }
                if certain_targets:
                    detour = self._plan_wall_reanchor(here, heading, reachable, planning)
                    if detour is not None:
                        return detour
                    self._reanchor_detour_used = True
                    self._reanchor_target = None
            return ScanDecision(ScanOutcome.INCOMPLETE, reason="unresolved edges after repeated observations")

        priority = self._ordered_directions(heading)
        if here in targets:
            candidates = [
                d for d in frontiers[here]
                if self._edge_lookable(r, c, d, pose_certain=pose_certain)
            ]
            if heading in candidates:
                if self._blind_looks.get(_edge(r, c, heading), 0) > self.max_blind_looks:
                    credit = self.probe_credit_mm(r, c, heading)
                    self.mark_unresolved(
                        r, c, heading,
                        f"front blind x{self._blind_looks[_edge(r, c, heading)]}, probe credit="
                        f"{'none' if credit <= 0 else f'{credit:.0f} mm'}, no OPEN/WALL resolution")
                    return self.decide(pose, trusted=trusted, pose_certain=pose_certain)
                if self.total_look_bound:
                    total_looks = self._total_front_looks(r, c, heading)
                    if total_looks >= self.max_total_looks:
                        self.mark_unresolved(
                            r, c, heading,
                            f"total front looks x{total_looks} (certain={self._front_looks.get((r, c, heading), 0)}, "
                            f"uncertain={self._uncertain_front_looks.get((r, c, heading), 0)}) reached total bound "
                            f"{self.max_total_looks}, no OPEN/WALL resolution")
                        return self.decide(pose, trusted=trusted, pose_certain=pose_certain)
                return ScanDecision(ScanOutcome.REOBSERVE)
            # R3: plan the whole cell visit's look tour (minimum total pivot angle, no cancelling
            # pivots, side-sonar-proposed walls last) instead of the greedy first-in-priority match
            # that produced the L90-180-180 chains of the batch-7 replays.
            target = self._plan_look_tour(heading, candidates)
            if target is not None:
                guarded = self._guard_cancelling_pivot(self._toward(heading, target), heading)
                if guarded.outcome != ScanOutcome.REOBSERVE:
                    return guarded
                # Review review: a suppressed look-back must NOT return REOBSERVE - the next decide()
                # would pick the same look and livelock. Treat it as deferred (same path as below).
            # Every remaining look would cancel the pivot that just ran: do not pivot back. Other
            # frontiers decide the next move; if this was the last one, the scan ends INCOMPLETE
            # with the edge UNKNOWN (honest) rather than burn two scrub pivots on a look-back.
            targets = targets - {here}
            if not targets:
                return ScanDecision(ScanOutcome.INCOMPLETE, reason=(
                    f"look at ({r},{c}) deferred: every remaining pivot would cancel the previous "
                    f"one this visit (candidates {', '.join(d.name for d in candidates)})"))

        # Keep the chosen frontier stable across pivots; heading-relative tie breaks used to
        # alternate between symmetric E/W targets after every TURN_180.
        # Travel step (S1 v2 - the persistent-target/reversal version regressed replay 1795241895 to 0/4 with 36-108
        # TURN_180s per seed and was reverted). Nearest frontier as before; ONLY the tie-break changed: it was
        # relative to the current heading, so after a 180 the other equal-distance side won and the robot flip-flopped
        # E<->W (replay 1795240163 seed 262039, 4x TURN_180 in one cell). Ties now prefer: no turn (current heading),
        # then the previous travel direction, then a fixed absolute order - all heading-flip stable.
        distance = flood_fill(planning, targets, treat_unknown_as_open=False)
        absolute_order = (heading, self._travel_dir_hint, Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST)
        ranks = {d: i for i, d in enumerate(dict.fromkeys(d for d in absolute_order if d is not None))}
        neighbors = planning.get_neighbors(r, c)
        if not neighbors:
            return ScanDecision(ScanOutcome.REOBSERVE, reason='no open neighbour to travel through yet')   # F8
        _, _, direction = min(
            neighbors,
            key=lambda step: (distance[step[:2]], ranks[step[2]]),
        )
        self._travel_dir_hint = direction
        self._pivot_revision = self._edge_revision
        return self._toward(heading, direction)

    def progress(self) -> dict[str, int | float | None]:
        reachable = self._reachable()
        frontier_count = len(self._frontiers(reachable))
        surveyed = len(reachable) - frontier_count
        edges = {
            _edge(r, c, d): self.map.get_wall_state(r, c, d)
            for r, c in reachable for d in Direction
        }
        known_count = sum(
            state != WallState.UNKNOWN or _e in self._unresolved_non_frontier
            for _e, state in edges.items()
        )
        return {
            "coverage_pct": round(100.0 * surveyed / len(reachable), 2),
            "frontier_count": frontier_count,
            "reachable_cells": len(reachable),
            "surveyed_cells": surveyed,
            "known_edges": known_count,
            "wall_edges": sum(state == WallState.WALL for state in edges.values()),
            "unreachable_cells": self.map.height * self.map.width - len(reachable) if self.complete else None,
            "unreachable_edges": self.map.get_stats()["total_edges"] - len(edges) if self.complete else None,
        }

    def exits(self) -> list[Edge]:
        """Return confirmed and reachable perimeter openings, in stable order."""
        return sorted(
            (r, c, d) for r, c in self._reachable() for d in self.map.border_edges(r, c)
            if self.map.get_wall_state(r, c, d) == WallState.OPEN
        )


def rear_anchor_source_range(
    maze: MazeMap,
    source: Pose,
    *,
    pitch_mm: float,
    front_stop_mm: float,
) -> float | None:
    """Return the source range to a mapped wall shared by both step hypotheses."""
    target = source.forward()
    if not (maze.is_inside(source.r, source.c) and maze.is_inside(target.r, target.c)):
        return None
    state, confidence = maze.get_wall(source.r, source.c, source.heading)
    if state != WallState.OPEN or confidence < 0.8:
        return None

    ray = source.turn_180()
    hops = 0
    while maze.is_inside(ray.r, ray.c):
        state, confidence = maze.get_wall(ray.r, ray.c, ray.heading)
        if state == WallState.UNKNOWN or confidence < 0.8:
            return None
        if state == WallState.WALL:
            break
        ray = ray.forward()
        hops += 1
    else:
        return None

    return front_stop_mm + hops * pitch_mm


def reanchor_blind_step(
    maze: MazeMap,
    source: Pose,
    rear_mm: float | None,
    *,
    pitch_mm: float,
    front_stop_mm: float,
    tolerance_mm: float,
) -> Cell | None:
    """Find a single cell whose rear beacon explains a settled range.

    The probe must face directly backwards without introducing an unknown
    translation. Disjoint bands leave mid-cell motion unresolved.
    """
    if rear_mm is None or rear_mm <= 0 or not 0 <= tolerance_mm < pitch_mm / 2:
        return None
    source_range = rear_anchor_source_range(
        maze, source, pitch_mm=pitch_mm, front_stop_mm=front_stop_mm)
    if source_range is None:
        return None
    if abs(rear_mm - source_range) <= tolerance_mm:
        return source.r, source.c
    if abs(rear_mm - (source_range + pitch_mm)) <= tolerance_mm:
        target = source.forward()
        return target.r, target.c
    return None
