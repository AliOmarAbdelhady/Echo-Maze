"""Defence in depth after FWD: does the TELEMETRY front range agree with the map?

Firmware cannot always tell an obstacle near the end wall from the wall itself, so a FWD can end DONE
up to ~100-170 mm short of the cell centre (documented physical limit, no protocol change possible).
After every FWD DONE the brain compares the median of fresh front-range samples with what the map
predicts for a CENTRED robot:
  * known front wall  -> reading ~= front_stop_mm  (+- wall_tol_mm)
  * known open front  -> reading  > open_min_mm, or invalid (no echo)
  * unknown edge      -> no prediction, nothing to check
Pure Python, no ROS. All tolerances are named parameters (brain_node exposes them as ROS parameters).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum
from typing import Optional, Sequence, Tuple

from .types import WallState


@dataclass(frozen=True)
class FrontCheckParams:
    front_stop_mm: float = 61.0     # FRONT_STOP_MM 50 + FRONT_STOP_LEAD_MM 11 (robot_config.h / MOTION.md)
    wall_tol_mm: float = 40.0       # wall ahead: accept front_stop_mm +- this
    open_min_mm: float = 300.0      # open ahead: reading must be above this (or invalid)
    close_max_mm: float = 60.0      # a valid reading <= this followed by invalid = nose in the dead zone (batch-7 A3)
    samples: int = 3                # fresh telemetry samples after settle; median of these


class FrontVerdict(StrEnum):
    CONSISTENT = "CONSISTENT"
    INCONSISTENT = "INCONSISTENT"
    NO_DATA = "NO_DATA"             # map has no confident edge here: nothing to compare
    NO_SAMPLES = "NO_SAMPLES"       # not enough fresh telemetry samples (fail-closed by the caller)
    TOO_CLOSE = "TOO_CLOSE"         # wall expected, front invalid right after a close reading: dead zone, not pose loss


def median_front(samples: Sequence[Optional[float]]) -> Optional[float]:
    """Median of readings in mm; ``None``/inf/nan = invalid (no echo) and sorts as 'infinitely far'.
    Returns None when the median itself is invalid (a majority of the samples are invalid)."""
    vals = sorted(math.inf if (s is None or not math.isfinite(s)) else float(s) for s in samples)
    m = vals[len(vals) // 2]
    return None if math.isinf(m) else m


def close_then_invalid(samples: Sequence[Optional[float]], close_max_mm: float = 60.0) -> bool:
    """True when the freshest samples end INVALID right after a valid reading <= ``close_max_mm`` and never got farther.

    A nose that closed in on a wall (45 -> 34 -> 27 -> invalid) is inside the sonar dead zone, not lost: the last valid
    reading is the evidence. Needs at least one valid sample, a final invalid one, and no valid sample above the bound
    after the first close one (a lost pose would read far or random, never monotone-close-then-blind).
    """
    vals = list(samples)
    if not vals or not (vals[-1] is None or not math.isfinite(vals[-1]) or vals[-1] <= 20.0):
        return False
    valid = [float(v) for v in vals if v is not None and math.isfinite(v) and v > 20.0]
    return bool(valid) and valid[-1] <= close_max_mm and max(valid[-3:]) <= close_max_mm * 2.5


def check_front(samples: Sequence[Optional[float]], expect_wall: Optional[bool],
                params: FrontCheckParams = FrontCheckParams(),
                history: Optional[Sequence[Optional[float]]] = None) -> Tuple[FrontVerdict, str]:
    """Return (verdict, human-readable detail). ``expect_wall`` None = map has no confident edge."""
    if len(samples) < params.samples:
        return FrontVerdict.NO_SAMPLES, f"only {len(samples)}/{params.samples} fresh front samples"
    if expect_wall is None:
        return FrontVerdict.NO_DATA, "map has no confident front edge here"
    med = median_front(samples[-params.samples:])
    shown = "invalid" if med is None else f"{med:.0f} mm"
    if expect_wall:
        lo, hi = params.front_stop_mm - params.wall_tol_mm, params.front_stop_mm + params.wall_tol_mm
        if med is not None and lo <= med <= hi:
            return FrontVerdict.CONSISTENT, f"wall ahead, front {shown} within {lo:.0f}..{hi:.0f} mm"
        if med is None and close_then_invalid(list(history) if history else samples[-max(params.samples, 6):], params.close_max_mm):
            # Batch-7 RCA A3: wall expected + front INVALID right after a close approach = the nose is in the dead zone
            # (too close to the wall), not a lost pose. Accepted as wall-consistent; the caller flags it for a back-off.
            return FrontVerdict.TOO_CLOSE, f"wall ahead, front invalid right after a close reading ({shown}): nose in the dead zone"
        return FrontVerdict.INCONSISTENT, f"map says wall ahead ({lo:.0f}..{hi:.0f} mm) but front reads {shown}"
    if med is None or med > params.open_min_mm:
        return FrontVerdict.CONSISTENT, f"open ahead, front {shown} > {params.open_min_mm:.0f} mm"
    return FrontVerdict.INCONSISTENT, f"map says open ahead (> {params.open_min_mm:.0f} mm) but front reads {shown}"


# ------------------------------------------------------------------------------------------------------
# Travel corroboration: the front sonar is also a ruler. Measured before and after a FWD it gives the distance
# actually driven (pre - post) toward the same wall, independent of the firmware's time-model DONE. E2E
# 2026-11-16: ONE FWD_CELL(1) command (one CMD_PRIMITIVE, no retry) ended ~2 cells away in 12/17 failures.
# ------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class TravelCheckParams:
    pitch_mm: float = 365.0         # cell pitch (350 interior + 15 wall); brain_node passes cell_pitch_m * 1000 (R6)
    margin_mm: float = 60.0         # accept travel within commanded distance +- margin_mm (strict +-60 mm ruler)
    max_spread_mm: float = 40.0     # the 3 samples of one reading must agree (else the echo is not stable)
    max_range_mm: float = 3500.0    # farther echoes are too coarse to be a ruler
    far_ruler_max_mm: float = 515.0 # echoes > pitch + 150 mm (515 mm) down open corridors are unanchored


class TravelVerdict(StrEnum):
    CONSISTENT = "CONSISTENT"
    MISMATCH = "MISMATCH"           # measured cells (k) differ from the commanded ones
    NO_DATA = "NO_DATA"             # invalid / unstable / out of range readings: no statement possible


def _stable_median(samples: Sequence[Optional[float]], p: TravelCheckParams) -> Optional[float]:
    vals = [float(s) for s in samples if s is not None and math.isfinite(s)]
    if len(vals) < len(samples) or not vals:
        return None
    if max(vals) - min(vals) > p.max_spread_mm:
        return None
    med = median_front(vals)
    return None if med is None or med > p.max_range_mm else med


def check_travel(pre: Sequence[Optional[float]], post: Sequence[Optional[float]], cells: int,
                 params: TravelCheckParams = TravelCheckParams()) -> Tuple[TravelVerdict, int, str]:
    """(verdict, measured_cells, detail). measured_cells is -1 when the robot appears to have moved BACK."""
    a, b = _stable_median(pre, params), _stable_median(post, params)
    if a is None or b is None:
        return TravelVerdict.NO_DATA, cells, "front range before/after is invalid, unstable or out of range"
    travelled = a - b
    if travelled < -params.margin_mm:
        if min(a, b) > params.far_ruler_max_mm:
            # Batch-7 RCA A3: a "range grew" reading with BOTH echoes beyond pitch + 150 mm is a fan-edge graze of a side
            # wall of a ~350 mm corridor (lateral gap / sin(7.5 deg) ~ 1.0-1.3 m), never the front wall: no statement.
            return TravelVerdict.NO_DATA, cells, (
                f"echoes ({a:.0f} mm -> {b:.0f} mm) > {params.far_ruler_max_mm:.0f} mm: unanchored (side-wall graze), "
                f"range-grew ignored")
        return TravelVerdict.MISMATCH, -1, f"front range grew by {-travelled:.0f} mm after a forward move"
    k = max(0, int(round(travelled / params.pitch_mm)))
    if abs(travelled - cells * params.pitch_mm) <= params.margin_mm:
        # Unanchored check: travel matches commanded distance, but echoes are down an open corridor
        # (> 515 mm) without an anchor to a near wall: no CONSISTENT verdict without anchor.
        if min(a, b) > params.far_ruler_max_mm:
            return TravelVerdict.NO_DATA, cells, f"echoes ({a:.0f} mm -> {b:.0f} mm) > {params.far_ruler_max_mm:.0f} mm: unanchored down open corridor"
        return TravelVerdict.CONSISTENT, cells, f"travelled {travelled:.0f} mm ~ {cells} cell(s)"
    return TravelVerdict.MISMATCH, k, f"travelled {travelled:.0f} mm = {k} cell(s), commanded {cells}"


# ------------------------------------------------------------------------------------------------------
# Batch-7 RCA A2: a front echo is also a fore-aft ruler. At a CENTRED pose a wall reads ~45 mm (adjacent wall) or ~410 mm
# (one cell further); anything between is not "open" and not "wall" - it says the robot is not where the map thinks it is.
# ------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class FrontBandParams:
    nominal_mm: float = 45.0        # reading of the adjacent wall at a centred pose (FRONT_STOP 50 - sonar bias 5; calibrate on hardware)
    pitch_mm: float = 365.0
    tolerance_mm: float = 60.0      # fore-aft pose tolerance already used by the travel ruler (margin_mm)
    dead_max_mm: float = 20.0       # HC-SR04 minimum range: readings at or below are not echoes

    @property
    def wall_max_mm(self) -> float:      # 105
        return self.nominal_mm + self.tolerance_mm

    @property
    def open_min_mm(self) -> float:      # 350
        return self.nominal_mm + self.pitch_mm - self.tolerance_mm


class FrontClass(StrEnum):
    DEAD = "DEAD"                   # at/below the minimum range: no information (never a wall, never open)
    WALL = "WALL"
    AMBIGUOUS = "AMBIGUOUS"         # pose off by more than the tolerance: record no look, re-centre first
    OPEN = "OPEN"


def classify_front_reading(mm: Optional[float], params: FrontBandParams = FrontBandParams()) -> FrontClass:
    if mm is None or not math.isfinite(mm) or mm <= params.dead_max_mm:
        return FrontClass.DEAD
    if mm <= params.wall_max_mm:
        return FrontClass.WALL
    if mm >= params.open_min_mm:
        return FrontClass.OPEN
    return FrontClass.AMBIGUOUS


def fold_offset_mm(mm: float, params: FrontBandParams = FrontBandParams()) -> float:
    """Forward offset f of the robot centre from the cell centre implied by a front echo, folded to (-pitch/2, pitch/2].

    r = nominal + pitch*k - f  =>  f = nominal + pitch*k - r. The integer k is chosen so the pose stays in the believed
    cell. Verified on batch-7 A2 truth: r=239 -> +171 (true +171), r=287 -> +123 (+124), r=649 -> +126 (+125).
    """
    half = params.pitch_mm / 2.0
    return ((params.nominal_mm - mm + half) % params.pitch_mm) - half


# ------------------------------------------------------------------------------------------------------
# Builder Slice 1: Side-wall post-transition travel verification (internal research notes §4)
# When front sonar is blind (NO_DATA), side-sonar step transitions at cell boundaries (doorposts)
# verify forward cell advance (proves >= 0.5 cell advance; commit exactly one cell).
# ------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class SidePostParams:
    near_max_mm: float = 160.0
    far_min_mm: float = 280.0
    min_confidence: float = 0.8


def is_side_near(mm: Optional[float], params: SidePostParams = SidePostParams()) -> bool:
    return mm is not None and math.isfinite(mm) and 0.0 < mm <= params.near_max_mm


def is_side_far(mm: Optional[float], params: SidePostParams = SidePostParams()) -> bool:
    return mm is None or not math.isfinite(mm) or mm >= params.far_min_mm


def _evaluate_side(
    pre: Optional[float],
    post: Optional[float],
    start_edge: Tuple[WallState, float],
    target_edge: Tuple[WallState, float],
    params: SidePostParams,
) -> Tuple[bool, bool]:
    """Return (transition_verified, contradicts_known)."""
    start_st, start_conf = start_edge
    target_st, target_conf = target_edge

    start_is_wall = (start_st == WallState.WALL and start_conf >= params.min_confidence)
    start_is_open = (start_st == WallState.OPEN and start_conf >= params.min_confidence)
    target_is_wall = (target_st == WallState.WALL and target_conf >= params.min_confidence)
    target_is_open = (target_st == WallState.OPEN and target_conf >= params.min_confidence)

    pre_near = is_side_near(pre, params)
    pre_far = is_side_far(pre, params)
    post_near = is_side_near(post, params)
    post_far = is_side_far(post, params)

    contradicts = False
    if start_is_wall and pre_far:
        contradicts = True
    if start_is_open and pre_near:
        contradicts = True
    if target_is_wall and post_far:
        contradicts = True
    if target_is_open and post_near:
        contradicts = True

    # (a) WALL -> gap: start cell's side edge is known WALL, pre near (<= 160 mm),
    #     post far (>= 280 mm or None). Target side edge must not contradict being a gap (not target_is_wall).
    case_a = start_is_wall and pre_near and post_far and (not target_is_wall)

    # (b) gap -> WALL: start side is known OPEN with pre far (>= 280 mm or None),
    #     target cell's side is known WALL with post near (<= 160 mm).
    case_b = start_is_open and pre_far and target_is_wall and post_near

    verified = (case_a or case_b) and (not contradicts)
    return verified, contradicts


def check_side_post_transition(
    pre_l: Optional[float],
    post_l: Optional[float],
    pre_r: Optional[float],
    post_r: Optional[float],
    start_l: Tuple[WallState, float],
    target_l: Tuple[WallState, float],
    start_r: Tuple[WallState, float],
    target_r: Tuple[WallState, float],
    params: SidePostParams = SidePostParams(),
) -> Tuple[bool, str, Optional[float], Optional[float]]:
    """Check if side sonar drop-off / rise-up verifies forward travel across cell post.

    Returns (verified, side, pre_val, post_val).
    """
    l_ver, l_contra = _evaluate_side(pre_l, post_l, start_l, target_l, params)
    r_ver, r_contra = _evaluate_side(pre_r, post_r, start_r, target_r, params)

    # Both sides disagreeing (one says crossed, the other contradicts a known edge) -> not verified.
    if (l_ver and r_contra) or (r_ver and l_contra):
        return False, "", None, None

    if l_ver:
        return True, "L", pre_l, post_l
    if r_ver:
        return True, "R", pre_r, post_r

    return False, "", None, None

