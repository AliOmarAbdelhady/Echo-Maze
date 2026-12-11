"""Per-axis pose uncertainty (sigma_fa fore-aft, sigma_lat lateral) for the SCAN brain.

R2 (2026-11-20 replay RCA): the batch-7 fix grew ``sigma_fa`` by an RSS of the per-pivot sd
(19 mm along the old heading), which reached only 33-43 mm while real robots had drifted
134-190 mm - the re-anchor trigger fired too late to matter. The measured scrub distribution
(RCA-batch7.md section 10, 415 pivots from truth) is HEAVY-TAILED and cumulative per cell
visit, so the model now grows by the measured per-visit p90 directly:

  pivots since anchor:    1      2      3      k>3
  p90 displacement (mm):  47     68    100    100 + 32*(k-3), capped at half a pitch

Both axes use the same table (the decomposition is sd 19 mm along / 26 mm lateral to the
START heading - after a 90 deg turn the lateral axis IS the new fore-aft, so each axis sees
the full per-visit distribution eventually). The fore-aft axis is re-anchored by a valid
front echo near the lattice, an anchored FWD end wall, or a re-centre; the LATERAL axis is
re-anchored by any valid side echo in the corridor band (the side sonars measure it directly).

All values are tuning parameters; the defaults are the sim measurement and are marked
"calibrate on hardware" (a real TT skid-steer on a maze floor will differ).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

# Measured per-cell-visit p90 of the pivot-scrub displacement (truth-40hz, batches 6+7):
# 185 visits, 126 with >= 2 turns; 1/2/3-turn visits reach p90 47/68/100 mm.
_PIVOT_P90_MM = (47.0, 68.0, 100.0)
_PIVOT_P90_SLOPE_MM = 32.0        # beyond 3 pivots the p90 keeps growing ~linearly (worst measured: 151 mm at 3 turns)
_PIVOT_P90_CAP_MM = 182.0         # half a cell pitch: beyond this the pose is in the neighbour's territory


def centred_side_ranges(left_mm: float | None, right_mm: float | None, side_gap_mm: float,
                        left_wall: bool | None = None, right_wall: bool | None = None) -> bool | None:
    """Return True/False for consistent/inconsistent side evidence, None if inconclusive.

    left_wall/right_wall are the map's belief: True = WALL, False = OPEN, None = UNKNOWN (first visit; a near
    echo there is normal and must not count as a mismatch)."""
    readings = ((left_mm, left_wall), (right_mm, right_wall))
    near = []
    for mm, wall in readings:
        valid_near = mm is not None and 0 < mm <= 220.0
        if wall is True and mm is not None and (not valid_near or abs(mm - side_gap_mm) > 80.0):
            return False
        if wall is False and valid_near:
            return False
        if valid_near:
            near.append(mm)
    if not near:
        return None
    if any(abs(v - side_gap_mm) > 80.0 for v in near):   # F2 (AGY review): 80 mm still identifies the cell
        return False
    if len(near) == 2 and abs(sum(near) - 2 * side_gap_mm) > 50.0:
        return False
    return True


def lateral_offset_mm(left_mm: float | None, right_mm: float | None, side_gap_mm: float,
                      left_wall: bool | None = None, right_wall: bool | None = None,
                      pitch_mm: float = 365.0, tol_mm: float = 35.0, min_mm: float = 40.0,
                      max_mm: float = 450.0) -> tuple[float, str] | None:
    """Lateral displacement d (mm, POSITIVE = toward the RIGHT wall) and the side with the ADJACENT wall to re-centre on.

    Each side echo is explained by a wall in this cell (k=0) or one pitch further (k=1, the side is open):
        left:  L = gap + d + kL*pitch   ->  d = L - gap - kL*pitch
        right: R = gap - d + kR*pitch   ->  d = gap + kR*pitch - R
    k=0 needs the map not to say OPEN on that side, k=1 needs it not to say WALL. With two echoes, the (kL, kR) pair whose
    d values agree within tol_mm wins (unique, else None). Replay 1795260500 seed 559606: L=222, R=351 -> kL=0, kR=1,
    d ~ +118 (122 mm right of centre, right side open); the naive (L-R)/2 = -64 had the wrong sign and side.
    Returns None when |d| < min_mm, nothing is usable, or there is no adjacent (k=0) wall to re-centre on.
    """
    def options(mm, belief, side):
        if mm is None or not (0.0 < mm <= max_mm):
            return []
        out = []
        for k in (0, 1):
            if k == 0 and belief is False:
                continue
            if k == 1 and belief is True:
                continue
            d = (mm - side_gap_mm - k * pitch_mm) if side == "L" else (side_gap_mm + k * pitch_mm - mm)
            out.append((d, k))
        return out

    lo, ro = options(left_mm, left_wall, "L"), options(right_mm, right_wall, "R")
    if lo and ro:
        # |d| > pitch/2 would put the chassis centre in the neighbour cell: not an explanation of THIS pose.
        pairs = [((dl + dr) / 2.0, kl, kr) for dl, kl in lo for dr, kr in ro
                 if abs(dl - dr) <= tol_mm and abs((dl + dr) / 2.0) <= pitch_mm / 2.0]
        if len(pairs) != 1:
            return None
        d, kl, kr = pairs[0]
        side = "L" if kl == 0 and (kr != 0 or left_mm >= right_mm) else ("R" if kr == 0 else None)   # F1: more clearance
    elif lo or ro:
        # Single echo: only trustworthy against a MAPPED adjacent wall (k=0 with belief True).
        mm, belief, side, opts = ((left_mm, left_wall, "L", lo) if lo else (right_mm, right_wall, "R", ro))
        if belief is not True:
            return None
        d = next(dd for dd, k in opts if k == 0)
    else:
        return None
    if side is None or abs(d) < min_mm or abs(d) > pitch_mm / 2.0:
        return None
    return round(d, 1), side


@dataclass
class ForeAftUncertainty:
    """sigma values are p90 estimates in mm (NOT gaussian sd - the distribution is heavy-tailed)."""
    sigma_mm: float = 5.0
    sigma_lat_mm: float = 5.0
    pivot_sigma_mm: float = 19.0       # sd of the per-pivot fore-aft scrub (sim; kept for reference/logs)
    pivots_since_anchor: int = field(default=0)         # fore-aft axis: pivots since a front anchor
    pivots_since_lat_anchor: int = field(default=0)     # lateral axis: pivots since a valid side echo
    fwd_unanchored_sigma_mm: float = 45.0   # p90 slip of one dead-reckoned FWD (< the +-60 ruler tolerance)
    anchored_sigma_mm: float = 5.0     # residual after a valid wall echo / re-centre
    side_echo_sigma_mm: float = 15.0   # lateral residual after a valid side echo (mount + bias; calibrate)
    reanchor_sigma_mm: float = 55.0    # p90 at the 60 mm ambiguity tolerance: 2 pivots (68) already exceed it
    # R34: a look is only as good as the LATERAL position of the chassis: at the 3-pivot p90 (100 mm) the robot may sit
    # half a lane off, close enough to the cell boundary that the head-on beam hits the NEIGHBOUR's wall (replay
    # 1795426103 seed 551644: y 186 mm off the centre, front 56 mm read the wall of the next row).
    lateral_untrusted_sigma_mm: float = 100.0
    _pre_fwd_sigma_mm: float = field(default=5.0, init=False, repr=False)
    _last_fwd_unanchored: bool = field(default=False, init=False, repr=False)

    # -- growth -------------------------------------------------------------
    def _pivot_p90(self, k: int) -> float:
        if k <= 0:
            return self.anchored_sigma_mm
        if k <= len(_PIVOT_P90_MM):
            return _PIVOT_P90_MM[k - 1]
        return min(_PIVOT_P90_MM[-1] + _PIVOT_P90_SLOPE_MM * (k - len(_PIVOT_P90_MM)), _PIVOT_P90_CAP_MM)

    def on_pivot(self) -> float:
        """One more pivot this visit: both axes grow to the measured cumulative p90 (each from its own anchor)."""
        self.pivots_since_anchor += 1
        self.pivots_since_lat_anchor += 1
        self.sigma_mm = self._pivot_p90(self.pivots_since_anchor)
        self.sigma_lat_mm = max(self.sigma_lat_mm, self._pivot_p90(self.pivots_since_lat_anchor))
        self._last_fwd_unanchored = False
        return self.sigma_mm

    def on_turn(self, quarter: bool, front_anchored: bool = False) -> float:
        """A pivot as the brain sees it: the axes swap on a quarter turn, the pivot scrubs both, a front echo anchors.

        R34 (replay 1795426103 seed 551644): after a 90 deg turn the old fore-aft axis IS the new lateral axis
        (docstring above), but the old code kept ``sigma_lat`` where it was and a front anchor skipped the
        pivot growth altogether, so a robot that had scrubbed 100+ mm along the old heading read 'lateral 15 mm,
        certain'. Now the uncertainty rides with the physical direction: swap on 90 deg (not on 180 deg), grow
        both axes for the pivot, and let a valid front echo anchor ONLY the (new) fore-aft axis."""
        if quarter:
            self.sigma_mm, self.sigma_lat_mm = self.sigma_lat_mm, self.sigma_mm
            self.pivots_since_anchor, self.pivots_since_lat_anchor = self.pivots_since_lat_anchor, self.pivots_since_anchor
        self.on_pivot()
        if front_anchored:
            self.on_front_anchor()
        return self.sigma_mm

    def on_fwd(self, anchored: bool) -> float:
        self._pre_fwd_sigma_mm = self.sigma_mm
        self._last_fwd_unanchored = not anchored
        if anchored:
            self.sigma_mm = self.anchored_sigma_mm
            self.pivots_since_anchor = 0
        else:
            self.sigma_mm = math.hypot(self.sigma_mm, self.fwd_unanchored_sigma_mm)
        return self.sigma_mm

    def correct_last_fwd(self, travel_error_mm: float, posterior_sigma_mm: float) -> float:
        """Replace only the last FWD's 45 mm dead-reckoning term with its accepted KF result.

        Earlier pivot/motion uncertainty is deliberately retained. The increment
        uses a two-sided Gaussian p90 (1.645 sigma) plus the measured travel bias;
        p90 terms are added conservatively because the car's scrub is heavy-tailed.
        """
        if not self._last_fwd_unanchored:
            return self.sigma_mm
        measured_p90 = abs(float(travel_error_mm)) + 1.645 * max(0.0, float(posterior_sigma_mm))
        self.sigma_mm = min(_PIVOT_P90_CAP_MM, self._pre_fwd_sigma_mm + measured_p90)
        self._last_fwd_unanchored = False
        return self.sigma_mm

    def on_front_anchor(self) -> float:
        self.sigma_mm = self.anchored_sigma_mm
        self.pivots_since_anchor = 0
        self._last_fwd_unanchored = False
        return self.sigma_mm

    def on_side_echo(self, valid_in_corridor: bool) -> float:
        """A valid side echo inside the corridor band measures the LATERAL offset directly."""
        if valid_in_corridor:
            self.sigma_lat_mm = self.side_echo_sigma_mm
            self.pivots_since_lat_anchor = 0
        return self.sigma_lat_mm

    def reset(self) -> None:
        self.sigma_mm = self.anchored_sigma_mm
        self.sigma_lat_mm = self.anchored_sigma_mm
        self.pivots_since_anchor = 0
        self.pivots_since_lat_anchor = 0
        self._last_fwd_unanchored = False

    # -- queries ------------------------------------------------------------
    @property
    def needs_reanchor(self) -> bool:
        return self.sigma_mm >= self.reanchor_sigma_mm

    @property
    def needs_reanchor_lat(self) -> bool:
        return self.sigma_lat_mm >= self.reanchor_sigma_mm

    @property
    def lateral_untrusted(self) -> bool:
        """True when the chassis may sit so far off the lane centre that a head-on look is not about THIS cell."""
        return self.sigma_lat_mm >= self.lateral_untrusted_sigma_mm
