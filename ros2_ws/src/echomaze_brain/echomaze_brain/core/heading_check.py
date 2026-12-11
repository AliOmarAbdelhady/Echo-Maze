"""Sonar check of the heading after a turn (no wheel encoders, so the gyro is the only other witness).

Why: turns and FWD_CELL target absolute cardinals (ARM reference + k*90 deg) from the integrated gyro. When the gyro
bias drifts, the firmware reports cardinal k while the car physically faces another direction; the brain takes
``heading = arm_reference - k`` and the map, the plan and the web all show the wrong heading together (real car
2026-12-09: the web showed the car facing ahead while it faced 90 deg to the left).

The sonars are an independent witness. A rigid rotation of the car by ``a`` quarter turns (clockwise positive, like
maze headings) re-points each sensor: after the turn, the sensor at relative direction ``r`` looks where the sensor at
``r + a`` looked before (front=0, right=+1, left=-1). So, after a left turn the new front must read what the old left
read and the new right what the old front read; after a 180 the sides swap (the owner's rule). Map edges already
confirmed at this cell give a second check that does not depend on the pre-turn readings.

Every hypothesis ``offset`` in {0, 1, 2, 3} (actual heading = believed heading + offset) is scored on both kinds of
evidence. A correction is proposed only when the believed heading is positively contradicted and exactly one other
heading is supported with no contradiction at all; anything weaker is INCONCLUSIVE and changes nothing. A wrong
correction would rotate the whole frame, so the rule prefers missing a correction to inventing one.

Sensor geometry: the sonars are not at the pivot, so a rotation also moves them by up to about half the chassis
length; ``match_tol_mm`` covers that offset. Missing echoes are UNKNOWN, never "open" (HC-SR04: no echo is not a
distance), and far echoes (> ``near_mm``) are not compared (wide beam, specular reflections).

References: zero-rate drift of MEMS gyros and the need for an external heading reference (InvenSense
PS-MPU-6000A-00 rev 3.4, gyro ZRO tolerance; arXiv:2301.01114, information-aided navigation review); micromouse
practice of correcting heading against walls whenever reliable walls are present (micromouseonline.com, "measure
angular error using front sensors", "correct for errors in a cul de sac").
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .maze_map import MazeMap
from .types import Direction, WallState

# Relative sensor directions in quarter turns clockwise from the front.
_REL = {"F": 0, "R": 1, "L": -1}
_REL_INDEX = {"F": 0, "L": 1, "R": 2}      # position in the (F, L, R) reading tuples used by the brain


@dataclass(frozen=True)
class HeadingCheckParams:
    near_mm: float = 600.0          # only echoes at or below this are compared (structure of this cell and the next)
    match_tol_mm: float = 90.0      # sensor offset from the pivot (~half of 250 mm chassis) + range noise
    match_tol_frac: float = 0.15    # relative tolerance for longer ranges
    wall_mm: float = 250.0          # a reading at or below this is a wall of this cell
    open_mm: float = 400.0          # a valid reading at or above this means this cell's edge is open
    map_min_conf: float = 0.8       # map edges at least this confident count as confirmed
    min_support: int = 2            # matches the corrected heading needs
    min_contradictions: int = 2     # contradictions the believed heading needs before it is replaced


@dataclass
class HypothesisScore:
    offset: int
    matches: int = 0
    contradictions: int = 0
    notes: List[str] = field(default_factory=list)


@dataclass
class HeadingCheckResult:
    verdict: str                    # "CONSISTENT" | "MISMATCH" | "INCONCLUSIVE"
    offset: int                     # quarter turns clockwise: actual heading = believed + offset (0 unless MISMATCH)
    scores: Dict[int, HypothesisScore]
    detail: str


def _near(v: Optional[float], p: HeadingCheckParams) -> bool:
    return v is not None and v > 0.0 and v <= p.near_mm


def _ranges_agree(a: float, b: float, p: HeadingCheckParams) -> bool:
    return abs(a - b) <= max(p.match_tol_mm, p.match_tol_frac * max(a, b))


def _reading_class(v: Optional[float], p: HeadingCheckParams) -> Optional[bool]:
    """True = wall at this cell, False = this cell's edge open, None = unknown (no echo or in between)."""
    if v is None or v <= 0.0:
        return None
    if v <= p.wall_mm:
        return True
    if v >= p.open_mm:
        return False
    return None


def check_heading_after_turn(
    pre: Sequence[Optional[float]],
    post: Sequence[Optional[float]],
    commanded_quarter_turns_cw: int,
    believed_post_heading: Direction,
    maze_map: Optional[MazeMap] = None,
    cell: Optional[Tuple[int, int]] = None,
    params: HeadingCheckParams = HeadingCheckParams(),
) -> HeadingCheckResult:
    """Score the four heading hypotheses after a turn.

    ``pre`` / ``post``: (front, left, right) ranges in mm (None = no echo) at rest before and after the turn.
    ``commanded_quarter_turns_cw``: +1 TURN_R90, -1 TURN_L90, 2 TURN_180.
    ``believed_post_heading``: the heading the brain will hold after the turn (map frame).
    """
    p = params
    scores: Dict[int, HypothesisScore] = {}
    for offset in range(4):
        s = HypothesisScore(offset)
        actual_rotation = (commanded_quarter_turns_cw + offset) % 4
        # 1. Pre/post signature: post[r] looks where pre[r + rotation] looked.
        for name, rel in _REL.items():
            src_rel = (rel + actual_rotation) % 4
            src = next((n for n, rr in _REL.items() if rr % 4 == src_rel), None)
            if src is None:
                continue                                    # that sensor now looks backwards: nothing to compare
            a, b = post[_REL_INDEX[name]], pre[_REL_INDEX[src]]
            if not (_near(a, p) or _near(b, p)) or a is None or b is None:
                continue
            if _ranges_agree(a, b, p):
                s.matches += 1
                s.notes.append(f"post {name} {a:.0f} ~ pre {src} {b:.0f}")
            else:
                s.contradictions += 1
                s.notes.append(f"post {name} {a:.0f} != pre {src} {b:.0f}")
        # 2. Confirmed map edges of this cell seen from the hypothesised heading.
        if maze_map is not None and cell is not None and maze_map.is_inside(*cell):
            heading = Direction((int(believed_post_heading) + offset) % 4)
            for name, rel in _REL.items():
                observed = _reading_class(post[_REL_INDEX[name]], p)
                if observed is None:
                    continue
                direction = Direction((int(heading) + rel) % 4)
                state, conf = maze_map.get_wall(cell[0], cell[1], direction)
                if state == WallState.UNKNOWN or conf < p.map_min_conf:
                    continue
                expected = state == WallState.WALL
                if expected == observed:
                    s.matches += 1
                    s.notes.append(f"{name} {'wall' if observed else 'open'} = map {direction.label}")
                else:
                    s.contradictions += 1
                    s.notes.append(f"{name} {'wall' if observed else 'open'} != map {direction.label}")
        scores[offset] = s

    believed = scores[0]
    supported = [s for o, s in scores.items()
                 if o != 0 and s.contradictions == 0 and s.matches >= p.min_support]
    if believed.contradictions >= p.min_contradictions and len(supported) == 1:
        best = supported[0]
        if best.matches > believed.matches:
            return HeadingCheckResult(
                "MISMATCH", best.offset, scores,
                f"believed heading contradicted ({'; '.join(believed.notes)}); "
                f"heading {'+' if best.offset <= 2 else '-'}{min(best.offset, 4 - best.offset) * 90} deg fits "
                f"({'; '.join(best.notes)})")
    if believed.contradictions == 0 and believed.matches >= 1:
        return HeadingCheckResult("CONSISTENT", 0, scores, "; ".join(believed.notes))
    return HeadingCheckResult(
        "INCONCLUSIVE", 0, scores,
        f"believed {believed.matches} match / {believed.contradictions} contradiction"
        + (f" ({'; '.join(believed.notes)})" if believed.notes else ""))


def quarter_turns_cw(primitive_name: str) -> Optional[int]:
    return {"TURN_R90": 1, "TURN_L90": -1, "TURN_180": 2}.get(primitive_name)


@dataclass
class HeadingArbitration:
    heading: Direction              # the heading to use for this observation
    sonar_overrode_gyro: bool       # True when the sonars rejected the gyro's cardinal and kept the belief
    detail: str


def arbitrate_gyro_heading(
    ranges: Sequence[Optional[float]],
    believed_heading: Direction,
    gyro_heading: Direction,
    maze_map: Optional[MazeMap],
    cell: Optional[Tuple[int, int]],
    params: HeadingCheckParams = HeadingCheckParams(),
) -> HeadingArbitration:
    """Decide between the brain's believed heading and the gyro's cardinal when they disagree at a look.

    Sensor roles: the gyro executes and measures rotations; the ultrasonic ranges position the car. So when the gyro
    reports a different cardinal than the belief, the ranges at rest are scored against this cell's confirmed map
    edges for both candidates. The gyro's cardinal is rejected only when the ranges contradict it at least
    ``min_contradictions`` times while supporting the belief ``min_support`` times with no contradiction. Otherwise
    the gyro stands: it measured a rotation (for example a turn whose DONE was lost) and the ranges cannot refute it.

    ``ranges``: (front, left, right) in mm at rest, None = no echo.
    """
    if gyro_heading == believed_heading:
        return HeadingArbitration(gyro_heading, False, "gyro and belief agree")
    gyro_offset = (int(gyro_heading) - int(believed_heading)) % 4
    # No pre-turn readings: the scores come from this cell's confirmed map edges only.
    check = check_heading_after_turn((None, None, None), ranges, 0, believed_heading,
                                     maze_map=maze_map, cell=cell, params=params)
    belief, gyro = check.scores[0], check.scores[gyro_offset]
    if (gyro.contradictions >= params.min_contradictions and belief.contradictions == 0
            and belief.matches >= params.min_support):
        return HeadingArbitration(
            believed_heading, True,
            f"sonar rejects gyro cardinal {gyro_heading.label} ({'; '.join(gyro.notes)}) and confirms "
            f"{believed_heading.label} ({'; '.join(belief.notes)})")
    return HeadingArbitration(
        gyro_heading, False,
        f"gyro cardinal {gyro_heading.label} kept: sonar {gyro.matches} match / {gyro.contradictions} contradiction "
        f"for it, {belief.matches} / {belief.contradictions} for {believed_heading.label}")
