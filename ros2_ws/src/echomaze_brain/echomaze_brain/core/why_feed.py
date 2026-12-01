"""
echomaze_brain.core.why_feed
~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Smart Core V2, layer L4: the structured "why" behind every navigation decision.

A WhyRecord states what was decided, which alternatives were considered, the evidence it
rested on (sonar readings, map edges, pose certainty), the rule or model that decided, and
how confident that was. WhyFeed is a bounded ring of those records.

Logging only. Nothing here plans, moves, gates a motion, or writes the map: recording can
never change what the robot does, and this module holds no handle on the safety handlers
(E-STOP / STOP / DISARM). Recording never does I/O and never raises on odd input: a value
that is missing or not a finite number is stored as None, because unknown stays unknown.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from .maze_map import MazeMap
from .types import Direction, Pose

SCHEMA = "why_record.v1"
_EDGE_LABELS = ("N", "E", "S", "W")
_MAX_TEXT = 240


def _number(value: Any) -> Optional[float]:
    """A finite float, or None."""
    if isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _unit(value: Any) -> Optional[float]:
    """A finite number in [0, 1] (a probability, a confidence), or None."""
    number = _number(value)
    return number if number is not None and 0.0 <= number <= 1.0 else None


def _text(value: Any, limit: int = _MAX_TEXT) -> str:
    """Single-spaced text cut to ``limit`` characters; applying it twice changes nothing."""
    return " ".join(str(value or "").split())[:limit].rstrip()


def _name(value: Any) -> str:
    """``Enum.value`` when it has one (StrEnum), else ``.name`` (IntEnum), else the text itself."""
    if value is None:
        return ""
    attribute = getattr(value, "value", getattr(value, "name", None))
    return _text(attribute if attribute is not None else value, 40)


def _heading(value: Any) -> Optional[Direction]:
    """A Direction from a Direction, an index 0..3, or a label ("N", "EAST")."""
    if isinstance(value, Direction):
        return value
    try:
        return Direction.from_str(value) if isinstance(value, str) else Direction(int(value) % 4)
    except (TypeError, ValueError):
        return None


def action_name(action: Any) -> str:
    """One stable label for a PlannedAction / Primitive / ScanDecision / text: ``FWD_CELL(2)``, ``TURN_R90``."""
    if action is None:
        return ""
    if hasattr(action, "action") and hasattr(action, "outcome"):      # a ScanDecision
        action = action.action
    primitive = getattr(action, "primitive", action)
    name = getattr(primitive, "name", None)
    if name is None:
        return _text(action, 40)
    # PlannedAction.count is the repeat count; a bare Primitive (a StrEnum) has str.count instead.
    count = _number(getattr(action, "count", None))
    return f"FWD_CELL({int(count)})" if name.startswith("FWD_CELL") and count and int(count) > 1 else name


def action_direction(action: Any, heading: Optional[Direction]) -> Optional[Direction]:
    """The maze direction an action is about, given the robot's heading.

    FWD_CELL, HALT and REOBSERVE name the heading being faced; a turn names the heading it
    will face (the edge about to be looked at). Accepts also a Direction, an absolute label
    ("N" .. "W") or a relative one ("F", "L", "R", "B"). None when it cannot be told.
    """
    if isinstance(action, Direction):
        return action
    if action is None:
        return None
    primitive = getattr(action, "primitive", action)
    name = getattr(primitive, "name", None)
    text = (name or str(action)).strip().upper().split("(")[0]
    if text in ("FWD_CELL", "HALT", "REOBSERVE", "F", "FRONT"):
        return heading
    turns = {
        "TURN_L90": "turn_left", "L": "turn_left", "LEFT": "turn_left",
        "TURN_R90": "turn_right", "R": "turn_right", "RIGHT": "turn_right",
        "TURN_180": "turn_180", "B": "turn_180", "BACK": "turn_180",
    }
    if text in turns:
        return None if heading is None else getattr(heading, turns[text])()
    try:
        return Direction.from_str(text)
    except ValueError:
        return None


@dataclass
class Alternative:
    """One option that was on the table when the decision was made."""
    action: str
    selected: bool = False
    score: Optional[float] = None             # rule / model score, higher is better, when there is one
    target: Optional[Tuple[int, int]] = None  # the cell it leads to, for a goal
    distance: Optional[int] = None            # travel distance to that cell, in cells
    expected_cells: Optional[float] = None    # unexplored cells expected behind it (completion prior)
    reason: str = ""

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {"action": _text(self.action, 40), "selected": bool(self.selected)}
        score = _unit(self.score)
        if score is not None:
            out["score"] = score
        if self.target is not None:
            out["target"] = [int(self.target[0]), int(self.target[1])]
        distance = _number(self.distance)
        if distance is not None:
            out["dist"] = int(distance)
        expected = _number(self.expected_cells)
        if expected is not None:
            out["subtree_cells"] = expected
        if self.reason:
            out["reason"] = _text(self.reason)
        return out


@dataclass
class PoseEvidence:
    """Where the robot believes it is, and how much that belief is worth."""
    r: int
    c: int
    heading: Optional[Direction] = None
    certain: Optional[bool] = None
    provisional: Optional[bool] = None
    p_top: Optional[float] = None             # belief mass of the best cell hypothesis (Markov recovery)
    p_second: Optional[float] = None          # ... and of the runner-up

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {"r": int(self.r), "c": int(self.c),
                               "h": self.heading.name if self.heading is not None else None}
        for key in ("certain", "provisional"):
            if getattr(self, key) is not None:
                out[key] = bool(getattr(self, key))
        for key in ("p_top", "p_second"):
            value = _unit(getattr(self, key))
            if value is not None:
                out[key] = value
        return out


@dataclass
class MapEvidence:
    """The map edges around the robot and how the action relates to them."""
    edges: Dict[str, str] = field(default_factory=dict)          # "N" -> WALL / OPEN / UNKNOWN
    confidence: Dict[str, float] = field(default_factory=dict)   # map confidence per edge
    action_edge: Optional[str] = None                            # state of the edge the action is about
    semantic_part: Optional[str] = None                          # maze_parts label of the cell

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {"edges": {k: self.edges[k] for k in _EDGE_LABELS if k in self.edges}}
        confidence = {k: _unit(self.confidence[k]) for k in _EDGE_LABELS
                      if k in self.confidence and _unit(self.confidence[k]) is not None}
        if confidence:
            out["confidence"] = confidence
        if self.action_edge is not None:
            out["action_edge"] = _text(self.action_edge, 12)
        if self.semantic_part is not None:
            out["semantic_part"] = _text(self.semantic_part, 24)
        return out


@dataclass
class AcousticEvidence:
    """The sonar readings a look was based on, with the model probabilities when one ran."""
    front_mm: Optional[float] = None
    left_mm: Optional[float] = None
    right_mm: Optional[float] = None
    front_state: Optional[str] = None         # "echo" | "blind" | None (no sample in the window)
    p_wall: Optional[float] = None
    p_open: Optional[float] = None
    p_graze: Optional[float] = None
    interpretation: str = ""

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        for key in ("front_mm", "left_mm", "right_mm"):
            value = _number(getattr(self, key))
            if value is not None:
                out[key] = value
        if self.front_state is not None:
            out["front_state"] = _text(self.front_state, 12)
        for key in ("p_wall", "p_open", "p_graze"):
            value = _unit(getattr(self, key))
            if value is not None:
                out[key] = value
        if self.interpretation:
            out["interpretation"] = _text(self.interpretation)
        return out


@dataclass
class WhyRecord:
    """Why the robot did one thing and not another. Plain data: it decides nothing."""
    seq: int
    timestamp: float
    decision: str
    outcome: str = ""
    mode: str = ""
    rationale: str = ""
    decided_by: str = ""                      # "rule:<name>" or "model:<name> (advisory)"
    confidence: Optional[float] = None
    step: Optional[int] = None
    goal: Optional[Dict[str, Any]] = None     # {"r", "c", "reason"}
    pose: Optional[PoseEvidence] = None
    map: Optional[MapEvidence] = None
    acoustic: Optional[AcousticEvidence] = None
    alternatives: List[Alternative] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        """JSON types only; key names follow the design doc's WhyRecord."""
        out: Dict[str, Any] = {
            "schema": SCHEMA,
            "seq": int(self.seq),
            "timestamp": _number(self.timestamp),
            "chosen_action": _text(self.decision, 40),
        }
        if self.step is not None:
            out["step"] = int(self.step)
        for key in ("outcome", "mode", "decided_by", "rationale"):
            value = _text(getattr(self, key))
            if value:
                out[key] = value
        confidence = _unit(self.confidence)
        if confidence is not None:
            out["confidence"] = confidence
        if self.goal is not None:
            out["chosen_goal"] = dict(self.goal)
        if self.pose is not None:
            out["pose"] = self.pose.to_dict()
        if self.map is not None:
            out["map"] = self.map.to_dict()
        if self.acoustic is not None:
            out["acoustic_evidence"] = self.acoustic.to_dict()
        if self.alternatives:
            out["alternatives"] = [alternative.to_dict() for alternative in self.alternatives]
        return out

    def to_json(self) -> str:
        return json.dumps(self.to_dict())

    def selected_alternative(self) -> Optional[Alternative]:
        for alternative in self.alternatives:
            if alternative.selected:
                return alternative
        return None

    def summary(self) -> str:
        """One line for logs and chat: what, where, on what evidence, and what else was possible."""
        if self.pose is not None:
            heading = self.pose.heading.name if self.pose.heading is not None else "?"
            where = f" at ({self.pose.r},{self.pose.c},{heading})"
        else:
            where = ""
        parts = [f"[{self.mode}] {self.decision}{where}" if self.mode else f"{self.decision}{where}"]
        if self.map is not None and self.map.action_edge is not None:
            parts.append(f"that edge is {self.map.action_edge.lower()} on the map")
        if self.acoustic is not None and self.acoustic.front_mm is not None:
            parts.append(f"front echo {self.acoustic.front_mm:.0f} mm")
        if self.decided_by:
            parts.append(f"decided by {self.decided_by}")
        if self.confidence is not None:
            parts.append(f"confidence {self.confidence:.2f}")
        if self.rationale:
            parts.append(self.rationale)
        others = [alternative.action for alternative in self.alternatives if not alternative.selected]
        if others:
            parts.append("instead of " + ", ".join(others[:4]))
        return "; ".join(parts)


class WhyFeed:
    """Bounded ring of WhyRecords. Append and read only; safe to share between threads."""

    def __init__(self, capacity: int = 64, clock: Callable[[], float] = time.time):
        if capacity < 1:
            raise ValueError(f"WhyFeed capacity must be at least 1, got {capacity}")
        self.capacity = int(capacity)
        self._clock = clock
        self._lock = threading.Lock()
        self._records: List[WhyRecord] = []
        self._seq = 0

    def __len__(self) -> int:
        with self._lock:
            return len(self._records)

    def record(
        self,
        decision: Any,
        *,
        outcome: Any = None,
        mode: str = "",
        rationale: str = "",
        decided_by: str = "",
        confidence: Any = None,
        step: Any = None,
        goal: Any = None,
        pose: Any = None,
        pose_certain: Optional[bool] = None,
        pose_provisional: Optional[bool] = None,
        belief: Any = None,
        map_evidence: Optional[MapEvidence] = None,
        acoustic: Optional[AcousticEvidence] = None,
        alternatives: Sequence[Alternative] = (),
    ) -> WhyRecord:
        """Append one record and return it.

        ``pose`` is a Pose, a ``(r, c[, heading])`` tuple or a pose dict. ``belief`` is
        ``(p_top, p_second)`` from the Markov localiser while it is resolving the pose.
        """
        with self._lock:
            self._seq += 1
            unreadable: List[str] = []

            def read(builder: Callable, *args: Any) -> Any:
                # The feed is logging: evidence that cannot be read is reported, never thrown at
                # the control loop that called record().
                try:
                    return builder(*args)
                except Exception as exc:                      # noqa: BLE001 - deliberate last line of defence
                    unreadable.append(f"{builder.__name__} unreadable ({type(exc).__name__})")
                    return None

            if isinstance(alternatives, Alternative):
                alternatives = (alternatives,)          # one option passed bare
            options = [read(_copy_alternative, item) for item in alternatives
                       if isinstance(item, Alternative)]
            record = WhyRecord(
                seq=self._seq,
                timestamp=_number(self._clock()) or 0.0,
                decision=action_name(decision),
                outcome=read(_name, outcome),
                mode=_text(mode, 24),
                rationale=_text(rationale),
                decided_by=_text(decided_by, 60),
                confidence=_unit(confidence),
                step=int(step) if _number(step) is not None else None,
                goal=read(goal_dict, goal),
                pose=read(pose_evidence, pose, pose_certain, pose_provisional, belief),
                map=map_evidence if isinstance(map_evidence, MapEvidence) else None,
                acoustic=acoustic if isinstance(acoustic, AcousticEvidence) else None,
                alternatives=options,
            )
            if unreadable:
                record.rationale = _text(" | ".join(part for part in (record.rationale, "; ".join(unreadable)) if part))
            self._records.append(record)
            del self._records[:-self.capacity]                 # bounded: keep the newest ``capacity``
            # The caller gets a detached copy: nothing it does to it can rewrite the stored log.
            return copy.deepcopy(record)

    def last(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self._records[-1].to_dict() if self._records else None

    def snapshot(self, limit: Optional[int] = None) -> List[Dict[str, Any]]:
        """Copies of the newest ``limit`` records (all when None), oldest first."""
        with self._lock:
            chosen = self._records[-limit:] if limit else list(self._records)
            return [record.to_dict() for record in chosen]

    def at(self, r: int, c: int, limit: Optional[int] = None) -> List[Dict[str, Any]]:
        """The records decided at cell ``(r, c)``, oldest first."""
        return [entry for entry in self.snapshot(limit)
                if entry.get("pose") and entry["pose"]["r"] == int(r) and entry["pose"]["c"] == int(c)]

    def to_json(self, limit: Optional[int] = None) -> str:
        return json.dumps(self.snapshot(limit))

    def to_jsonl(self, limit: Optional[int] = None) -> str:
        """One JSON object per line, oldest first, for an append-only ``brain_decisions.jsonl``."""
        return "".join(json.dumps(entry) + "\n" for entry in self.snapshot(limit))

    def clear(self) -> None:
        with self._lock:
            self._records.clear()


# --- evidence builders: read-only views of the live brain objects ----------------------------

def _copy_alternative(item: Alternative) -> Alternative:
    target = None
    if item.target is not None:
        try:
            target = (int(item.target[0]), int(item.target[1]))
        except (TypeError, ValueError, IndexError):
            target = None
    distance = _number(item.distance)
    return Alternative(
        action=_text(item.action, 40), selected=bool(item.selected), score=_unit(item.score),
        target=target, distance=int(distance) if distance is not None else None,
        expected_cells=_number(item.expected_cells), reason=_text(item.reason),
    )


def alternative(action: Any, selected: bool = False, score: Any = None, target: Any = None,
                distance: Any = None, expected_cells: Any = None, reason: str = "") -> Alternative:
    """One Alternative from loose values; every number may be missing."""
    return _copy_alternative(Alternative(
        action=action_name(action) or _text(action, 40), selected=selected, score=score,
        target=tuple(target) if target is not None else None, distance=distance,
        expected_cells=expected_cells, reason=reason,
    ))


def alternatives_from_frontiers(
    entries: Iterable[Tuple[Any, Any, Any, Any]], selected_target: Optional[Tuple[int, int]] = None,
) -> List[Alternative]:
    """Alternatives from ``(cell, distance, score, expected_cells)`` tuples, one per frontier target."""
    out: List[Alternative] = []
    for entry in entries:
        try:
            cell, distance, score, expected = entry[0], entry[1], entry[2], entry[3]
            r, c = int(cell[0]), int(cell[1])
        except (TypeError, ValueError, IndexError):
            continue
        out.append(alternative(
            f"go to ({r},{c})", selected=(selected_target == (r, c)), score=score, target=(r, c),
            distance=distance, expected_cells=expected,
        ))
    return out


def goal_dict(goal: Any) -> Optional[Dict[str, Any]]:
    """``{"r", "c", "reason"}`` from a dict, a ``(r, c)`` pair or ``Pose``; None when there is no goal."""
    if goal is None:
        return None
    reason = None
    if isinstance(goal, dict):
        r, c = goal.get("r", goal.get("row")), goal.get("c", goal.get("col"))
        reason = goal.get("reason")
    else:
        try:
            r, c = goal[0], goal[1]
        except (TypeError, IndexError):
            r, c = getattr(goal, "r", None), getattr(goal, "c", None)
    if _number(r) is None or _number(c) is None:
        return None
    out: Dict[str, Any] = {"r": int(r), "c": int(c)}
    if reason:
        out["reason"] = _text(reason)
    return out


def pose_evidence(pose: Any, certain: Optional[bool] = None, provisional: Optional[bool] = None,
                  belief: Any = None) -> Optional[PoseEvidence]:
    """PoseEvidence from a Pose, a ``(r, c[, heading])`` tuple or a pose dict. None when there is no pose."""
    if pose is None:
        return None
    heading = None
    if isinstance(pose, Pose):
        r, c, heading = pose.r, pose.c, pose.heading
    elif isinstance(pose, dict):
        r, c = pose.get("r", pose.get("row")), pose.get("c", pose.get("col"))
        heading = _heading(pose.get("h", pose.get("heading")))
        certain = pose.get("certain") if certain is None else certain
        provisional = pose.get("provisional") if provisional is None else provisional
    elif isinstance(pose, (tuple, list)):
        r, c = pose[0], pose[1]
        heading = _heading(pose[2]) if len(pose) > 2 else None
    else:
        r, c = getattr(pose, "r", None), getattr(pose, "c", None)
        heading = _heading(getattr(pose, "heading", None))
    if _number(r) is None or _number(c) is None:
        return None
    p_top = p_second = None
    if belief is not None:
        try:
            p_top, p_second = _unit(belief[0]), _unit(belief[1])
        except (TypeError, IndexError, KeyError):
            p_top = p_second = None
    return PoseEvidence(
        r=int(r), c=int(c), heading=heading,
        certain=None if certain is None else bool(certain),
        provisional=None if provisional is None else bool(provisional),
        p_top=p_top, p_second=p_second,
    )


def map_evidence(maze_map: Optional[MazeMap], pose: Any, action: Any = None,
                 semantic_part: Optional[str] = None) -> Optional[MapEvidence]:
    """Edges and confidences of the robot's cell, plus the state of the edge ``action`` is about.

    Read-only on the map. None when there is no map or the pose cell is not inside it.
    """
    if maze_map is None:
        return None
    where = pose_evidence(pose)
    if where is None or not maze_map.is_inside(where.r, where.c):
        return None
    edges: Dict[str, str] = {}
    confidence: Dict[str, float] = {}
    for direction in Direction:
        state, value = maze_map.get_wall(where.r, where.c, direction)
        edges[direction.label] = state.name
        confidence[direction.label] = value
    direction = action_direction(action, where.heading)
    return MapEvidence(edges=edges, confidence=confidence,
                       action_edge=edges.get(direction.label) if direction is not None else None,
                       semantic_part=semantic_part)


def acoustic_evidence(obs: Any, probabilities: Optional[Dict[str, Any]] = None,
                      interpretation: str = "") -> AcousticEvidence:
    """AcousticEvidence from a CellObservation.

    ``probabilities`` is the calibrated ``{WALL, OPEN, GRAZE}`` of the acoustic model when it
    actually ran for this look; leave it out otherwise (nothing is filled in with a guess).
    """
    front_state = getattr(obs, "front_state", None)
    side_mm = getattr(obs, "side_mm", None)
    has_front = isinstance(front_state, (tuple, list)) and len(front_state) == 2
    echo = has_front and front_state[0] == "echo"
    sides = side_mm if isinstance(side_mm, (tuple, list)) and len(side_mm) == 2 else (None, None)
    probabilities = probabilities if isinstance(probabilities, dict) else {}
    return AcousticEvidence(
        front_mm=_number(front_state[1]) if echo else None,
        left_mm=_number(sides[0]),
        right_mm=_number(sides[1]),
        front_state=_text(front_state[0], 12) or None if has_front else None,
        p_wall=_unit(probabilities.get("WALL")),
        p_open=_unit(probabilities.get("OPEN")),
        p_graze=_unit(probabilities.get("GRAZE")),
        interpretation=interpretation,
    )


def semantic_part_of(analysis: Optional[Dict[str, Any]], r: int, c: int) -> Optional[str]:
    """The maze_parts label of ``(r, c)`` from a ``label_parts`` result, or None."""
    if not isinstance(analysis, dict):
        return None
    record = (analysis.get("cells") or {}).get(f"{int(r)},{int(c)}")
    return record.get("part") if isinstance(record, dict) else None


__all__ = [
    "SCHEMA", "AcousticEvidence", "Alternative", "MapEvidence", "PoseEvidence", "WhyFeed", "WhyRecord",
    "acoustic_evidence", "action_direction", "action_name", "alternative", "alternatives_from_frontiers",
    "goal_dict", "map_evidence", "pose_evidence", "semantic_part_of",
]
