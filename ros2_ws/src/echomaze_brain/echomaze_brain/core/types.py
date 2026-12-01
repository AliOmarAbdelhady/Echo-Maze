"""
echomaze_brain.core.types
~~~~~~~~~~~~~~~~~~~~~~~~~
Common types, enums, and data models for maze mapping and navigation.
No external dependencies.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from enum import IntEnum, StrEnum
from typing import Set, Tuple, Dict, Optional, Iterable


class Direction(IntEnum):
    """Cardinal directions: NORTH, EAST, SOUTH, WEST."""
    NORTH = 0
    EAST = 1
    SOUTH = 2
    WEST = 3

    @property
    def label(self) -> str:
        return ("N", "E", "S", "W")[self.value]

    @classmethod
    def from_str(cls, s: str) -> Direction:
        s = s.strip().upper()
        mapping = {"N": cls.NORTH, "NORTH": cls.NORTH,
                   "E": cls.EAST, "EAST": cls.EAST,
                   "S": cls.SOUTH, "SOUTH": cls.SOUTH,
                   "W": cls.WEST, "WEST": cls.WEST}
        if s not in mapping:
            raise ValueError(f"Invalid direction string: {s}")
        return mapping[s]

    def turn_left(self) -> Direction:
        return Direction((self.value - 1) % 4)

    def turn_right(self) -> Direction:
        return Direction((self.value + 1) % 4)

    def turn_180(self) -> Direction:
        return Direction((self.value + 2) % 4)

    @property
    def delta(self) -> Tuple[int, int]:
        """Returns (dr, dc) for advancing in this direction."""
        if self == Direction.NORTH:
            return (1, 0)
        elif self == Direction.EAST:
            return (0, 1)
        elif self == Direction.SOUTH:
            return (-1, 0)
        elif self == Direction.WEST:
            return (0, -1)
        raise RuntimeError("Unreachable")

    def relative_to_absolute(self, rel: str) -> Direction:
        """
        Map relative sensor direction ('F', 'L', 'R', 'B') to absolute direction.
        """
        rel = rel.strip().upper()
        if rel in ("F", "FRONT"):
            return self
        elif rel in ("L", "LEFT"):
            return self.turn_left()
        elif rel in ("R", "RIGHT"):
            return self.turn_right()
        elif rel in ("B", "BACK"):
            return self.turn_180()
        raise ValueError(f"Unknown relative direction: {rel}")


def heading_from_arm_reference(start_heading: Direction, firmware_heading: int) -> Direction:
    """Map firmware's ARM-relative CCW cardinal index into maze N/E/S/W.

    Firmware index 0 is the direction faced on the successful DISARMED->ARM
    transition; positive indices turn left (counter-clockwise). Maze headings
    increase clockwise (N=0, E=1), so subtract the firmware index from the
    maze direction supplied as ``start_heading``. Recoverable fault re-ARM
    retains the firmware reference, so callers must retain this original value.
    """
    return Direction((int(start_heading) - int(firmware_heading)) % 4)


class WallState(IntEnum):
    """Edge state between adjacent cells or outer boundary."""
    UNKNOWN = 0
    OPEN = 1
    WALL = 2

    def is_passable(self, treat_unknown_as_open: bool = False) -> bool:
        if self == WallState.OPEN:
            return True
        if self == WallState.UNKNOWN:
            return treat_unknown_as_open
        return False


class Primitive(StrEnum):
    """Movement primitives executed by the robot controller."""
    FWD_CELL = "FWD_CELL"
    TURN_L90 = "TURN_L90"
    TURN_R90 = "TURN_R90"
    TURN_180 = "TURN_180"
    HALT = "HALT"
    RECENTRE = "RECENTRE"   # brain-requested fore-aft re-centre against the front wall (never emitted by the planners)


@dataclass(frozen=True)
class PlannedAction:
    """A movement primitive with repetition/length."""
    primitive: Primitive
    count: int = 1

    def __repr__(self) -> str:
        if self.primitive == Primitive.FWD_CELL and self.count > 1:
            return f"FWD_CELL({self.count})"
        return self.primitive.value


@dataclass(frozen=True)
class Pose:
    """Robot pose in integer grid coordinates (r, c) and cardinal heading."""
    r: int
    c: int
    heading: Direction

    def as_tuple(self) -> Tuple[int, int, Direction]:
        return (self.r, self.c, self.heading)

    def forward(self, n: int = 1) -> Pose:
        dr, dc = self.heading.delta
        return Pose(self.r + dr * n, self.c + dc * n, self.heading)

    def turn_left(self) -> Pose:
        return Pose(self.r, self.c, self.heading.turn_left())

    def turn_right(self) -> Pose:
        return Pose(self.r, self.c, self.heading.turn_right())

    def turn_180(self) -> Pose:
        return Pose(self.r, self.c, self.heading.turn_180())


# Raw sonar channel state for the bounded exit rule (requirement B, 2026-11-19):
# ("echo", median_mm) = at least one valid sample in the window (median of them);
# ("blind", None) = samples arrived but NONE valid (no echo: the open-field signature);
# None = no sample in the window (telemetry gap: no statement either way).
SonarState = Optional[Tuple[str, Optional[float]]]


@dataclass
class CellObservation:
    """
    Observation at the current cell.
    walls dict maps relative direction ('L', 'F', 'R', optional 'B') to bool:
      True = wall detected
      False = open (no wall detected)
      None = unknown (no evidence; never recorded in the map)
    """
    walls: Dict[str, Optional[bool]]   # value None = UNKNOWN side: no evidence either way
    pose: Optional[Pose] = None
    confidence: float = 1.0
    heading: Optional["Direction"] = None   # mapped absolute maze cardinal (N=0,E=1,S=2,W=3)
    # Raw side-echo evidence (confirm-exit fix, 2026-11-19): (left, right), True = the side
    # sonar returned ANY echo recently (structure within the ~4 m range, even far down a
    # corridor); False = the channel is blind (no echo - the measured fully-outside
    # signature). None = not provided (unit tests / old callers): the exit confirmation
    # falls back to the wall bits alone.
    side_echo: Optional[Tuple[bool, bool]] = None
    # Bounded exit-confirmation evidence (requirement B, 2026-11-19): per-channel raw
    # sonar state so a NEAR echo (maze structure) can be told from a FAR one (room wall /
    # corridor depth - neutral). Each channel: ("echo", median_mm) | ("blind", None) =
    # samples arrived but none valid (the open-field signature) | None = no data.
    side_states: Optional[Tuple[SonarState, SonarState]] = None
    side_mm: Optional[Tuple[Optional[float], Optional[float]]] = None
    front_state: Optional[SonarState] = None
    front_stable: Optional[bool] = None
    fw_walls: Optional[int] = None
    since_age_s: Optional[float] = None
    front_samples: Optional[int] = None
    front_valid: Optional[int] = None


@dataclass
class GoalConfig:
    """Goal definition for maze navigation."""
    target_cells: Set[Tuple[int, int]]
    mode: str = "CENTER_2X2"

    @classmethod
    def center_2x2(cls, height: int, width: int) -> GoalConfig:
        """Standard micromouse center goal."""
        r_mid = height // 2
        c_mid = width // 2
        if height >= 2 and width >= 2:
            cells = {
                (r_mid - 1, c_mid - 1),
                (r_mid - 1, c_mid),
                (r_mid, c_mid - 1),
                (r_mid, c_mid),
            }
        else:
            cells = {(r_mid, c_mid)}
        return cls(target_cells=cells, mode="CENTER_2X2")

    @classmethod
    def single_cell(cls, r: int, c: int) -> GoalConfig:
        return cls(target_cells={(r, c)}, mode="SINGLE_CELL")

    @classmethod
    def custom(cls, cells: Iterable[Tuple[int, int]], mode: str = "CUSTOM") -> GoalConfig:
        return cls(target_cells=set(cells), mode=mode)

    def is_goal(self, r: int, c: int) -> bool:
        return (r, c) in self.target_cells
