"""Maze geometry chosen by the owner (rows, columns, cell size) and every distance derived from it.

The brain's distance rules were tuned on the reference maze: 350 mm inside each cell, 15 mm walls (365 mm pitch),
a 250 x 150 mm chassis. When the owner enters another cell size, each rule moves with the physical quantity it
measures:

* a reading of THIS cell's wall (front stop, side wall, graze limits) shifts by the change of the free gap between
  chassis and wall, ``(inner - 350) / 2`` (the robot stays centred, so both gaps grow by half the extra width);
* a reading that spans cells (open thresholds, far-echo windows, re-centre limits) scales with the pitch.

Limits: the chassis pivots inside a circle of sqrt(250^2 + 150^2) = 292 mm, so the inside of a cell must be at least
300 mm or a 90 deg turn hits the walls. Above 600 mm the side walls (gap > 225 mm) leave the side sonars' wall band.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

REF_INNER_MM = 350.0
REF_WALL_MM = 15.0
REF_PITCH_MM = REF_INNER_MM + REF_WALL_MM
CHASSIS_LENGTH_MM = 250.0
CHASSIS_WIDTH_MM = 150.0
PIVOT_DIAMETER_MM = math.hypot(CHASSIS_LENGTH_MM, CHASSIS_WIDTH_MM)   # 291.5 mm

MIN_INNER_MM = 300.0
MAX_INNER_MM = 600.0
MIN_WALL_MM = 3.0
MAX_WALL_MM = 50.0
MIN_CELLS = 2
MAX_CELLS = 16


@dataclass(frozen=True)
class MazeGeometry:
    rows: int = 4
    cols: int = 4
    inner_mm: float = REF_INNER_MM
    wall_mm: float = REF_WALL_MM

    @property
    def pitch_mm(self) -> float:
        return self.inner_mm + self.wall_mm

    @property
    def gap_shift_mm(self) -> float:
        """Change of the chassis-to-wall gap against the reference maze (front and side alike)."""
        return (self.inner_mm - REF_INNER_MM) / 2.0

    @property
    def pitch_scale(self) -> float:
        return self.pitch_mm / REF_PITCH_MM

    def near(self, ref_mm: float) -> float:
        """A distance to this cell's own wall, tuned on the reference maze."""
        return ref_mm + self.gap_shift_mm

    def span(self, ref_mm: float) -> float:
        """A distance that spans cells, tuned on the reference maze."""
        return ref_mm * self.pitch_scale

    def validate(self) -> str:
        """'' when usable, otherwise why not (shown to the owner)."""
        if not (MIN_CELLS <= int(self.rows) <= MAX_CELLS and MIN_CELLS <= int(self.cols) <= MAX_CELLS):
            return f"rows and columns must be {MIN_CELLS}..{MAX_CELLS}"
        if not (MIN_INNER_MM <= self.inner_mm <= MAX_INNER_MM):
            return (f"cell size (inside, wall to wall) must be {MIN_INNER_MM:.0f}..{MAX_INNER_MM:.0f} mm: the car "
                    f"needs {PIVOT_DIAMETER_MM:.0f} mm to turn, and the side sonars lose walls beyond 600 mm")
        if not (MIN_WALL_MM <= self.wall_mm <= MAX_WALL_MM):
            return f"wall thickness must be {MIN_WALL_MM:.0f}..{MAX_WALL_MM:.0f} mm"
        return ""

    def with_size(self, rows: int, cols: int) -> "MazeGeometry":
        return replace(self, rows=int(rows), cols=int(cols))

    def to_dict(self) -> dict:
        return {"rows": int(self.rows), "cols": int(self.cols), "inner_mm": float(self.inner_mm),
                "wall_mm": float(self.wall_mm), "pitch_mm": float(self.pitch_mm)}

    @classmethod
    def from_dict(cls, d: dict) -> "MazeGeometry":
        return cls(rows=int(d["rows"]), cols=int(d["cols"]), inner_mm=float(d["inner_mm"]),
                   wall_mm=float(d.get("wall_mm", REF_WALL_MM)))
