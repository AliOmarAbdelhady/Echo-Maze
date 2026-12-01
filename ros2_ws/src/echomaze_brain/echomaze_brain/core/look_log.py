"""One-line description of a scan look (batch-6 RCA P4): the evidence the explorer is about to consume.

Pure formatting, no ROS. Logged at INFO for every CELL_OBS so a wrong OPEN/WALL decision can be traced to the raw sonar
state, the firmware wall bits and the sample window (``since`` age, front sample count) that produced it.
"""
from __future__ import annotations

from typing import Optional

from .types import CellObservation


def _state(s) -> str:
    if s is None:
        return "none"
    kind, mm = s
    return "blind" if mm is None else f"{kind}:{mm:.0f}mm"


def _wall(v: Optional[bool]) -> str:
    return "?" if v is None else ("W" if v else "o")


def format_look(fw_walls: int, obs: CellObservation, *, since_age_s: float, front_samples: int,
                front_valid: int) -> str:
    """``[SCAN LOOK] fw_walls=0x04 L=W F=o R=W front=echo:728mm L=... since_age=0.41s front_samples=7 (valid 7)``"""
    w = obs.walls
    side = obs.side_states or (None, None)
    return (
        f"[SCAN LOOK] fw_walls=0x{fw_walls & 0xFF:02x} walls L={_wall(w.get('L'))} F={_wall(w.get('F'))} "
        f"R={_wall(w.get('R'))} front={_state(obs.front_state)} left={_state(side[0])} right={_state(side[1])} "
        f"since_age={since_age_s:.2f}s front_samples={front_samples} (valid {front_valid})"
    )
