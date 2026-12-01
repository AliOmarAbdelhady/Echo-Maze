"""
echomaze_brain.core.planner
~~~~~~~~~~~~~~~~~~~~~~~~~~~
Converts cell paths into motion primitives, merging consecutive straight cells
into FWD_CELL(n) commands and inserting 90/180 degree turns.
"""

from __future__ import annotations
from typing import List, Tuple, Dict, Any
from .types import Direction, Primitive, PlannedAction


def plan_primitives(
    cell_path: List[Tuple[int, int]],
    start_heading: Direction,
) -> Tuple[List[PlannedAction], Dict[str, Any]]:
    """
    Convert a list of adjacent cells [(r0, c0), (r1, c1), ...] into a sequence of
    primitives (FWD_CELL n, TURN_L90, TURN_R90, TURN_180).
    Consecutive forward steps are merged into single FWD_CELL(n) actions.
    
    Returns (actions, metrics_dict).
    """
    if not cell_path or len(cell_path) <= 1:
        return [], {
            "turns_count": 0,
            "net_turn_degrees": 0,
            "total_cells": 0,
            "final_heading": start_heading,
        }

    actions: List[PlannedAction] = []
    current_heading = start_heading
    pending_fwd = 0
    turns_count = 0
    net_turn_degrees = 0

    def flush_forward():
        nonlocal pending_fwd
        if pending_fwd > 0:
            actions.append(PlannedAction(Primitive.FWD_CELL, pending_fwd))
            pending_fwd = 0

    for i in range(len(cell_path) - 1):
        r1, c1 = cell_path[i]
        r2, c2 = cell_path[i + 1]
        dr = r2 - r1
        dc = c2 - c1

        # Determine required direction
        if dr == 1 and dc == 0:
            target_dir = Direction.NORTH
        elif dr == -1 and dc == 0:
            target_dir = Direction.SOUTH
        elif dr == 0 and dc == 1:
            target_dir = Direction.EAST
        elif dr == 0 and dc == -1:
            target_dir = Direction.WEST
        else:
            raise ValueError(f"Non-adjacent cells in path: ({r1},{c1}) -> ({r2},{c2})")

        if target_dir == current_heading:
            pending_fwd += 1
        else:
            flush_forward()

            # Calculate turn needed
            if target_dir == current_heading.turn_left():
                actions.append(PlannedAction(Primitive.TURN_L90))
                turns_count += 1
                net_turn_degrees += 90
            elif target_dir == current_heading.turn_right():
                actions.append(PlannedAction(Primitive.TURN_R90))
                turns_count += 1
                net_turn_degrees -= 90
            elif target_dir == current_heading.turn_180():
                actions.append(PlannedAction(Primitive.TURN_180))
                turns_count += 1
                net_turn_degrees += 180

            current_heading = target_dir
            pending_fwd = 1

    flush_forward()

    metrics = {
        "turns_count": turns_count,
        "net_turn_degrees": net_turn_degrees,
        "total_cells": len(cell_path) - 1,
        "final_heading": current_heading,
    }
    return actions, metrics
