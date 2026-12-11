"""
echomaze_brain.core.motion_budget
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
How long one motion primitive may take, so that nobody gives up on a move that is still legitimate.

The firmware ends every primitive by its own deadline (firmware_esp32/lib/core/primitive_controller.cpp):
a FWD_CELL gets ``cells x CELL_MS`` for the cruise plus the whole align phase and a margin, a turn gets
twice its expected time plus a margin and never starts a re-centre that would outlast
RECENTER_TOTAL_BUDGET_MS. The brain waits for that verdict; the ui_bridge gateway waits for the brain's
answer to /agent/motion. A wait shorter than the primitive reports a timeout for a move that is still
running (AI-agent step (b), open risk 2: a 3-cell FWD and the reverse composite take longer than the
gateway's flat 20 s on hardware).

Numbers are the firmware's (firmware_esp32/include/robot_config.h) and the brain's own waits
(brain_node._execute_primitive_detail_inner, _agent_fwd_run). Pure arithmetic: no ROS, nothing moves.
"""

from __future__ import annotations

from typing import Sequence, Tuple

from .types import Primitive

# --- firmware deadlines (robot_config.h) ----------------------------------------------------------
# CELL_MS: one 365 mm cell at the SLOWEST build's CRUISE_SPEED_MM_S (real car 180 mm/s -> 2028 ms; the simulator's
# 372 mm/s gives 971 ms). A wait only bounds when the brain gives up, so the slower car sets it for both.
CELL_MS = 2028.0
CELL_MS_MAX_PERMILLE = 1250            # CELL_MS_COMP_MAX_PERMILLE: the battery compensation ceiling
FWD_ALIGN_MAX_MS = 9000.0              # FWD_ALIGN_MAX_MS: the whole align phase after the cruise
FWD_ALIGN_VERIFY_EXTRA_MS = 2500.0     # granted at most twice (last align iteration, dead-zone back-off)
CELL_TIMEOUT_MARGIN_MS = 1000.0        # CELL_TIMEOUT_MARGIN_MS

# --- the brain's own waits ------------------------------------------------------------------------
LINK_WAIT_S = 2.0                      # action server discovery, before a goal is sent
GOAL_ACCEPT_WAIT_S = 5.0               # wait for the goal response
RESULT_WAIT_S = 15.0                   # the verdict of a 1-cell FWD or of a turn
BRAIN_MARGIN_S = 1.0
# The at-rest ruler before a FWD, the settle and the samples after it, and a STOP with a re-measure
# (brain_node._agent_fwd_run, _agent_fwd_verified).
AGENT_FWD_MEASURE_S = 10.0

# --- the gateway's wait for the brain (ui_bridge assistant_tools) ---------------------------------
GATEWAY_MARGIN_S = 5.0
HALT_CONFIRM_S = 2.0                   # a HALT is confirmed, never waited for

# /agent/motion request codes (AgentMotion.srv): 1-5 are the firmware primitive types, 7 is the brain's
# one-cell reverse composite (TURN_180, FWD_CELL 1, TURN_180). Mirrors brain_node.AGENT_*.
FWD_CELL, TURN_L90, TURN_R90, TURN_180, HALT, RECENTRE, BACK_CELL = 1, 2, 3, 4, 5, 6, 7

FWD_FIXED_S = (FWD_ALIGN_MAX_MS + CELL_TIMEOUT_MARGIN_MS + 2.0 * FWD_ALIGN_VERIFY_EXTRA_MS) / 1000.0 + BRAIN_MARGIN_S


REF_PITCH_MM = 365.0                   # CELL_LENGTH_MM of the reference maze; CELL_MS is timed for it


def cell_s(pitch_mm: float = REF_PITCH_MM) -> float:
    """One cell of cruise at the worst battery compensation: 2.54 s for the 365 mm reference pitch. The firmware
    times a cell as pitch / CRUISE_SPEED_MM_S (cell_geometry.h cellMs()), so the budget scales with the pitch."""
    return CELL_MS * (pitch_mm / REF_PITCH_MM) * CELL_MS_MAX_PERMILLE / 1000.0 / 1000.0


def result_wait_s(prim: Primitive, cells: int = 1, pitch_mm: float = REF_PITCH_MM) -> float:
    """How long the brain waits for the firmware's verdict of one primitive.

    The turns keep the historical 15 s: the firmware keeps a turn under 14 s to fit inside it
    (RECENTER_TOTAL_BUDGET_MS, its F7 guard). Every FWD (1-3 cells) gets cells x per-cell budget + the align
    phase and margins, which is the firmware's own deadline plus one second: at the real car's 180 mm/s even
    one cell can outlast a flat 15 s.
    """
    if prim == Primitive.FWD_CELL:
        return max(RESULT_WAIT_S, max(1, cells) * cell_s(pitch_mm) + FWD_FIXED_S)
    return RESULT_WAIT_S


def call_bound_s(steps: Sequence[Tuple[Primitive, int]]) -> float:
    """Upper bound of one /agent/motion call made of ``steps`` = [(primitive, cells), ...]: every primitive
    with its dispatch waits and its verdict wait, plus the measurement the brain makes around a FWD."""
    return sum(
        LINK_WAIT_S + GOAL_ACCEPT_WAIT_S + result_wait_s(prim, cells)
        + (AGENT_FWD_MEASURE_S if prim == Primitive.FWD_CELL else 0.0)
        for prim, cells in steps
    )


def gateway_timeout_s(code: int, param: int = 0) -> float:
    """How long the gateway waits for the brain's answer to one /agent/motion request.

    Scales with the primitive: a FWD with its cell count, a turn with one primitive, the reverse composite
    with its three. HALT is only confirmed: it is dispatched first and never waited for like a motion.
    """
    if code == HALT:
        return HALT_CONFIRM_S
    if code == FWD_CELL:
        steps = [(Primitive.FWD_CELL, max(1, int(param)))]
    elif code in (TURN_L90, TURN_R90, TURN_180):
        steps = [({TURN_L90: Primitive.TURN_L90, TURN_R90: Primitive.TURN_R90, TURN_180: Primitive.TURN_180}[code], 0)]
    elif code == BACK_CELL:
        # brain_node._agent_move_back: about-face, one FWD with its ruler, a link wait, about-face again.
        steps = [(Primitive.TURN_180, 0), (Primitive.FWD_CELL, 1), (Primitive.TURN_180, 0)]
        return call_bound_s(steps) + LINK_WAIT_S + GATEWAY_MARGIN_S
    else:
        steps = [(Primitive.HALT, 0)]
    return call_bound_s(steps) + GATEWAY_MARGIN_S


__all__ = [
    "AGENT_FWD_MEASURE_S", "BACK_CELL", "BRAIN_MARGIN_S", "CELL_MS", "CELL_MS_MAX_PERMILLE", "CELL_TIMEOUT_MARGIN_MS",
    "FWD_ALIGN_MAX_MS", "FWD_ALIGN_VERIFY_EXTRA_MS", "FWD_CELL", "FWD_FIXED_S", "GATEWAY_MARGIN_S", "GOAL_ACCEPT_WAIT_S",
    "HALT", "HALT_CONFIRM_S", "LINK_WAIT_S", "RECENTRE", "RESULT_WAIT_S", "TURN_180", "TURN_L90", "TURN_R90",
    "call_bound_s", "cell_s", "gateway_timeout_s", "result_wait_s",
]
