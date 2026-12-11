"""How long the brain and the gateway may wait for one motion primitive (echomaze_brain.core.motion_budget):
derived from the firmware's own deadlines, scaled by the primitive, and never long for a HALT.

AI-agent step (b), open risk 2: the gateway's flat 20 s timed out on a 3-cell FWD and on the reverse composite
while the brain was still (legitimately) executing them on hardware.
"""
import pytest

from echomaze_brain.core import motion_budget as mb
from echomaze_brain.core.types import Primitive

TURNS = (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180)


def test_one_cell_of_cruise_at_the_worst_battery_compensation():
    # CELL_MS 2028 (365 mm at the real car's 180 mm/s) x CELL_MS_COMP_MAX_PERMILLE 1250, robot_config.h
    assert mb.CELL_MS == 2028.0 and mb.CELL_MS_MAX_PERMILLE == 1250
    assert mb.cell_s() == pytest.approx(2.028 * 1.25, abs=1e-12)


def test_the_brain_wait_is_unchanged_for_everything_the_navigator_runs():
    """Every Navigator move is a 1-cell FWD or a turn: those keep the historical 15 s (the firmware caps a turn
    at 14 s to fit inside it), so autonomy times out exactly as before."""
    assert mb.RESULT_WAIT_S == 15.0
    one_cell = mb.cell_s() + mb.FWD_FIXED_S                            # the firmware's own 1-cell deadline + 1 s
    assert one_cell > 15.0                                              # the slow real car outgrew the flat 15 s
    assert mb.result_wait_s(Primitive.FWD_CELL, 1) == pytest.approx(one_cell)
    assert mb.result_wait_s(Primitive.FWD_CELL, 0) == pytest.approx(one_cell)   # a missing count is one cell
    for turn in TURNS:
        assert mb.result_wait_s(turn, 0) == 15.0
    assert mb.result_wait_s(Primitive.HALT, 0) == 15.0
    assert mb.result_wait_s(Primitive.RECENTRE, 0) == 15.0


@pytest.mark.parametrize("cells", [2, 3])
def test_a_multi_cell_fwd_waits_at_least_for_the_firmware_deadline(cells):
    """primitive_controller.cpp: cells x cell time + the whole align phase + a margin, plus the two verify
    extensions the align phase may be granted."""
    firmware = cells * mb.cell_s() + (mb.FWD_ALIGN_MAX_MS + mb.CELL_TIMEOUT_MARGIN_MS
                                      + 2 * mb.FWD_ALIGN_VERIFY_EXTRA_MS) / 1000.0
    wait = mb.result_wait_s(Primitive.FWD_CELL, cells)
    assert wait >= firmware > 15.0


def test_the_wait_grows_with_the_cell_count():
    waits = [mb.result_wait_s(Primitive.FWD_CELL, n) for n in (1, 2, 3)]
    assert waits[1] > waits[0] and waits[2] > waits[1]
    assert waits[2] - waits[1] == pytest.approx(mb.cell_s())            # cells x per-cell budget


def test_a_halt_is_only_confirmed():
    assert mb.HALT_CONFIRM_S == 2.0
    assert mb.gateway_timeout_s(mb.HALT, 0) == mb.HALT_CONFIRM_S


def test_the_gateway_wait_scales_with_the_primitive():
    fwd1 = mb.gateway_timeout_s(mb.FWD_CELL, 1)
    fwd3 = mb.gateway_timeout_s(mb.FWD_CELL, 3)
    turn = mb.gateway_timeout_s(mb.TURN_180, 0)
    back = mb.gateway_timeout_s(mb.BACK_CELL, 1)
    assert fwd3 > fwd1 > 20.0                                           # a 3-cell FWD outgrew the old flat 20 s
    assert turn > mb.RESULT_WAIT_S and turn < fwd1                     # a turn has no ruler around it
    assert back > fwd1 + 2 * turn - 3 * mb.GATEWAY_MARGIN_S             # the composite: two turns and a FWD
    assert mb.gateway_timeout_s(mb.TURN_L90, 0) == mb.gateway_timeout_s(mb.TURN_R90, 0) == turn
    for code in (mb.FWD_CELL, mb.TURN_L90, mb.TURN_R90, mb.TURN_180, mb.BACK_CELL, mb.RECENTRE, 99):
        assert mb.gateway_timeout_s(code, 0) >= mb.RESULT_WAIT_S


@pytest.mark.parametrize("code,param,steps", [
    (mb.FWD_CELL, 1, [(Primitive.FWD_CELL, 1)]),
    (mb.FWD_CELL, 3, [(Primitive.FWD_CELL, 3)]),
    (mb.TURN_L90, 0, [(Primitive.TURN_L90, 0)]),
    (mb.TURN_180, 0, [(Primitive.TURN_180, 0)]),
    (mb.BACK_CELL, 1, [(Primitive.TURN_180, 0), (Primitive.FWD_CELL, 1), (Primitive.TURN_180, 0)]),
])
def test_every_gateway_wait_outlasts_the_brains_own_bound_for_that_call(code, param, steps):
    """The brain answers by the end of its own waits at the latest; the gateway must still be listening then."""
    assert mb.gateway_timeout_s(code, param) >= mb.call_bound_s(steps)
    assert mb.gateway_timeout_s(code, param) - mb.call_bound_s(steps) == pytest.approx(
        mb.GATEWAY_MARGIN_S + (mb.LINK_WAIT_S if code == mb.BACK_CELL else 0.0))


def test_the_codes_are_the_brains_and_the_firmware_primitive_types():
    """motion_budget is one source of truth for both processes: the codes must be what brain_node serves."""
    pytest.importorskip("rclpy")
    from echomaze_brain import brain_node
    assert (mb.FWD_CELL, mb.TURN_L90, mb.TURN_R90, mb.TURN_180, mb.HALT, mb.RECENTRE, mb.BACK_CELL) == (1, 2, 3, 4, 5, 6, 7)
    assert (mb.FWD_CELL, mb.TURN_L90, mb.TURN_R90, mb.TURN_180, mb.HALT, mb.BACK_CELL) == (
        brain_node.AGENT_FWD_CELL, brain_node.AGENT_TURN_L90, brain_node.AGENT_TURN_R90,
        brain_node.AGENT_TURN_180, brain_node.AGENT_HALT, brain_node.AGENT_BACK_CELL)
    assert brain_node.PRIMITIVE_TYPE_MAP == {
        Primitive.FWD_CELL: mb.FWD_CELL, Primitive.TURN_L90: mb.TURN_L90, Primitive.TURN_R90: mb.TURN_R90,
        Primitive.TURN_180: mb.TURN_180, Primitive.HALT: mb.HALT, Primitive.RECENTRE: mb.RECENTRE}


def test_the_brain_node_waits_by_the_budget_not_by_a_constant():
    """A regression pin on the call site: the result wait is the budget for that primitive, not a flat number."""
    import inspect
    pytest.importorskip("rclpy")
    from echomaze_brain import brain_node
    source = inspect.getsource(brain_node.EchoMazeBrainNode._execute_primitive_detail_inner)
    assert "t_res_end = time.time() + result_wait_s(prim, max(1, int(param)), pitch_mm=self.travel_params.pitch_mm)" in source
    assert "+ 15.0" not in source
