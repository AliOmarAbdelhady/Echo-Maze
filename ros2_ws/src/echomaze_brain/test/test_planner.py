import pytest
from echomaze_brain.core.types import Direction, Primitive
from echomaze_brain.core.planner import plan_primitives


def test_planner_straight_merge():
    # Straight path going North 3 steps
    path = [(0, 0), (1, 0), (2, 0), (3, 0)]
    actions, metrics = plan_primitives(path, Direction.NORTH)

    assert len(actions) == 1
    assert actions[0].primitive == Primitive.FWD_CELL
    assert actions[0].count == 3
    assert metrics["turns_count"] == 0
    assert metrics["total_cells"] == 3


def test_planner_turn_and_straight():
    # (0, 0) -> (1, 0) [N], then turn East -> (1, 1), (1, 2)
    path = [(0, 0), (1, 0), (1, 1), (1, 2)]
    actions, metrics = plan_primitives(path, Direction.NORTH)

    # Expected: FWD_CELL 1, TURN_R90, FWD_CELL 2
    assert len(actions) == 3
    assert actions[0].primitive == Primitive.FWD_CELL
    assert actions[0].count == 1
    assert actions[1].primitive == Primitive.TURN_R90
    assert actions[2].primitive == Primitive.FWD_CELL
    assert actions[2].count == 2
    assert metrics["turns_count"] == 1
    assert metrics["total_cells"] == 3
