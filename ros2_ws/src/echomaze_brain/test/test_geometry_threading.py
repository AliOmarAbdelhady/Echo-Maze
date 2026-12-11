"""The owner's cell size reaches every distance rule (2026-12-09): Markov, Navigator, heading check, motion budget."""
import pytest

from echomaze_brain.core.geometry import MazeGeometry
from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.motion_budget import RESULT_WAIT_S, cell_s, result_wait_s
from echomaze_brain.core.navigator import PARTIAL_FRONT_STOP_MM, Navigator, NavMode
from echomaze_brain.core.types import Direction, PlannedAction, Pose, Primitive


def test_reference_markov_constants_are_unchanged():
    m = MarkovGridLocalizer(4, 4)
    assert (m.front_wall_mm, m.side_wall_mm, m.side_open_mm) == (61.0, 100.0, 465.0)
    assert (m.front_near_max_mm, m.side_near_max_mm, m.open_contradiction_mm) == (180.0, 200.0, 140.0)
    assert m.open_min_mm == pytest.approx(300.0)


def test_markov_expectations_follow_a_bigger_cell():
    g = MazeGeometry(rows=4, cols=4, inner_mm=500, wall_mm=15)     # 75 mm farther from each own wall
    m = MarkovGridLocalizer(4, 4, cell_pitch_mm=g.pitch_mm, gap_shift_mm=g.gap_shift_mm)
    assert g.gap_shift_mm == pytest.approx(75.0)
    assert m.side_wall_mm == pytest.approx(175.0)
    assert m.side_open_mm == pytest.approx(175.0 + 515.0)
    assert m.front_wall_mm == pytest.approx(136.0)
    # a centred reading of an own wall is near; the next cell's wall is open
    assert m.side_near_max_mm > m.side_wall_mm and m.open_min_mm < m.side_open_mm


def test_navigator_front_stop_and_pitch_follow_the_geometry():
    g = MazeGeometry(rows=4, cols=4, inner_mm=400, wall_mm=20)
    nav = Navigator(MazeMap(4, 4), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH),
                    cell_pitch_mm=g.pitch_mm, gap_shift_mm=g.gap_shift_mm)
    assert nav._cell_pitch_mm == pytest.approx(420.0)
    assert nav._front_stop_mm == pytest.approx(PARTIAL_FRONT_STOP_MM + 25.0)
    ref = Navigator(MazeMap(4, 4), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH))
    assert (ref._cell_pitch_mm, ref._front_stop_mm) == (365.0, PARTIAL_FRONT_STOP_MM)


def test_commit_without_a_pitch_keeps_the_owner_pitch():
    nav = Navigator(MazeMap(4, 4), NavMode.ESCAPE, Pose(0, 0, Direction.NORTH), cell_pitch_mm=500.0)
    nav.commit(PlannedAction(Primitive.TURN_L90), success=False, reason="x", link_lost=True)
    assert nav._cell_pitch_mm == 500.0


def test_multi_cell_wait_scales_with_the_pitch():
    assert cell_s(730.0) == pytest.approx(2 * cell_s())
    assert result_wait_s(Primitive.FWD_CELL, 1, pitch_mm=600.0) > result_wait_s(Primitive.FWD_CELL, 1) > RESULT_WAIT_S
    assert result_wait_s(Primitive.FWD_CELL, 8, pitch_mm=600.0) > result_wait_s(Primitive.FWD_CELL, 8)
