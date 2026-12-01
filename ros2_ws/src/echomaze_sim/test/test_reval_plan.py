"""Geometry/plan checks of the Gazebo re-validation suite (no Gazebo needed)."""
import os, sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'diagnostics'))
sys.path.insert(0, str(HERE.parents[2] / 'protocol'))
os.environ.setdefault('ECHOMAZE_OUT_DIR', '/tmp/echomaze_reval_plan_test')

import run_suite_reval_v2 as rv  # noqa: E402


def test_end_wall_positions_match_the_validated_corridor_geometry():
    assert abs(rv.wall_inner(1) - 2.0) < 1e-9          # the wall used by the 442ab93f C1 runs
    assert abs(rv.wall_inner(3) - 2.7300) < 1e-9


def test_every_sudden_scenario_has_physical_gap_except_the_documented_late_case():
    bad = []
    for cells, travels in ((1, (50, 150, 250)), (2, (300,)), (3, (600,))):
        for t in travels:
            for wall in (True, False):
                rear, gap = rv.plan_sudden(cells, t / 1000, wall)
                if gap < rv.MIN_GAP_M:
                    bad.append((cells, t, wall, gap))
                if wall:
                    assert rear < rv.wall_inner(cells)    # the obstacle is always in front of the legit wall
    assert bad == []


def test_plan_has_at_least_ten_trials_for_every_scenario_and_all_groups():
    plan = rv.build_plan(10)
    assert all(n >= 10 for _, n, _ in plan)
    groups = {name.split('-')[0] for name, _, _ in plan}
    assert groups == {'L', 'S', 'C', 'T', 'B', 'R'}
    legit = [n for n, _, _ in plan if n.startswith('L-')]
    assert len(legit) == 18                                # 3 cell counts x (base, startinvalid, +-40 mm, +-10% speed)
    assert len([n for n, _, _ in plan if n.startswith('S-')]) == 10
    names = [n for n, _, _ in plan]
    assert len(names) == len(set(names))


def test_appearance_time_model_is_monotonic_and_after_the_start_lag():
    ts = [rv.t_for_travel(t / 1000) for t in (50, 150, 250, 300, 600)]
    assert ts == sorted(ts) and ts[0] > rv.START_LAG_S
