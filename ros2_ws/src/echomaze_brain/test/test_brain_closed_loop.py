"""Small always-on sample of the real brain-node closed-loop stress harness."""

from echomaze_brain.brain_node import _independent_range_values
from tools.brain_closed_loop import run_suite


def test_front_ruler_uses_independent_refreshes_not_repeated_telemetry_frames():
    """44 Hz telemetry repeats a pre-FWD echo until the ~120 ms sonar refresh.

    Taking the first three messages would return [426, 426, 426] and claim zero
    travel.  Refresh-spaced samples retain only one stale value, so the median is
    the new 61 mm wall echo and the one-cell ruler remains usable.
    """
    samples = [
        (0.023, 426.0), (0.046, 426.0), (0.069, 426.0), (0.092, 426.0),
        (0.137, 61.0), (0.160, 61.0), (0.183, 61.0), (0.274, 61.0), (0.297, 61.0),
    ]
    assert [value for stamp, value in samples if stamp > 0.0][:3] == [426.0, 426.0, 426.0]
    assert _independent_range_values(samples, 0.0, 0.12, 3) == [426.0, 61.0, 61.0]


def test_random_closed_loop_modes_are_collision_and_map_error_free():
    results = run_suite(2, seed=73, motion_fail_rate=0.0, timeout_s=35.0)

    assert len(results) == 6
    assert all(result.accepted for result in results), results
    assert sum(result.collisions for result in results) == 0, results
    assert sum(result.map_errors for result in results) == 0, results
    assert all(result.stage != "HARNESS_TIMEOUT" for result in results), results
    assert {result.mode for result in results} == {"SCAN", "A_TO_B", "ESCAPE"}
