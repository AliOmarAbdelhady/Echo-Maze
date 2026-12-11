import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from calibrate_gyro_scale import new_correction, rotation_between_still_periods, unwrap_deg  # noqa: E402


def _series(total_deg: float, rate_dps: float = 180.0, dt: float = 0.05):
    """still 1.5 s, rotate total_deg at rate_dps (wrapped yaw), still 1.5 s."""
    out, t, yaw = [], 0.0, 10.0
    for _ in range(int(1.5 / dt)):
        out.append((t, yaw, 0.1)); t += dt
    steps = int(abs(total_deg) / rate_dps / dt)
    step = total_deg / steps
    for _ in range(steps):
        yaw += step
        out.append((t, ((yaw + 180.0) % 360.0) - 180.0, step / dt)); t += dt
    for _ in range(int(1.5 / dt)):
        out.append((t, ((yaw + 180.0) % 360.0) - 180.0, -0.1)); t += dt
    return out


def test_unwrap_crosses_the_seam():
    assert unwrap_deg([170.0, -175.0, -160.0]) == [170.0, 185.0, 200.0]


def test_three_full_turns_are_measured_through_the_wrap():
    assert abs(rotation_between_still_periods(_series(1080.0)) - 1080.0) < 1e-6
    assert abs(rotation_between_still_periods(_series(-1047.6)) + 1047.6) < 1e-6


def test_no_still_period_after_the_rotation_is_not_a_result():
    s = _series(720.0)
    assert rotation_between_still_periods(s[: len(s) - 25]) is None


def test_correction_for_an_under_reading_gyro():
    assert abs(new_correction(1.0, 3, 1047.6) - 1080.0 / 1047.6) < 1e-9
    assert abs(new_correction(1.02, 3, -1080.0) - 1.02) < 1e-9
