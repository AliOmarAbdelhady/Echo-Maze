"""Regression: a D-pad turn at the default speed must reach the pivot PWM floor (real car did not rotate at PWM 61)."""
from echomaze_ui_bridge.server import TELEOP_PIVOT_MIN_PWM, teleop_wheel_pwm

DEFAULT_SPEED = 0.5      # apps/mobile + apps/web default teleopSpeed
DEFAULT_TURN_GAIN = 3    # apps/mobile teleop.ts / apps/web keyboardDrive.ts


def test_turn_in_place_reaches_pivot_floor():
    left, right = teleop_wheel_pwm(0.0, DEFAULT_SPEED * DEFAULT_TURN_GAIN)  # LEFT = +wz (CCW)
    assert left == -TELEOP_PIVOT_MIN_PWM and right == TELEOP_PIVOT_MIN_PWM
    left, right = teleop_wheel_pwm(0.0, -DEFAULT_SPEED * DEFAULT_TURN_GAIN)
    assert left == TELEOP_PIVOT_MIN_PWM and right == -TELEOP_PIVOT_MIN_PWM


def test_straight_full_speed_unchanged_and_zero_stays_zero():
    assert teleop_wheel_pwm(0.5, 0.0) == (255, 255)
    assert teleop_wheel_pwm(-0.5, 0.0) == (-255, -255)
    assert teleop_wheel_pwm(0.0, 0.0) == (0, 0)


def test_straight_and_arcs_are_not_lifted():
    assert teleop_wheel_pwm(0.06, 0.0) == (30, 30)      # tiny nudge stays tiny
    assert teleop_wheel_pwm(0.2, 0.0) == (102, 102)
    left, right = teleop_wheel_pwm(0.3, 0.5)            # arc: both wheels forward
    assert left > 0 and right > 0 and right > left


def test_outputs_stay_in_range():
    for vx in (-1.0, -0.3, 0.0, 0.3, 1.0):
        for wz in (-5.0, -1.0, 0.0, 1.0, 5.0):
            left, right = teleop_wheel_pwm(vx, wz)
            assert -255 <= left <= 255 and -255 <= right <= 255
