"""
motor_model.py - TT DC Motor & 4WD Skid-Steer Physics Model for EchoMaze.

Translates firmware PWM duty cycles (-255 to +255) into realistic wheel
velocities and chassis Twist, incorporating:
- L298N H-Bridge voltage drop (Vsat ~ 2.0V)
- Battery voltage scaling (7.0V - 8.4V, nominal 7.4V)
- Static friction deadband (~25-30% PWM, threshold = 64)
- Motor speed saturation at maximum voltage
- Skid-steer track kinematics (wheel separation = 0.15m, radius = 0.0325m)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple


@dataclass
class TTMotorConfig:
    v_batt_nominal: float = 7.4       # 2S Li-Ion nominal voltage (V)
    l298n_v_drop: float = 2.0         # L298N bipolar Darlington drop (V)
    rated_voltage: float = 6.0        # TT motor rated voltage (V)
    no_load_rpm_at_rated: float = 200.0 # No-load RPM at rated 6.0V
    wheel_radius_m: float = 0.0325    # TT rubber wheel radius (65mm diameter)
    track_width_m: float = 0.15       # Center-to-center wheel separation (m)
    pwm_deadband: int = 64            # Deadband threshold (~25% of 255)
    pwm_max: int = 255                # Maximum PWM command value


class TTMotorModel:
    """Simulates physical TT gearmotors driven by L298N dual H-bridges."""

    def __init__(self, config: TTMotorConfig = TTMotorConfig()):
        self.cfg = config

    def pwm_to_wheel_speed(self, pwm: int, v_batt: float | None = None) -> float:
        """
        Convert signed PWM command (-255 to +255) to wheel linear velocity (m/s).

        Returns:
            v_wheel (float): Linear velocity of wheel contact point in m/s.
        """
        if v_batt is None:
            v_batt = self.cfg.v_batt_nominal

        # Clamp PWM to [-255, 255]
        pwm_clamped = max(-self.cfg.pwm_max, min(self.cfg.pwm_max, int(pwm)))
        sign = 1.0 if pwm_clamped >= 0 else -1.0
        pwm_abs = abs(pwm_clamped)

        # Deadband check: static friction prevents rotor movement
        if pwm_abs < self.cfg.pwm_deadband:
            return 0.0

        # Effective duty cycle above static deadband
        active_range = self.cfg.pwm_max - self.cfg.pwm_deadband
        duty = (pwm_abs - self.cfg.pwm_deadband) / float(active_range)

        # Voltage scaling: effective voltage delivered to motor terminals
        v_motor_max = max(0.0, v_batt - self.cfg.l298n_v_drop)
        v_ratio = v_motor_max / self.cfg.rated_voltage

        # Real RPM under no-load / running load
        rpm = duty * self.cfg.no_load_rpm_at_rated * v_ratio

        # Angular velocity in rad/s: omega = rpm * 2*pi / 60
        omega = sign * (rpm * 2.0 * math.pi / 60.0)

        # Linear speed: v = omega * r
        return omega * self.cfg.wheel_radius_m

    def diff_drive_kinematics(
        self, pwm_l: int, pwm_r: int, v_batt: float | None = None
    ) -> Tuple[float, float]:
        """
        Calculate chassis linear velocity v_x (m/s) and angular velocity omega_z (rad/s)
        from Left and Right PWM commands.

        Returns:
            (v_x, omega_z): Tuple of linear velocity (m/s) and angular velocity (rad/s).
        """
        v_l = self.pwm_to_wheel_speed(pwm_l, v_batt)
        v_r = self.pwm_to_wheel_speed(pwm_r, v_batt)

        # Forward velocity: average of left and right
        v_x = (v_r + v_l) / 2.0

        # Yaw rate: (v_right - v_left) / track_width
        omega_z = (v_r - v_l) / self.cfg.track_width_m

        return v_x, omega_z
