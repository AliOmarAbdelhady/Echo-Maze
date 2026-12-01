#!/usr/bin/env python3
"""Unit tests for TT DC motor model, kinematics, and UDP packet serialization."""

import math
import struct
from echomaze_sim.motor_model import TTMotorModel, TTMotorConfig
from echomaze_sim.sonar_emulator import SequentialSonarEmulator


def test_motor_deadband():
    """PWM duty below deadband (64, ~25%) must output exactly 0.0 m/s."""
    model = TTMotorModel()

    assert model.pwm_to_wheel_speed(0) == 0.0
    assert model.pwm_to_wheel_speed(30) == 0.0
    assert model.pwm_to_wheel_speed(63) == 0.0
    assert model.pwm_to_wheel_speed(-63) == 0.0

    # Above deadband must produce non-zero speed
    assert model.pwm_to_wheel_speed(65) > 0.0
    assert model.pwm_to_wheel_speed(-65) < 0.0


def test_motor_symmetry_and_saturation():
    """Forward and reverse speeds must be symmetrical; PWM clamped at 255."""
    model = TTMotorModel()

    speed_fwd = model.pwm_to_wheel_speed(150)
    speed_rev = model.pwm_to_wheel_speed(-150)
    assert math.isclose(speed_fwd, -speed_rev, abs_tol=1e-6)

    # Clamping at 255
    speed_255 = model.pwm_to_wheel_speed(255)
    speed_over = model.pwm_to_wheel_speed(300)
    assert math.isclose(speed_255, speed_over, abs_tol=1e-6)


def test_battery_voltage_scaling():
    """Higher battery voltage delivers higher wheel velocity for the same PWM."""
    model = TTMotorModel()

    speed_at_8v4 = model.pwm_to_wheel_speed(200, v_batt=8.4)
    speed_at_7v4 = model.pwm_to_wheel_speed(200, v_batt=7.4)
    speed_at_7v0 = model.pwm_to_wheel_speed(200, v_batt=7.0)

    assert speed_at_8v4 > speed_at_7v4 > speed_at_7v0


def test_diff_drive_kinematics():
    """Test straight forward, reverse, and skid-steer in-place pivot turns."""
    model = TTMotorModel()

    # Straight forward
    vx, wz = model.diff_drive_kinematics(200, 200)
    assert vx > 0.0
    assert math.isclose(wz, 0.0, abs_tol=1e-6)

    # Straight reverse
    vx, wz = model.diff_drive_kinematics(-200, -200)
    assert vx < 0.0
    assert math.isclose(wz, 0.0, abs_tol=1e-6)

    # In-place turn right (left forward, right reverse)
    vx, wz = model.diff_drive_kinematics(200, -200)
    assert math.isclose(vx, 0.0, abs_tol=1e-6)
    assert wz < 0.0  # clockwise / negative yaw rate

    # In-place turn left (left reverse, right forward)
    vx, wz = model.diff_drive_kinematics(-200, 200)
    assert math.isclose(vx, 0.0, abs_tol=1e-6)
    assert wz > 0.0  # counter-clockwise / positive yaw rate


def test_udp_packet_serialization():
    """Verify binary byte layouts for SIM_HAL socket contract."""
    # 1. Telemetry Packet: 20 bytes Little-Endian (<hhhhhHii)
    # [front_mm (2B)] [left_mm (2B)] [right_mm (2B)] [heading_cdeg (2B)] [gyro_z (2B)] [vbat_mv (2B)] [ticks_l (4B)] [ticks_r (4B)]
    telem_bytes = struct.pack(
        '<hhhhhHii',
        350,    # front_mm = 350mm
        100,    # left_mm = 100mm
        105,    # right_mm = 105mm
        9000,   # heading_cdeg = 90.00 deg
        -250,   # gyro_z = -2.50 deg/s
        7400,   # vbat_mv = 7400mV
        0,      # ticks_l = 0 (no encoders)
        0       # ticks_r = 0 (no encoders)
    )
    assert len(telem_bytes) == 20

    # Unpack check
    f, l, r, head, gz, vbat, tl, tr = struct.unpack('<hhhhhHii', telem_bytes)
    assert f == 350
    assert l == 100
    assert r == 105
    assert head == 9000
    assert gz == -250
    assert vbat == 7400
    assert tl == 0 and tr == 0

    # 2. Motor Command Packet: 4 bytes Little-Endian (<hh)
    # [pwm_l (2B)] [pwm_r (2B)]
    motor_bytes = struct.pack('<hh', 200, -180)
    assert len(motor_bytes) == 4

    pwmL, pwmR = struct.unpack('<hh', motor_bytes)
    assert pwmL == 200
    assert pwmR == -180


def test_sequential_sonar_emulator():
    """Verify sequential round-robin firing with dead-time delay."""
    emu = SequentialSonarEmulator(dead_time_sec=0.030)

    # Initial state
    t0 = 1000.0
    emu.update_raw_range("front", 0.35)
    emu.update_raw_range("left", 0.10)
    emu.update_raw_range("right", 0.12)

    # Step 1: Front pings
    f, l, r = emu.step(now=t0)
    assert f == 350

    # Step 2: Step before dead_time expires (e.g. 15ms later) -> no change
    f, l, r = emu.step(now=t0 + 0.015)
    # Left has not updated yet
    assert emu.readings["left"].timestamp == 0.0

    # Step 3: Step after dead_time (35ms later) -> Left pings
    f, l, r = emu.step(now=t0 + 0.035)
    assert l == 100
    assert emu.readings["left"].timestamp == t0 + 0.035

    # Step 4: Step after second dead_time (70ms later) -> Right pings
    f, l, r = emu.step(now=t0 + 0.070)
    assert r == 120
    assert emu.readings["right"].timestamp == t0 + 0.070
