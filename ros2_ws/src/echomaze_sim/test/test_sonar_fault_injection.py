"""Tests for deterministic per-ping sonar fault injection."""

from echomaze_sim.sonar_emulator import (
    SequentialSonarEmulator,
    SonarFaultInjector,
    SonarFaultProfile,
)


def test_dropout_produces_invalid_no_echo_reading():
    injector = SonarFaultInjector({
        "front": SonarFaultProfile(dropout_probability=1.0),
        "left": SonarFaultProfile(),
        "right": SonarFaultProfile(),
    })
    emulator = SequentialSonarEmulator(fault_injector=injector)
    emulator.update_raw_range("front", 0.4)

    front, _, _ = emulator.step(now=1.0)

    assert front == -1
    assert not emulator.readings["front"].valid


def test_stuck_sensor_uses_configured_value():
    injector = SonarFaultInjector({
        "front": SonarFaultProfile(stuck_value_m=0.275),
        "left": SonarFaultProfile(),
        "right": SonarFaultProfile(),
    })
    emulator = SequentialSonarEmulator(fault_injector=injector)
    emulator.update_raw_range("front", 0.9)

    front, _, _ = emulator.step(now=1.0)

    assert front == 275


def test_noise_and_spike_are_applied_to_ping_sample():
    injector = SonarFaultInjector({
        "front": SonarFaultProfile(
            noise_sigma_m=0.01,
            spike_probability=1.0,
            spike_delta_m=0.5,
        ),
        "left": SonarFaultProfile(),
        "right": SonarFaultProfile(),
    }, seed=42)
    emulator = SequentialSonarEmulator(fault_injector=injector)
    emulator.update_raw_range("front", 0.4)

    front, _, _ = emulator.step(now=1.0)

    assert 880 <= front <= 920


def test_fault_profile_defaults_leave_range_unchanged():
    emulator = SequentialSonarEmulator(fault_injector=SonarFaultInjector(seed=42))
    emulator.update_raw_range("front", 0.4)

    front, _, _ = emulator.step(now=1.0)

    assert front == 400
