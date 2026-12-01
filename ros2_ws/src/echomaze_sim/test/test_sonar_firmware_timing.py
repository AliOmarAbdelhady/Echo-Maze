"""Firmware-timed sonar model: slot timing, F-L-F-R priority, HAL median, generation counter, wire format."""
import random
import statistics

import pytest

from echomaze_sim.sim_hal_wire import PriorityTracker, pack_sensor, parse_motor
from echomaze_sim.sonar_emulator import FirmwareTimedSonarEmulator, SonarFaultInjector, SonarFaultProfile


def run(emu, seconds, dt=0.001, t0=0.0):
    t = t0
    end = t0 + seconds
    while t <= end:
        emu.step(t)
        t += dt
    return t


def make(**kw):
    emu = FirmwareTimedSonarEmulator(**kw)
    emu.log_slots = True
    return emu


def front_completions(emu):
    return [t for s, _, t in emu.slot_log if s == 'front']


def test_no_echo_slot_is_timeout_plus_gap_on_the_10ms_control_grid():
    emu = make()
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, None)
    run(emu, 1.0)
    slots = emu.slot_log
    # trigger 0.000, timeout 25 ms -> noticed on the 10 ms tick at 0.030, +30 ms gap -> next trigger 0.060
    assert slots[0][1:] == pytest.approx((0.0, 0.030))
    assert slots[1][1] == pytest.approx(0.060)
    assert [s for s, _, _ in slots[:6]] == ["front", "left", "right", "front", "left", "right"]


def test_normal_pattern_front_every_three_slots_worst_case_180ms():
    emu = make()
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, None)
    run(emu, 2.0)
    f = front_completions(emu)
    gaps = [b - a for a, b in zip(f, f[1:])]
    assert gaps and all(g == pytest.approx(0.180) for g in gaps)


def test_front_priority_pattern_f_l_f_r_worst_case_120ms():
    emu = make()
    emu.set_front_priority(True)
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, None)
    run(emu, 2.0)
    assert [s for s, _, _ in emu.slot_log[:8]] == ["front", "left", "front", "right"] * 2
    f = front_completions(emu)
    gaps = [b - a for a, b in zip(f, f[1:])]
    # 2 x (25 ms timeout + 30 ms gap) = 110 ms ideal; the 100 Hz control tick makes every slot 60 ms -> 120 ms
    assert gaps and all(g == pytest.approx(0.120) for g in gaps)
    assert max(gaps) <= 0.121


def test_valid_echo_slot_duration_follows_round_trip_time():
    emu = make()
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5)       # 2*0.5/343 = 2.9 ms -> noticed at 0.010, next trigger 0.040
    run(emu, 0.3)
    assert emu.slot_log[0][1:] == pytest.approx((0.0, 0.010))
    assert emu.slot_log[1][1] == pytest.approx(0.040)


def test_front_priority_switch_takes_effect_at_next_slot_boundary():
    emu = make()
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5)
    run(emu, 0.3)
    n = len(emu.slot_log)
    emu.set_front_priority(True)
    run(emu, 0.6, t0=0.3)
    names = [s for s, _, _ in emu.slot_log[n:]]
    # once switched, every other slot is the front sensor
    assert all(names[i] == "front" for i in range(1, len(names), 2)) or all(names[i] == "front" for i in range(0, len(names), 2))
    n = len(emu.slot_log)
    emu.set_front_priority(False)
    run(emu, 0.9, t0=0.9)
    names = [s for s, _, _ in emu.slot_log[n:]]
    first_f = names.index("front", 1) if "front" in names[1:] else 0
    assert names[first_f:first_f + 3] == ["front", "left", "right"]


def test_late_step_catches_up_exactly():
    a, b = make(), make()
    for e in (a, b):
        for s in ("front", "left", "right"):
            e.update_raw_range(s, 0.8)
    run(a, 1.0, dt=0.001)
    b.step(0.0)
    b.step(1.0)
    assert a.slot_log == b.slot_log


def test_hal_median_of_three_lags_a_step_by_two_samples():
    emu = make()
    emu.set_front_priority(True)
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 1.0)
    run(emu, 0.6)
    assert emu.channels["front"].filtered_mm == 1000
    emu.update_raw_range("front", 0.3)
    seen = []
    t = 0.6
    for _ in range(600):
        emu.step(t)
        v = emu.channels["front"].filtered_mm
        if not seen or seen[-1] != v:
            seen.append(v)
        t += 0.001
    # the first new 300 sample is outvoted by two 1000s, the second one flips the median
    assert seen[0] == 1000 and 300 in seen
    emu2 = make(hal_median=False)
    for s in ("front", "left", "right"):
        emu2.update_raw_range(s, 1.0)
    run(emu2, 0.3)
    emu2.update_raw_range("front", 0.3)
    run(emu2, 0.3, t0=0.3)
    assert emu2.channels["front"].filtered_mm == 300


def test_invalid_sample_flags_invalid_keeps_value_and_does_not_bump_generation():
    inj = SonarFaultInjector(profiles={"front": SonarFaultProfile(), "left": SonarFaultProfile(), "right": SonarFaultProfile()})
    emu = make(fault_injector=inj)
    emu.set_front_priority(True)
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5)
    run(emu, 0.5)
    gen = emu.front_gen
    assert gen > 3 and emu.step(0.5)[0] == 500
    inj.profiles["front"].dropout_probability = 1.0
    run(emu, 0.5, t0=0.5)
    assert emu.step(1.0)[0] == -1                # SIM_HAL invalid marker
    assert emu.front_gen <= gen + 1               # at most the one sample already in flight
    g2 = emu.front_gen
    run(emu, 0.5, t0=1.0)
    assert emu.front_gen == g2                    # blind front never advances the generation
    inj.profiles["front"].dropout_probability = 0.0
    run(emu, 0.5, t0=1.5)
    assert emu.front_gen > g2 and emu.step(2.0)[0] == 500


def test_front_generation_advances_only_with_new_measurements_not_with_polling():
    emu = make()
    emu.set_front_priority(True)
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5)
    emu.step(0.0)
    gens = set()
    for k in range(1, 100):
        emu.step(k * 0.001)
        gens.add(emu.front_gen)
    # 100 ms of 1 kHz polling = at most ~3 front measurements, not 100 generations
    assert len(gens) <= 4


def test_noise_and_dropout_are_applied_per_ping():
    inj = SonarFaultInjector(profiles={"front": SonarFaultProfile(noise_sigma_m=0.02, dropout_probability=0.25),
                                       "left": SonarFaultProfile(), "right": SonarFaultProfile()}, seed=7)
    emu = make(fault_injector=inj, hal_median=False)
    emu.set_front_priority(True)
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5)
    vals, t = [], 0.0
    prev_gen = 0
    while t < 30.0:
        emu.step(t)
        if emu.front_gen != prev_gen:
            vals.append(emu.channels["front"].filtered_mm)
            prev_gen = emu.front_gen
        t += 0.002
    n_front_slots = len([1 for s, _, _ in emu.slot_log if s == "front"])
    assert 0.65 < len(vals) / n_front_slots < 0.85        # ~25% dropped
    assert abs(statistics.mean(vals) - 500) < 4 and 15 < statistics.pstdev(vals) < 25


def test_wire_format_legacy_and_extended():
    legacy = pack_sensor(400, 300, -1, 100, -50, 7400)
    assert len(legacy) == 20
    ext = pack_sensor(400, 300, -1, 100, -50, 7400, front_gen=0x01020304)
    assert len(ext) == 24 and ext[:20] == legacy and ext[20:] == bytes([4, 3, 2, 1])
    assert parse_motor(bytes([1, 0, 2, 0])) == (1, 2, None)
    assert parse_motor(bytes([1, 0, 2, 0, 1])) == (1, 2, True)
    assert parse_motor(bytes([1, 0, 2, 0, 0xFE])) == (1, 2, False)
    with pytest.raises(ValueError):
        parse_motor(b"\x00\x00")


def test_priority_tracker_modes():
    t = PriorityTracker("auto", hold_s=0.3)
    assert not t.priority(0.0)
    t.update(1.0, 100, 100, None)                        # legacy firmware, forward -> approximation
    assert t.priority(1.1) and not t.priority(1.5)
    t.update(2.0, 100, -100, None)                       # pivot turn is not forward
    assert not t.priority(2.1)
    t.update(3.0, 0, 0, True)                            # firmware flag wins once present
    assert t.priority(9.0)
    t.update(4.0, 120, 120, False)
    assert not t.priority(4.0)
    f = PriorityTracker("firmware")
    f.update(1.0, 100, 100, None)
    assert not f.priority(1.0)
    f.update(1.0, 0, 0, True)
    assert f.priority(1.0)
    assert not PriorityTracker("off").priority(0.0)
    with pytest.raises(ValueError):
        PriorityTracker("bogus")


def test_front_blackout_window_blinds_only_the_front_and_recovers():
    emu = make()
    emu.set_front_priority(True)
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5, now=0.0)
    run(emu, 0.5)
    assert emu.step(0.5)[0] == 500
    emu.blackout.start(0.5, 400.0)
    run(emu, 0.3, t0=0.5)
    assert emu.step(0.8)[0] == -1 and emu.step(0.8)[1] != -1      # side sonar unaffected
    gen = emu.front_gen
    run(emu, 0.45, t0=0.8)                                         # blackout over at 0.9, next valid front sample follows
    assert emu.front_gen > gen and emu.step(1.25)[0] == 500


def test_blackout_armed_on_step_triggers_at_the_appearance_instant_once():
    emu = make()
    emu.blackout.arm_on_step(400.0)
    emu.update_raw_range("front", 1.9, now=0.0)
    emu.update_raw_range("front", 1.88, now=0.025)                 # approaching a wall: small steps never trigger
    assert emu.blackout.triggered_at is None
    emu.update_raw_range("front", 0.19, now=0.050)                 # obstacle appears: >=100 mm drop
    assert emu.blackout.triggered_at == 0.050 and emu.blackout.active(0.2) and not emu.blackout.active(0.46)
    emu.update_raw_range("front", 0.05, now=0.5)                   # armed only once
    assert emu.blackout.triggered_at == 0.050


def test_blackout_step_counts_no_echo_as_far():
    emu = make()
    emu.blackout.arm_on_step(400.0)
    emu.update_raw_range("front", None, now=0.0)                   # nothing ahead (no start wall)
    emu.update_raw_range("front", 0.25, now=0.025)                 # obstacle appears out of nowhere
    assert emu.blackout.triggered_at == 0.025


def test_front_only_flag_fires_the_front_sensor_every_slot_and_beats_front_priority():
    emu = make()
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, None, now=0.0)       # worst case: every slot times out (60 ms)
    emu.set_front_priority(True)
    emu.set_front_only(True)
    run(emu, 1.0)
    assert {s for s, _, _ in emu.slot_log} == {"front"}               # no side sensor is ever fired
    gaps = [b[2] - a[2] for a, b in zip(emu.slot_log, emu.slot_log[1:])]
    assert gaps and all(g == pytest.approx(0.060) for g in gaps)      # front-to-front = one slot, 60 ms worst case
    emu.set_front_only(False)                                         # back to F L F R (priority still on)
    n = len(emu.slot_log); run(emu, 1.0, t0=1.0)
    assert {"left", "right"} <= {s for s, _, _ in emu.slot_log[n:]}


def test_front_only_with_valid_echo_runs_at_the_echo_pace_and_keeps_side_values():
    emu = make()
    for s in ("front", "left", "right"):
        emu.update_raw_range(s, 0.5, now=0.0)
    run(emu, 0.3)
    left_before = emu.channels["left"].gen
    emu.set_front_only(True)
    n = len(emu.slot_log); run(emu, 0.6, t0=0.3)
    new = emu.slot_log[n:]
    assert all(s == "front" for s, _, _ in new) and len(new) >= 14      # 40 ms slot with a 0.5 m echo
    assert emu.channels["left"].gen <= left_before + 1                  # sides are stale while front-only is on


def test_flags_byte_bit1_is_front_only_and_bit0_stays_priority():
    from echomaze_sim.sim_hal_wire import FLAG_FRONT_ONLY, PriorityTracker, motor_flags, parse_motor
    assert FLAG_FRONT_ONLY == 0x02
    assert motor_flags(bytes([1, 0, 2, 0])) is None and motor_flags(bytes([1, 0, 2, 0, 3])) == 3
    assert parse_motor(bytes([1, 0, 2, 0, 2])) == (1, 2, False)          # bit1 alone is not priority
    t = PriorityTracker('firmware')
    t.update(0, 0, 0, True); t.update_flags(0x01)
    assert t.priority(0) and not t.front_only
    t.update_flags(0x03)
    assert t.priority(0) and t.front_only                                # both set: front-only wins in the emulator
    t.update_flags(0x00)
    assert not t.front_only
    t.update_flags(None)                                                 # legacy 4-byte packet leaves the state alone
    assert not t.front_only
    off = PriorityTracker('off'); off.update_flags(0x02)
    assert not off.front_only
