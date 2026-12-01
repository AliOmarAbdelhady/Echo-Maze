"""Sonar near field: a surface inside the HC-SR04 dead zone is INVALID, never a through-wall echo (batch 6 RCA, RCA-batch6.md Q1)."""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from echomaze_sim.sonar_emulator import (
    FirmwareTimedSonarEmulator,
    SequentialSonarEmulator,
    SONAR_ORIGIN_INSET_M,
    nose_range_m,
)

SIM_DIR = Path(__file__).resolve().parents[1]
MODELS = [
    SIM_DIR / "models/echomaze_robot/model.sdf",
    SIM_DIR / "diagnostics/models/echomaze_robot/model.sdf",
    SIM_DIR / "diagnostics/models_explicit/echomaze_robot/model.sdf",
]
INF = float("inf")


def scan(*ranges):
    return list(ranges)


# ---- nose_range_m: the adapter's gz LaserScan reduction ---------------------------------------------------------------
def test_free_space_reading_is_distance_from_the_chassis_face():
    assert nose_range_m(scan(0.403, 0.410, 0.406), 0.001, 4.0) == pytest.approx(0.400)

def test_nose_range_is_exact_in_whole_millimetres_for_a_fake_feed():
    """A surface exactly 1000 mm from the chassis face is a raw 1.003 m from the origin: the emitted value must be 1000, not the
    truncated 999 of the float result 0.9999999999999999 (adapter_flag_checks.py pins raw_mm == 1000)."""
    for face_mm in (20, 45, 180, 365, 1000, 3990):
        raw = face_mm / 1000.0 + SONAR_ORIGIN_INSET_M
        assert int(nose_range_m(scan(raw), 0.001, 4.0) * 1000.0) == face_mm



def test_misses_and_nan_are_no_echo():
    assert nose_range_m(scan(INF, -INF, float("nan")), 0.001, 4.0) is None
    assert nose_range_m(scan(5.0), 0.001, 4.0) is None          # beyond max range
    assert nose_range_m([], 0.001, 4.0) is None


def test_wall_touching_the_nose_gives_non_positive_range():
    # gz origin is SONAR_ORIGIN_INSET_M behind the face: a wall in contact is at exactly the inset (+-3 mm gz noise)
    r = nose_range_m(scan(SONAR_ORIGIN_INSET_M + 0.002), 0.001, 4.0)
    assert r is not None and r <= 0.005


@pytest.mark.parametrize("nose_mm", [0, 3, 10, 19])
def test_firmware_timed_dead_zone_is_invalid_never_far(nose_mm):
    """Nose 0/3/10/19 mm from a wall, a far wall behind it: the front channel must be invalid (-1 on the wire)."""
    emu = FirmwareTimedSonarEmulator()
    raw = nose_range_m(scan(SONAR_ORIGIN_INSET_M + nose_mm / 1000.0), 0.001, 4.0)
    for sensor in ("front", "left", "right"):
        emu.update_raw_range(sensor, raw)
    t = 0.0
    while t < 1.0:
        front, _, _ = emu.step(t)
        t += 0.001
    assert front == -1


@pytest.mark.parametrize("nose_mm", [25, 45, 300])
def test_firmware_timed_valid_just_outside_the_dead_zone(nose_mm):
    emu = FirmwareTimedSonarEmulator()
    raw = nose_range_m(scan(SONAR_ORIGIN_INSET_M + nose_mm / 1000.0), 0.001, 4.0)
    emu.update_raw_range("front", raw)
    t = 0.0
    while t < 1.0:
        front, _, _ = emu.step(t)
        t += 0.001
    assert abs(front - nose_mm) <= 1


def test_firmware_timed_transition_from_close_to_dead_zone_never_reads_far():
    """The batch-6 signature: 47 mm, then contact. Every wire value after contact must be -1 or the last close value, never 728."""
    emu = FirmwareTimedSonarEmulator()
    seen = []
    t = 0.0
    for nose_mm in [47] * 800 + [0] * 1000:
        emu.update_raw_range("front", nose_range_m(scan(SONAR_ORIGIN_INSET_M + nose_mm / 1000.0), 0.001, 4.0))
        for sensor in ("left", "right"):
            emu.update_raw_range(sensor, 0.1)
        front, _, _ = emu.step(t)
        seen.append(front)
        t += 0.001
    assert max(seen[600:]) <= 50, 'a far (through-wall) value appeared after contact'
    assert seen[-1] == -1


@pytest.mark.parametrize("nose_mm", [0, 10, 19])
def test_legacy_sequential_emulator_dead_zone_is_invalid_not_clamped_valid(nose_mm):
    emu = SequentialSonarEmulator()
    for sensor in ("front", "left", "right"):
        emu.update_raw_range(sensor, nose_mm / 1000.0 if nose_mm else 0.0)
    out = (0, 0, 0)
    for k in range(10):
        out = emu.step(now=0.1 * (k + 1))
    assert out[0] == -1 and out[1] == -1 and out[2] == -1


def test_legacy_sequential_emulator_valid_at_the_minimum_range():
    emu = SequentialSonarEmulator()
    for sensor in ("front", "left", "right"):
        emu.update_raw_range(sensor, 0.021)
    out = (0, 0, 0)
    for k in range(10):
        out = emu.step(now=0.1 * (k + 1))
    assert out == (21, 21, 21)


# ---- the SDF must keep the near-clip, the inset and the self-hit mask consistent with the adapter ---------------------
@pytest.mark.parametrize("path", MODELS, ids=lambda p: p.parent.parent.parent.name + "/" + p.parent.parent.name)
def test_sdf_sonars_render_near_walls_and_do_not_see_the_chassis(path):
    model = ET.parse(path).getroot().find("model")
    sonars = {s.get("name"): s for s in model.iter("sensor") if s.get("type") == "gpu_lidar"}
    assert set(sonars) == {"front_sonar", "left_sonar", "right_sonar"}
    for name, s in sonars.items():
        ray = s.find("ray")
        assert float(ray.find("range/min").text) <= 0.001, f"{name}: gz near-clip must not clip a wall touching the nose"
        mask = int(ray.find("visibility_mask").text)
        assert mask & 2 == 0, f"{name}: mask must exclude the robot's own visuals (flag 2)"
    pose = [float(x) for x in sonars["front_sonar"].find("pose").text.split()]
    assert math.isclose(pose[0], 0.125 - SONAR_ORIGIN_INSET_M, abs_tol=1e-9)
    for name, sign in (("left_sonar", 1), ("right_sonar", -1)):
        pose = [float(x) for x in sonars[name].find("pose").text.split()]
        assert math.isclose(pose[1], sign * (0.075 - SONAR_ORIGIN_INSET_M), abs_tol=1e-9)
    robot_visuals = [v for link in model.findall("link") for v in link.findall("visual")]
    assert robot_visuals
    for v in robot_visuals:
        flags = int(v.find("visibility_flags").text)
        assert flags & int(ray.find("visibility_mask").text) == 0, "robot visuals must be invisible to the sonars"
        assert flags != 0
