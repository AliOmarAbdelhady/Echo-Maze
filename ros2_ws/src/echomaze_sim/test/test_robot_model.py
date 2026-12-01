#!/usr/bin/env python3
"""Unit tests verifying robot simulation model adheres to hardware specs."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path


SDF_PATH = Path(__file__).resolve().parents[1] / "models/echomaze_robot/model.sdf"
XACRO_PATH = Path(__file__).resolve().parents[1] / "urdf/echomaze_robot.urdf.xacro"


def test_sdf_chassis_dimensions_and_mass():
    """Verify chassis box size (0.25m x 0.15m x 0.06m) and mass (0.85kg)."""
    assert SDF_PATH.exists()
    root = ET.parse(SDF_PATH).getroot()
    model = root.find("model")
    assert model is not None

    base_link = model.find("./link[@name='base_link']")
    assert base_link is not None

    # Mass
    mass_elem = base_link.find("./inertial/mass")
    assert mass_elem is not None
    mass = float(mass_elem.text)
    assert 0.80 <= mass <= 1.0

    # Collision Box Size
    box_elem = base_link.find("./collision[@name='chassis_collision']/geometry/box/size")
    assert box_elem is not None
    dims = [float(x) for x in box_elem.text.split()]
    length, width, height = dims
    assert math.isclose(length, 0.25, abs_tol=0.01)  # 25cm length
    assert math.isclose(width, 0.15, abs_tol=0.01)   # 15cm width
    assert math.isclose(height, 0.06, abs_tol=0.01)  # 6cm height


def test_sdf_wheel_dimensions_and_joints():
    """Verify 4 TT wheels with 65mm diameter (radius 0.0325m) and revolute joints."""
    root = ET.parse(SDF_PATH).getroot()
    model = root.find("model")

    expected_wheels = [
        "left_front_wheel",
        "left_rear_wheel",
        "right_front_wheel",
        "right_rear_wheel",
    ]

    for wheel_name in expected_wheels:
        link = model.find(f"./link[@name='{wheel_name}']")
        assert link is not None, f"Missing wheel link: {wheel_name}"

        # Cylinder geometry
        cyl = link.find("./collision/geometry/cylinder")
        assert cyl is not None
        radius = float(cyl.find("radius").text)
        assert math.isclose(radius, 0.0325, abs_tol=0.001)  # 65mm diameter / 2

        # Joint
        joint_name = f"{wheel_name}_joint"
        joint = model.find(f"./joint[@name='{joint_name}']")
        assert joint is not None, f"Missing joint: {joint_name}"
        assert joint.get("type") == "revolute"


def test_sdf_sonar_sensors_mount_poses():
    """Verify 3 HC-SR04 ultrasonic sensors at 8-10cm elevation and correct angles per MAZE.md."""
    root = ET.parse(SDF_PATH).getroot()
    base_link = root.find("./model/link[@name='base_link']")

    # Front Sonar: 0 deg yaw, z+0.04m (0.09m above floor)
    front = base_link.find("./sensor[@name='front_sonar']")
    assert front is not None
    f_pose = [float(x) for x in front.find("pose").text.split()]
    assert math.isclose(f_pose[0], 0.125, abs_tol=0.01)   # front edge
    assert math.isclose(f_pose[1], 0.0, abs_tol=0.01)
    assert math.isclose(f_pose[2], 0.04, abs_tol=0.01)    # 0.05 + 0.04 = 0.09m elevation
    assert math.isclose(f_pose[5], 0.0, abs_tol=0.01)     # 0 deg yaw

    # Left Sonar: +90 deg yaw (+1.5708 rad)
    left = base_link.find("./sensor[@name='left_sonar']")
    assert left is not None
    l_pose = [float(x) for x in left.find("pose").text.split()]
    assert math.isclose(l_pose[0], 0.0, abs_tol=0.01)
    assert math.isclose(l_pose[1], 0.075, abs_tol=0.01)   # left flank
    assert math.isclose(l_pose[2], 0.04, abs_tol=0.01)    # 0.09m elevation
    assert math.isclose(l_pose[5], 1.570796, abs_tol=0.05) # +90 deg

    # Right Sonar: -90 deg yaw (-1.5708 rad)
    right = base_link.find("./sensor[@name='right_sonar']")
    assert right is not None
    r_pose = [float(x) for x in right.find("pose").text.split()]
    assert math.isclose(r_pose[0], 0.0, abs_tol=0.01)
    assert math.isclose(r_pose[1], -0.075, abs_tol=0.01)  # right flank
    assert math.isclose(r_pose[2], 0.04, abs_tol=0.01)    # 0.09m elevation
    assert math.isclose(r_pose[5], -1.570796, abs_tol=0.05) # -90 deg

    # Check range and noise properties for all 3 sonars
    for s in (front, left, right):
        r_min = float(s.find("./ray/range/min").text)
        r_max = float(s.find("./ray/range/max").text)
        # The HC-SR04 2 cm minimum range is modelled by the emulator (invalid below it); the gz near-clip must be ~0 so a wall
        # in the dead zone is rendered instead of clipped away (batch 6 through-wall echo). See test_sonar_near_field.py.
        assert r_min <= 0.001
        assert math.isclose(r_max, 4.0, abs_tol=0.1)     # 4m

        noise_std = float(s.find("./ray/noise/stddev").text)
        assert math.isclose(noise_std, 0.003, abs_tol=0.001)  # 3mm noise


def test_sdf_imu_sensor():
    """Verify MPU-6050 IMU sensor configuration."""
    root = ET.parse(SDF_PATH).getroot()
    imu = root.find("./model/link[@name='base_link']/sensor[@name='imu_sensor']")
    assert imu is not None
    assert imu.get("type") == "imu"
    rate = float(imu.find("update_rate").text)
    assert rate >= 50.0  # At least 50 Hz


def test_sdf_diff_drive_plugin():
    """Verify skid-steer 4WD DiffDrive plugin is configured."""
    root = ET.parse(SDF_PATH).getroot()
    plugin = root.find("./model/plugin[@name='gz::sim::systems::DiffDrive']")
    assert plugin is not None
    assert plugin.find("topic").text == "/cmd_vel"
    wheel_sep = float(plugin.find("wheel_separation").text)
    assert math.isclose(wheel_sep, 0.15, abs_tol=0.01)
    wheel_rad = float(plugin.find("wheel_radius").text)
    assert math.isclose(wheel_rad, 0.0325, abs_tol=0.001)


def test_xacro_valid_xml():
    """Verify urdf.xacro file is well-formed XML and declares proper properties."""
    assert XACRO_PATH.exists()
    root = ET.parse(XACRO_PATH).getroot()
    assert root.tag == "robot"

    # Verify chassis properties
    props = {elem.get("name"): float(elem.get("value")) for elem in root.findall("xacro:property", {"xacro": "http://www.ros.org/wiki/xacro"})}
    assert props.get("chassis_length") == 0.25
    assert props.get("chassis_width") == 0.15
    assert props.get("wheel_radius") == 0.0325
