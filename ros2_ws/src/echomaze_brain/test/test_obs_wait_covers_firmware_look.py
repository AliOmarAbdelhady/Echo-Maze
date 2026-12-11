"""The brain waits for CELL_OBS longer than the firmware's worst-case look.

Regression (real car, 2026-12-09): with a side open to far space the firmware samples OBS_MAX_SAMPLES x OBS_SAMPLE_MS
(2.16 s) before reporting; the brain waited 2.0 s, re-sent STOP (which restarts the look) and ended the scan
INCOMPLETE with "no fresh CELL_OBS after re-sensing".
"""
import os
import re

import pytest
import rclpy

from echomaze_brain.brain_node import EchoMazeBrainNode

LINK_MARGIN_S = 0.5       # Wi-Fi/TCP + ROS delivery after the look ends


def _repo_root() -> str:
    env = os.environ.get("ECHOMAZE_ROOT")
    if env:
        return env
    here = os.path.dirname(os.path.abspath(__file__))
    while here != os.path.dirname(here):
        if os.path.isfile(os.path.join(here, "firmware_esp32", "include", "robot_config.h")):
            return here
        here = os.path.dirname(here)
    pytest.skip("repository root with firmware_esp32/include/robot_config.h not found")


def _constant(src: str, name: str) -> int:
    m = re.search(rf"constexpr\s+\w+\s+{name}\s*=\s*(\d+)", src)
    assert m, name
    return int(m.group(1))


def test_obs_wait_covers_the_firmware_worst_case_look():
    with open(os.path.join(_repo_root(), "firmware_esp32", "include", "robot_config.h")) as fh:
        src = fh.read()
    worst_look_s = _constant(src, "OBS_MAX_SAMPLES") * _constant(src, "OBS_SAMPLE_MS") / 1000.0
    rclpy.init()
    try:
        node = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
        try:
            assert node.obs_wait_s >= worst_look_s + LINK_MARGIN_S, (node.obs_wait_s, worst_look_s)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
