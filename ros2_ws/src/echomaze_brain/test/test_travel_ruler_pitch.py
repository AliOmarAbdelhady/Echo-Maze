"""Travel-ruler pitch must follow the maze metadata (audit H3, 2026-11-18; R6, 2026-11-20).

brain_node.py originally built TravelCheckParams from the `cell_size_m` parameter
(default 0.35 m) while every navigator distance uses the metadata cell_pitch
(0.365 m in the standard world) - a 15 mm/cell (4.1 %) ruler error on every
partial-travel band decision.

R6 (design decision, 2026-11-20 replay RCA): `cell_pitch_m` (0.365, centre-to-centre)
and `cell_inner_m` (0.35, free interior) are SEPARATE parameters; every pitch use reads the
pitch; metadata fallback is cell_pitch -> cell_size + wall_thickness -> else the brain
refuses SCAN. The two original tests pinned the old conflated behaviour and were updated
under that decision:
  * `node.cell_size == 0.4` (metadata cell_pitch written into the INNER size) -> now pins
    cell_pitch == 0.4 and cell_inner == the metadata cell_size.
  * no-metadata default pitch 350 mm -> now 365 mm (the cell_pitch_m parameter default).
"""
import json

import pytest
import rclpy

from echomaze_brain.brain_node import EchoMazeBrainNode


@pytest.fixture()
def metadata_file(tmp_path):
    maze = {
        "metadata": {
            "rows": 5, "cols": 7, "cell_size": 0.35, "wall_thickness": 0.015,
            "cell_pitch": 0.4, "seed": 1, "loop_fraction": 0.0,
            "start_cell": [0, 0], "goal_cells": [[2, 3]],
            "start_heading": "E",   # generator writes the readable form
        },
        "cells": [],
    }
    p = tmp_path / "maze_meta.json"
    p.write_text(json.dumps(maze))
    return str(p)


def test_travel_ruler_pitch_follows_metadata_cell_pitch(metadata_file):
    rclpy.init()
    try:
        node = EchoMazeBrainNode(start_heading=0, maze_metadata=metadata_file)
        # R6: cell_pitch carries the metadata pitch; cell_inner stays the metadata cell_size.
        assert node.cell_pitch == pytest.approx(0.4)
        assert node.cell_inner == pytest.approx(0.35)
        assert node.travel_params.pitch_mm == pytest.approx(400.0), (
            "travel ruler must use the metadata cell_pitch (0.4 m here), "
            "not the 0.35 m cell_inner_m parameter default"
        )
        assert node.band_params.pitch_mm == pytest.approx(400.0)
        # generator form "N"/"E"/"S"/"W" must parse to the brain's 0..3
        assert node.start_pose.heading.value == 1
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_travel_ruler_pitch_falls_back_to_parameter_without_metadata():
    rclpy.init()
    try:
        node = EchoMazeBrainNode(start_heading=0)
        # no metadata: the cell_pitch_m parameter default (0.365, R6) is the ruler.
        assert node.travel_params.pitch_mm == pytest.approx(365.0)
        assert node.cell_inner == pytest.approx(0.35)
        node.destroy_node()
    finally:
        rclpy.shutdown()


# --------------------------------------------------------------------------- R6 (2026-11-20)
def test_metadata_without_cell_pitch_derives_it_from_size_plus_wall(tmp_path):
    maze = {
        "metadata": {
            "rows": 4, "cols": 4, "cell_size": 0.35, "wall_thickness": 0.015,
            "seed": 2, "loop_fraction": 0.0, "start_cell": [1, 1], "goal_cells": [[1, 1]],
            "start_heading": "N",
        },
        "cells": [],
    }
    p = tmp_path / "maze_no_pitch.json"
    p.write_text(json.dumps(maze))
    rclpy.init()
    try:
        node = EchoMazeBrainNode(start_heading=0, maze_metadata=str(p))
        assert node.cell_pitch == pytest.approx(0.365), "cell_size 0.35 + wall 0.015"
        assert node.travel_params.pitch_mm == pytest.approx(365.0)
        assert node._pitch_error == ""
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_metadata_without_any_pitch_source_refuses_scan(tmp_path):
    maze = {
        "metadata": {
            "rows": 4, "cols": 4,
            "seed": 3, "loop_fraction": 0.0, "start_cell": [1, 1], "goal_cells": [[1, 1]],
            "start_heading": "N",
        },
        "cells": [],
    }
    p = tmp_path / "maze_no_geometry.json"
    p.write_text(json.dumps(maze))
    rclpy.init()
    try:
        node = EchoMazeBrainNode(start_heading=0, maze_metadata=str(p))
        assert node._pitch_error, "neither cell_pitch nor cell_size+wall_thickness"
        node._fw_state = "ARMED"   # F2: without ARM the state gate fires first and masks the pitch refusal
        with node._lock:  # caller of _start_navigation holds the lock
            with pytest.raises(ValueError, match="cannot start autonomous navigation"):
                node._start_navigation("SCAN", None)
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_launch_file_pins_the_car_pitch():
    """brain_car.launch.py (R6) must start brain_node with cell_pitch_m=0.365 / cell_inner_m=0.35."""
    import os
    launch_py = os.path.join(os.path.dirname(__file__), "..", "launch", "brain_car.launch.py")
    assert os.path.isfile(launch_py), "launch/brain_car.launch.py must exist"
    src = open(launch_py, encoding="utf-8").read()
    assert '"cell_pitch_m"' in src and "0.365" in src
    assert '"cell_inner_m"' in src and "0.35" in src
    assert 'executable="brain_node"' in src


def test_metadata_pitch_equal_to_inner_is_refused(tmp_path):
    """A pitch that does not exceed the inner size (no wall thickness) cannot be a pitch."""
    maze = {
        "metadata": {
            "rows": 4, "cols": 4, "cell_size": 0.35, "wall_thickness": 0.0,
            "cell_pitch": 0.35, "seed": 4, "loop_fraction": 0.0,
            "start_cell": [1, 1], "goal_cells": [[1, 1]], "start_heading": "N",
        },
        "cells": [],
    }
    p = tmp_path / "maze_flat_pitch.json"
    p.write_text(json.dumps(maze))
    rclpy.init()
    try:
        node = EchoMazeBrainNode(start_heading=0, maze_metadata=str(p))
        assert node._pitch_error, "pitch == inner means the wall thickness is missing"
        node._fw_state = "ARMED"   # F3: same as above - reach the pitch gate, not the ARM gate
        with node._lock:
            with pytest.raises(ValueError, match="cannot start autonomous navigation"):
                node._start_navigation("SCAN", None)
        node.destroy_node()
    finally:
        rclpy.shutdown()

