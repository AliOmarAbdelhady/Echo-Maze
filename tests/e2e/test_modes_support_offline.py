"""Docker-free checks of the mode-scenario helpers (pose parser, geometry, exit maths)."""
from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

from modes_support import (at_cell, cell_of, exit_arg, outside_through_exit, parse_dynamic_pose)
from pose_divergence_trace import compare_poses, infer_primitive

ROOT = Path(__file__).resolve().parents[2]

POSE_V = '''pose {
  name: "ground_plane"
  position { }
  orientation { w: 1 }
}
pose {
  name: "echomaze_robot"
  id: 12
  position {
    x: 0.73
    y: 1.095
    z: 0.05
  }
  orientation {
    z: 0.7071068
    w: 0.7071068
  }
}
'''


def _maze(tmp_path, exit_spec="3,3,N", size=4, seed=11):
    out = tmp_path / "m.json"
    subprocess.run([sys.executable, "-I", str(ROOT / "tools/gen_maze_world.py"), "--rows", str(size),
                    "--cols", str(size), "--seed", str(seed), "--exit", exit_spec,
                    "--out-sdf", str(tmp_path / "m.sdf"), "--out-json", str(out)],
                   check=True, capture_output=True)
    return json.loads(out.read_text())


def test_parse_pose_picks_named_model_and_yaw():
    pose = parse_dynamic_pose(POSE_V)
    assert pose and math.isclose(pose["x"], 0.73) and math.isclose(pose["y"], 1.095)
    assert math.isclose(pose["yaw"], math.pi / 2, abs_tol=1e-3)
    assert parse_dynamic_pose("pose { name: \"other\" }") is None


def test_exit_arg_never_the_start_cell():
    assert exit_arg(4, 1) == "3,3,N" and exit_arg(8, 1) == "7,7,N"


def test_exit_geometry_from_generated_maze(tmp_path):
    maze = _maze(tmp_path)
    assert maze["metadata"]["exit"] == [3, 3, "N"]
    p = maze["metadata"]["cell_pitch"]
    inside = {"x": 3 * p, "y": 3 * p, "yaw": 1.57}
    outside = {"x": 3 * p, "y": 3 * p + p / 2 + 0.15, "yaw": 1.57}
    beside = {"x": 3 * p + 0.5, "y": 3 * p + p / 2 + 0.15, "yaw": 1.57}
    assert not outside_through_exit(maze, inside)
    assert outside_through_exit(maze, outside)
    assert not outside_through_exit(maze, beside)          # outside, but not through the gap
    assert cell_of(maze, 3 * p, 2 * p) == (2, 3)
    assert at_cell(maze, inside, 3, 3) and not at_cell(maze, inside, 0, 0)


def test_divergence_tracer_infers_each_navigation_primitive():
    assert infer_primitive((1, 1, 0), (2, 1, 0)) == "FWD_CELL(1)"
    assert infer_primitive((2, 1, 0), (2, 1, 1)) == "TURN_R90"
    assert infer_primitive((2, 1, 1), (2, 1, 3)) == "TURN_180"


def test_divergence_tracer_flags_cell_or_heading_mismatch():
    belief = {"row": 2, "col": 1, "heading": 0}
    assert compare_poses(belief, {"x": 0.365, "y": 0.73, "yaw": 1.57}, 0.365)["diverged"] is False
    assert compare_poses(belief, {"x": 0.73, "y": 0.73, "yaw": 1.57}, 0.365)["diverged"] is True
    assert compare_poses(belief, {"x": 0.365, "y": 0.73, "yaw": 0.0}, 0.365)["heading_error_deg"] == 90
