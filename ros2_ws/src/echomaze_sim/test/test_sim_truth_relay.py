"""test_sim_truth_relay.py - parser tests for the ground-truth relay (fixer #8, 2026-11-18).

The relay's parse_model_pose extracts the named model pose from gz Pose_V text
(the /world/<world>/dynamic_pose/info stream). It must:
- find the model among many poses and convert the quaternion to yaw;
- return None on a HALF-STREAMED block (a partial block must never flash a
  wrong pose);
- return None when the model is absent.
"""
import importlib.util
import math
from pathlib import Path

# Load the module from SOURCE: the ros2_ws install tree is a plain copy (not
# symlinked), so a fresh file is not importable from there until a rebuild.
_spec = importlib.util.spec_from_file_location(
    "sim_truth_relay_under_test",
    Path(__file__).resolve().parents[1] / "echomaze_sim" / "sim_truth_relay.py",
)
_relay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_relay)
parse_model_pose = _relay.parse_model_pose


def _pose(name, x, y, qz=0.0, qw=1.0):
    return (
        "pose {\n"
        f'  name: "{name}"\n'
        "  id: 58\n"
        "  position {\n"
        f"    x: {x}\n    y: {y}\n    z: 0.05\n"
        "  }\n"
        "  orientation {\n"
        f"    x: 0.0\n    y: 0.0\n    z: {qz}\n    w: {qw}\n"
        "  }\n"
        "}\n"
    )


def test_finds_model_among_many_and_converts_yaw():
    text = _pose("wall_segment_3", 1.4, 0.0) + _pose("echomaze_robot", 0.365, 0.73, 0.7071067811865476, 0.7071067811865476)
    got = parse_model_pose(text, "echomaze_robot")
    assert got is not None
    assert abs(got["x"] - 0.365) < 1e-9 and abs(got["y"] - 0.73) < 1e-9
    assert abs(got["yaw"] - math.pi / 2) < 1e-6


def test_half_streamed_block_is_none_not_a_wrong_pose():
    # The stream delivers line by line: a block with position received but
    # orientation still missing must NOT publish (yaw would default to 0).
    partial = _pose("echomaze_robot", 0.365, 0.73).rsplit("orientation", 1)[0]
    assert parse_model_pose(partial, "echomaze_robot") is None


def test_absent_model_is_none():
    assert parse_model_pose(_pose("wall_segment_3", 1.4, 0.0), "echomaze_robot") is None
