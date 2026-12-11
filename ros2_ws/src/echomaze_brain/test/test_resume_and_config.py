"""Owner setup and continuity (2026-12-09): the maze is configured from the UI, the position is saved continuously,
and a run interrupted by a link loss continues by itself (auto_resume) from the saved position."""
import json
import os

import pytest

from echomaze_brain.core.geometry import MazeGeometry
from echomaze_brain.core.state_store import load_state, save_state
from echomaze_brain.core.types import Direction, Pose


# ---------- pure parts ----------

def test_state_store_round_trip_and_atomic_replace(tmp_path):
    path = str(tmp_path / "state" / "brain_state.json")
    save_state(path, {"pose": {"r": 2, "c": 3, "h": 2}})
    save_state(path, {"pose": {"r": 1, "c": 3, "h": 0}})
    assert load_state(path)["pose"] == {"r": 1, "c": 3, "h": 0}
    assert [f for f in os.listdir(os.path.dirname(path)) if f.endswith(".tmp")] == []   # no temp file left behind


def test_state_store_treats_garbage_as_nothing_saved(tmp_path):
    path = tmp_path / "s.json"
    path.write_text("{not json")
    assert load_state(str(path)) is None
    path.write_text(json.dumps({"schema": 999}))
    assert load_state(str(path)) is None
    assert load_state(str(tmp_path / "missing.json")) is None


def test_geometry_reference_maze_is_unchanged_and_other_sizes_shift_or_scale():
    ref = MazeGeometry(4, 4)
    assert ref.pitch_mm == 365.0 and ref.near(61.0) == 61.0 and ref.span(400.0) == 400.0
    big = MazeGeometry(4, 4, inner_mm=450.0, wall_mm=15.0)
    assert big.near(100.0) == 150.0                    # the side gap grows by half the extra width
    assert big.span(365.0) == pytest.approx(465.0)


@pytest.mark.parametrize("g, ok", [
    (MazeGeometry(4, 4, 350.0, 15.0), True),
    (MazeGeometry(6, 6, 300.0, 10.0), True),
    (MazeGeometry(4, 4, 290.0, 15.0), False),          # the car cannot pivot (needs 292 mm)
    (MazeGeometry(4, 4, 700.0, 15.0), False),
    (MazeGeometry(1, 4, 350.0, 15.0), False),
    (MazeGeometry(4, 4, 350.0, 0.0), False),
])
def test_geometry_limits(g, ok):
    assert (g.validate() == "") is ok


# ---------- node ----------

@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield
    rclpy.shutdown()


def _brain(tmp_path, **params):
    from rclpy.parameter import Parameter
    from echomaze_brain.brain_node import EchoMazeBrainNode
    overrides = [Parameter("state_file", value=str(tmp_path / "brain_state.json"))]
    overrides += [Parameter(k, value=v) for k, v in params.items()]
    return EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0, parameter_overrides=overrides)


def _states(brain, *states):
    from std_msgs.msg import String
    for st in states:
        brain._on_robot_state(String(data=st))


def test_configure_rebuilds_map_and_distance_rules_and_saves(ros, tmp_path):
    from echomaze_interfaces.srv import ConfigureMaze
    brain = _brain(tmp_path)
    try:
        ref_band = brain.band_params.nominal_mm
        req = ConfigureMaze.Request(rows=6, cols=5, inner_mm=450.0, wall_mm=15.0)
        res = brain._handle_configure(req, ConfigureMaze.Response())
        assert res.success, res.message
        assert (brain.height, brain.width) == (6, 5) and brain.maze_map.height == 6 and brain.maze_map.width == 5
        assert brain.cell_pitch == pytest.approx(0.465)
        assert brain.travel_params.pitch_mm == pytest.approx(465.0)
        assert brain.band_params.nominal_mm == pytest.approx(ref_band + 50.0)
        brain._save_state_now()
        saved = load_state(str(tmp_path / "brain_state.json"))
        assert saved["geometry"]["rows"] == 6 and saved["geometry"]["inner_mm"] == 450.0
        bad = brain._handle_configure(ConfigureMaze.Request(rows=4, cols=4, inner_mm=200.0, wall_mm=15.0),
                                      ConfigureMaze.Response())
        assert not bad.success and "300" in bad.message and brain.height == 6
    finally:
        brain.destroy_node()


def test_configure_is_refused_during_a_run(ros, tmp_path):
    from echomaze_interfaces.srv import ConfigureMaze
    brain = _brain(tmp_path)
    try:
        brain._running = True
        res = brain._handle_configure(ConfigureMaze.Request(rows=5, cols=5, inner_mm=350.0, wall_mm=15.0),
                                      ConfigureMaze.Response())
        assert not res.success and brain.height == 4
    finally:
        brain._running = False
        brain.destroy_node()


def test_a_restarted_brain_restores_the_saved_maze_and_position(ros, tmp_path):
    save_state(str(tmp_path / "brain_state.json"), {
        "geometry": MazeGeometry(5, 3, 380.0, 15.0).to_dict(),
        "pose": {"r": 2, "c": 1, "h": int(Direction.WEST)}, "arm_ref": int(Direction.SOUTH), "mission": None})
    brain = _brain(tmp_path)
    try:
        assert (brain.height, brain.width) == (5, 3)
        assert brain.cell_pitch == pytest.approx(0.395)
        assert brain._belief_pose == Pose(2, 1, Direction.WEST)
        assert brain.arm_heading_reference == Direction.SOUTH
    finally:
        brain.destroy_node()


def test_restored_brain_then_car_boot_arm_takes_the_saved_facing_not_the_old_frame(ros, tmp_path):
    """Regression: brain restarted, car seen DISARMED (rebooted) and armed again by the bridge. That fresh ARM makes
    the car's present facing k=0, so the reference is the saved facing (WEST), not the saved arm_ref (SOUTH)."""
    save_state(str(tmp_path / "brain_state.json"), {
        "geometry": MazeGeometry(4, 4).to_dict(),
        "pose": {"r": 2, "c": 1, "h": int(Direction.WEST)}, "arm_ref": int(Direction.SOUTH), "mission": None})
    brain = _brain(tmp_path)
    try:
        _states(brain, "DISARMED", "ARMED")
        assert brain._heading_frame_valid, brain._heading_frame_error
        assert brain.arm_heading_reference == Direction.WEST
    finally:
        brain.destroy_node()


def test_restored_brain_with_car_still_armed_keeps_the_saved_frame(ros, tmp_path):
    save_state(str(tmp_path / "brain_state.json"), {
        "geometry": MazeGeometry(4, 4).to_dict(),
        "pose": {"r": 2, "c": 1, "h": int(Direction.WEST)}, "arm_ref": int(Direction.SOUTH), "mission": None})
    brain = _brain(tmp_path)
    try:
        _states(brain, "ARMED")                          # the car never rebooted: its frame is the saved one
        assert brain._heading_frame_valid and brain.arm_heading_reference == Direction.SOUTH
    finally:
        brain.destroy_node()


def test_a_fresh_re_arm_keeps_the_saved_facing_instead_of_faulting(ros, tmp_path):
    """Before: a second DISARMED->ARM invalidated the heading frame ('place the robot again')."""
    brain = _brain(tmp_path, auto_resume=True)
    try:
        _states(brain, "DISARMED", "ARMED")
        brain._belief_pose = Pose(1, 2, Direction.EAST)
        _states(brain, "DISARMED", "ARMED")              # car rebooted / re-armed by Start
        assert brain._heading_frame_valid, brain._heading_frame_error
        assert brain.arm_heading_reference == Direction.EAST
    finally:
        brain.destroy_node()


def test_a_link_loss_pauses_the_run_and_it_continues_by_itself_when_the_car_is_back(ros, tmp_path, monkeypatch):
    import time
    from echomaze_brain.core.navigator import NavStatus
    brain = _brain(tmp_path, auto_resume=True, auto_resume_arm_retry_s=0.0)
    try:
        _states(brain, "DISARMED", "ARMED")
        with brain._lock:
            brain._start_navigation("A_TO_B", [(3, 3)])
            assert brain._running
            nav = brain.navigator
            nav.status, nav.fault_reason = NavStatus.FAULT, "link lost"
            brain._finish_navigation(nav)
        assert brain.stage == "RECONNECTING" and brain._resume_request == ("A_TO_B", [[3, 3]])
        saved = load_state(str(tmp_path / "brain_state.json")) if brain._save_state_now() is None else None
        assert saved["mission"] == {"mode": "A_TO_B", "goals": [[3, 3]]}
        # the car comes back after a reboot: DISARMED -> the brain arms it
        armed = []
        monkeypatch.setattr(brain.arm_client, "service_is_ready", lambda: True)
        monkeypatch.setattr(brain.arm_client, "call_async", lambda req: armed.append(req))
        _states(brain, "DISARMED")
        brain._robot_state_topic_t = time.monotonic()
        brain._state_tick()
        assert armed, "the brain must arm the car by itself"
        _states(brain, "ARMED")
        brain._robot_state_topic_t = time.monotonic()
        brain._state_tick()
        assert brain._running and brain.stage == "NAVIGATING" and brain.resumes == 1
        assert brain._resume_request is None
    finally:
        with brain._lock:
            brain._running = False
        brain.destroy_node()


def test_e_stop_never_resumes(ros, tmp_path):
    import time
    brain = _brain(tmp_path, auto_resume=True)
    try:
        brain._resume_request = ("SCAN", [])
        _states(brain, "DISARMED", "ARMED", "FAULT_ESTOP")
        brain._robot_state_topic_t = time.monotonic()
        brain._state_tick()
        assert brain._resume_request is None and brain.stage == "FAULT" and not brain._running
    finally:
        brain.destroy_node()
