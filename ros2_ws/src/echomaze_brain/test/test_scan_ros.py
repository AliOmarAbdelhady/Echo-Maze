"""Validate the Scan lifecycle through the brain's real ROS interfaces."""

from threading import Event
import time

from rclpy.action import CancelResponse

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import Direction, WallState
from echomaze_interfaces.action import ExecutePrimitive

from test_brain_node_modes import make  # noqa: F401 - isolated brain and fake action server


def _small_maze():
    maze = MazeMap(3, 3)
    for r in range(3):
        for c in range(3):
            for direction in Direction:
                maze.set_wall(r, c, direction, WallState.WALL)
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN)
    return maze


def test_scan_completes_and_a_to_b_uses_the_scanned_open_component(make):
    h = make(_small_maze(), 3, 3)
    assert h.call("SCAN").success
    state = h.wait_stage({"SCAN_COMPLETE", "SCAN_INCOMPLETE", "FAULT"}, timeout=30)
    assert state["stage"] == "SCAN_COMPLETE", state
    assert state["scan"]["coverage_pct"] == 100.0
    assert state["scan"]["reachable_cells"] == 2
    assert state["scan"]["unreachable_cells"] == 7

    same_map = h.brain.maze_map
    assert not h.call("A_TO_B", 2, 2).success
    target = (int(h.fake.true.r == 0), 0)
    assert h.call("A_TO_B", *target).success
    state = h.wait_stage({"ARRIVED", "FAULT"}, timeout=15)
    assert state["stage"] == "ARRIVED", state
    assert len(state["scan_path"]) == 2
    assert (h.fake.true.r, h.fake.true.c) == target
    assert h.brain.maze_map is same_map


def test_scan_stop_reaches_the_active_ros_action_and_resume_retains_map(make):
    h = make(_small_maze(), 3, 3)
    active = Event()
    cancelled = Event()
    execute = h.fake._exec

    def block_one_action(goal):
        if goal.request.primitive_type == 5 or cancelled.is_set():
            return execute(goal)
        active.set()
        deadline = time.monotonic() + 4
        while not goal.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.005)
        result = ExecutePrimitive.Result()
        result.request_id = goal.request.request_id
        if goal.is_cancel_requested:
            # The fake action has not dispatched a motor command.
            goal.canceled()
            cancelled.set()
        else:
            goal.abort()
        return result

    h.fake.server.register_cancel_callback(lambda _: CancelResponse.ACCEPT)
    h.fake.server.register_execute_callback(block_one_action)
    assert h.call("SCAN").success
    assert active.wait(8), "Scan never submitted a motion primitive"
    same_map = h.brain.maze_map
    assert not h.call("MANUAL").success
    requested_at = time.monotonic()
    assert h.call("SCAN_STOP").success
    assert cancelled.wait(max(0.0, 0.5 - (time.monotonic() - requested_at)))
    assert h.wait_stage({"SCAN_PAUSED", "FAULT"}, timeout=5)["stage"] == "SCAN_PAUSED"
    assert h.brain.maze_map is same_map
    assert h.brain._fw_state == "ARMED"

    assert h.call("SCAN").success
    final = h.wait_stage({"SCAN_COMPLETE", "SCAN_INCOMPLETE", "FAULT"}, timeout=30)
    assert final["stage"] == "SCAN_COMPLETE", final
    assert h.brain.maze_map is same_map


def test_new_scan_after_incomplete_discards_the_failed_runs_map(make):
    """A new Scan is a clean attempt; only explicit pause/resume retains accumulated evidence."""
    h = make(_small_maze(), 3, 3)
    old_map = MazeMap(3, 3, known_border=False)
    old_scan = ScanExplorer(old_map, (0, 0))
    old_scan.record_wall(0, 0, Direction.NORTH)
    with h.brain._lock:
        h.brain.maze_map = old_map
        h.brain.scan = old_scan
        h.brain.stage = "SCAN_INCOMPLETE"
        h.brain._running = False

    assert h.call("SCAN").success

    assert h.brain.scan is not old_scan
    assert h.brain.maze_map is not old_map
    assert h.brain.scan.map is h.brain.maze_map
    assert h.brain.maze_map.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN
    h.call("SCAN_STOP")


def _open_maze():
    maze = MazeMap(3, 3)   # border walls, every interior edge open
    for r in range(3):
        for c in range(3):
            for direction in Direction:
                dr, dc = direction.delta
                nr, nc = r + dr, c + dc
                inside = 0 <= nr < 3 and 0 <= nc < 3
                maze.set_wall(r, c, direction, WallState.OPEN if inside else WallState.WALL)
    return maze


def test_go_to_cell_after_an_unfinished_scan_explores_instead_of_refusing(make):
    """Owner report 2026-12-08: after a partial scan every go-to-cell answered 'Target unreachable through the
    confirmed scan openings'. An INCOMPLETE scan must not block a goal behind unscanned edges."""
    h = make(_open_maze(), 3, 3)
    moved = Event()
    execute = h.fake._exec

    def note_motion(goal):
        if goal.request.primitive_type != 5:
            moved.set()
        return execute(goal)

    h.fake.server.register_execute_callback(note_motion)
    assert h.call("SCAN").success
    assert moved.wait(8), "Scan never moved"
    assert h.call("SCAN_STOP").success
    assert h.wait_stage({"SCAN_PAUSED", "FAULT"}, timeout=8)["stage"] == "SCAN_PAUSED"
    assert h.brain.scan is not None and not h.brain.scan.complete
    here = (h.fake.true.r, h.fake.true.c)
    target = (2, 2) if here != (2, 2) else (0, 0)
    res = h.call("A_TO_B", *target)
    assert res.success, res.message
    state = h.wait_stage({"ARRIVED", "FAULT"}, timeout=30)
    assert state["stage"] == "ARRIVED", state
    assert (h.fake.true.r, h.fake.true.c) == target
