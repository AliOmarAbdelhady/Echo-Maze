"""Validate the Scan lifecycle through the brain's real ROS interfaces."""

from threading import Event
import time

from rclpy.action import CancelResponse

from echomaze_brain.core.maze_map import MazeMap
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
