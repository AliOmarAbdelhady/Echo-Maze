"""An error inside a navigation tick must never leave the brain silently dead.

Regression (real car, 2026-12-09): an ESCAPE drove out of the 4x4 grid to (0,-1); the next FWD's travel-mismatch
check looked up the wall behind its start cell (0,-1), MazeMap raised IndexError, and the exception killed the
autonomy thread. The stage stayed ESCAPING and every later Start (SCAN) was accepted but never executed.
"""
import time

import pytest
import rclpy
from std_msgs.msg import String

from echomaze_brain.brain_node import EchoMazeBrainNode
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.types import Direction, Pose


@pytest.fixture
def brain():
    rclpy.init()
    node = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    for state in ("DISARMED", "ARMED"):
        node._on_robot_state(String(data=state))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_a_travel_mismatch_outside_the_grid_after_an_escape_exit_does_not_raise(brain, monkeypatch):
    maze = MazeMap(4, 4, known_border=False)
    nav = Navigator(maze, NavMode.ESCAPE, Pose(0, 0, Direction.WEST))
    nav.tracker.pose = Pose(0, -2, Direction.WEST)                 # two FWDs west of (0,0): outside the grid
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: [618.0, 618.0, 617.0])
    pre = [656.0, 656.0, 657.0]                                    # the real log: travelled 38 mm, MISMATCH k=0
    result = brain._verify_after_fwd(nav, pre, 1)
    assert result in (True, False)


def test_an_error_in_a_navigation_tick_ends_the_run_as_a_visible_fault(brain, monkeypatch):
    maze = MazeMap(4, 4)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(0, 0, Direction.NORTH), goal_cells=[(3, 3)])
    calls = []

    def boom():
        calls.append(1)
        raise IndexError("Cell (0, -1) out of bounds (4x4)")
    monkeypatch.setattr(brain, "_navigation_tick", boom)
    with brain._lock:
        brain.navigator, brain.maze_map = nav, maze
        brain.stage, brain._running = "NAVIGATING", True

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and brain.stage == "NAVIGATING":
        time.sleep(0.05)

    assert calls, "the autonomy thread never ran the tick"
    assert brain.stage == "FAULT"
    assert brain.fault_reason == EchoMazeBrainNode.AUTONOMY_ERROR_REASON
    assert nav.status == NavStatus.FAULT and "IndexError" in nav.fault_detail
    assert brain._running is False
    assert brain.worker_thread.is_alive(), "the autonomy thread must survive so the next Start works"
