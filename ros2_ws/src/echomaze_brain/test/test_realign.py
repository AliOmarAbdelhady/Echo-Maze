"""/brain/realign: place the robot in the brain's frame, accepted ONLY while DISARMED."""
import json
import time

import rclpy
from std_msgs.msg import String

from echomaze_interfaces.srv import Realign, SetAutonomy
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.types import Direction, WallState

from test_brain_node_modes import make  # noqa: F401  (fixture)


def realign(h, row, col, heading):
    req = Realign.Request()
    req.start_row, req.start_col, req.start_heading = row, col, heading
    return h.brain._handle_realign(req, Realign.Response())


def feed(h, *states):
    for st in states:
        h.brain._on_robot_state(String(data=st))


def test_refused_while_armed_and_changes_nothing(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)            # harness leaves the robot ARMED
    before = (h.brain._belief_pose, h.brain.arm_heading_reference, h.brain.stage)
    r = realign(h, 2, 1, 2)
    assert r.success is False and "DISARM first" in r.message and "ARMED" in r.message
    assert (h.brain._belief_pose, h.brain.arm_heading_reference, h.brain.stage) == before
    assert h.brain.realign_count == 0


def test_refused_while_robot_state_unknown(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4, initial_states=())
    r = realign(h, 0, 0, 0)
    assert r.success is False and "unknown" in r.message


def test_refused_on_bad_heading_or_cell_even_when_disarmed(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4, initial_states=("DISARMED",))
    assert "start_heading" in realign(h, 0, 0, 4).message
    assert "outside" in realign(h, 9, 0, 0).message and "outside" in realign(h, 0, -1, 0).message
    assert h.brain.realign_count == 0 and h.brain._belief_pose.r == 0


def test_accepted_while_disarmed_resets_pose_frame_and_fault(make):
    h = make(generate_perfect_maze(4, 4, seed=32), 4, 4, initial_states=("DISARMED",))
    h.brain.fault_reason, h.brain.stage = "old fault", "FAULT"
    r = realign(h, 2, 1, int(Direction.SOUTH))
    assert r.success is True and "facing S" in r.message
    b = h.brain
    assert (b._belief_pose.r, b._belief_pose.c, b._belief_pose.heading) == (2, 1, Direction.SOUTH)
    assert b.arm_heading_reference == Direction.SOUTH and b.stage == "IDLE" and b.fault_reason == ""
    assert b.realign_count == 1 and b._heading_frame_valid is True


def test_realign_keeps_learned_map_walls(make):
    gt = generate_perfect_maze(4, 4, seed=33)
    h = make(gt, 4, 4, initial_states=("DISARMED",))
    h.brain.maze_map.set_wall(1, 1, Direction.NORTH, WallState.WALL)
    assert realign(h, 3, 3, 0).success
    assert h.brain.maze_map.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL


def test_fresh_arm_cycle_is_valid_again_after_realign(make):
    """The S10 failure: DISARM->ARM cycles invalidated the frame; realign before each ARM keeps it valid."""
    h = make(generate_perfect_maze(4, 4, seed=34), 4, 4, initial_states=("DISARMED", "ARMED"))
    feed(h, "DISARMED", "ARMED")                                      # fresh ARM cycle -> frame invalid
    assert h.brain._heading_frame_valid is False
    feed(h, "DISARMED")
    assert realign(h, 0, 0, 0).success
    feed(h, "ARMED")                                                  # firmware k=0 now == declared heading
    assert h.brain._heading_frame_valid is True
    req = SetAutonomy.Request()
    req.mode, req.goal_row, req.goal_col = "A_TO_B", 3, 3
    assert h.brain._handle_set_autonomy(req, SetAutonomy.Response()).success is True
    # and a second cycle needs another realign
    feed(h, "DISARMED", "ARMED")
    assert h.brain._heading_frame_valid is False


def test_realign_stops_a_running_navigation_only_when_disarmed(make):
    h = make(generate_perfect_maze(4, 4, seed=35), 4, 4)              # ARMED
    assert h.call("A_TO_B", 3, 3).success
    assert realign(h, 0, 0, 0).success is False                       # refused while ARMED, run continues
    feed(h, "DISARMED")
    assert realign(h, 0, 0, 0).success is True
    assert h.brain.navigator is None and h.brain._running is False


def test_service_over_ros_and_state_counters_in_maze_state(make):
    h = make(generate_perfect_maze(4, 4, seed=36), 4, 4, initial_states=("DISARMED",))
    cli = h.cli_node.create_client(Realign, "/brain/realign")
    assert cli.wait_for_service(timeout_sec=5.0)
    req = Realign.Request()
    req.start_row, req.start_col, req.start_heading = 1, 2, 1
    fut = cli.call_async(req)
    t = time.time() + 5
    while not fut.done() and time.time() < t:
        time.sleep(0.02)
    assert fut.result().success is True
    time.sleep(1.2)                                                   # /maze/state is published at 2 Hz
    st = h.states[-1]
    assert st["realign_count"] == 1 and st["travel_corrections"] == 0 and st["heading_frame_valid"] is True
    assert st["pose"]["row"] == 1 and st["pose"]["col"] == 2 and st["pose"]["heading"] == 1
