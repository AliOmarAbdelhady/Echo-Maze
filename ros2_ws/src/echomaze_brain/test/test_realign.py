"""/brain/realign: place the robot in the brain's frame. DISARMED: the next ARM takes this facing as k=0. ARMED
(owner decision 2026-12-09, the car is always armed): the gyro's present cardinal maps the frame."""
import json
import math
import time

import rclpy
from std_msgs.msg import String

from echomaze_interfaces.srv import Realign, SetAutonomy
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.types import Direction, WallState, heading_from_arm_reference

from test_brain_node_modes import make  # noqa: F401  (fixture)


def realign(h, row, col, heading):
    req = Realign.Request()
    req.start_row, req.start_col, req.start_heading = row, col, heading
    return h.brain._handle_realign(req, Realign.Response())


def feed(h, *states):
    for st in states:
        h.brain._on_robot_state(String(data=st))


def yaw(h, k_quarters, age_s=0.0):
    h.brain._latest_yaw = (time.monotonic() - age_s, k_quarters * math.pi / 2)


def test_accepted_while_armed_maps_the_gyro_frame(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)            # harness leaves the robot ARMED
    h.brain.fault_reason, h.brain.stage = "old fault", "FAULT"
    yaw(h, 1)                                                       # car turned one quarter CCW since its ARM
    r = realign(h, 2, 1, int(Direction.SOUTH))
    assert r.success is True and "facing S" in r.message
    b = h.brain
    assert (b._belief_pose.r, b._belief_pose.c, b._belief_pose.heading) == (2, 1, Direction.SOUTH)
    assert b.arm_heading_reference == Direction.WEST                # (S + 1) mod 4: maze = (ref - k) mod 4 = S
    assert heading_from_arm_reference(b.arm_heading_reference, 1) == Direction.SOUTH
    assert b.stage == "IDLE" and b.fault_reason == "" and b._heading_frame_valid is True
    # Still armed afterwards: a later DISARMED->ARM (car reboot) is a re-arm, not a first arm.
    assert b._ever_armed is True and b.realign_count == 1


def test_armed_yaw_rounds_to_the_nearest_cardinal(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)
    h.brain._latest_yaw = (time.monotonic(), -math.pi / 2 + 0.3)  # about -73 deg: k = 3 (one quarter CW)
    assert realign(h, 0, 0, int(Direction.NORTH)).success is True
    assert h.brain.arm_heading_reference == Direction.WEST       # (N + 3) mod 4


def test_armed_without_fresh_gyro_is_refused_and_changes_nothing(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)
    before = (h.brain._belief_pose, h.brain.arm_heading_reference, h.brain.stage)
    h.brain._latest_yaw = None
    assert "heading" in realign(h, 2, 1, 2).message
    yaw(h, 0, age_s=5.0)
    r = realign(h, 2, 1, 2)
    assert r.success is False and "heading" in r.message
    assert (h.brain._belief_pose, h.brain.arm_heading_reference, h.brain.stage) == before
    assert h.brain.realign_count == 0


def test_armed_while_a_run_is_moving_is_refused(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)
    yaw(h, 0)
    h.brain._running = True
    r = realign(h, 2, 1, 2)
    assert r.success is False and "stopping" in r.message and h.brain.realign_count == 0


def test_refused_on_estop_latch(make):
    h = make(generate_perfect_maze(4, 4, seed=31), 4, 4)
    feed(h, "FAULT_ESTOP")
    yaw(h, 0)
    r = realign(h, 2, 1, 2)
    assert r.success is False and "FAULT_ESTOP" in r.message and h.brain.realign_count == 0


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
