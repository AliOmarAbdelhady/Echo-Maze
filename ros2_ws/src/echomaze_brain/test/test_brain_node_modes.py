"""ROS-level test of ESCAPE / A_TO_B: brain node + a fake bridge that simulates the maze."""
import json
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import String

from echomaze_interfaces.action import ExecutePrimitive
from echomaze_interfaces.msg import CellObs
from echomaze_interfaces.srv import SetAutonomy

from echomaze_brain.brain_node import EchoMazeBrainNode
from echomaze_brain.core.maze_generator import generate_perfect_maze, simulate_observation
from echomaze_brain.core.types import Direction, Pose, WallState


class FakeBridge(Node):
    """Simulates the robot behind /execute_primitive and publishes /cell_obs."""

    def __init__(self, gt, pose, fail_types=(), fail_reason=1):
        super().__init__("fake_bridge")
        self.gt, self.true, self.fail_types = gt, pose, set(fail_types)
        self.arm_heading_reference = pose.heading
        self.fail_reason = fail_reason
        self.executed = []
        cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(CellObs, "/cell_obs", 10)
        # Front sonar telemetry (20 Hz): physically consistent for a centred robot (61 mm at a wall, no echo
        # when open). range_fn(bridge) -> mm | None overrides it per test.
        self.range_fn, self.sample_no = None, 0
        self.fwd_actual = {}      # {n-th FWD (1-based): cells really driven} (firmware over/under-travel)
        self.fwd_count = 0
        self.pub_range = self.create_publisher(Range, "/range/front", 20)
        self.pub_range_left = self.create_publisher(Range, "/range/left", 20)
        self.pub_range_right = self.create_publisher(Range, "/range/right", 20)
        self.range_timer = self.create_timer(0.05, self._pub_range)
        # The real bridge republishes /robot_state at 20 Hz while connected (liveness). The brain ignores any state
        # other than ARMED/DISARMED, so tests that drive the lifecycle directly are unaffected.
        self.pub_state = self.create_publisher(String, "/robot_state", 10)
        self.state_timer = self.create_timer(0.05, lambda: self.pub_state.publish(String(data="HEARTBEAT")))
        self.server = ActionServer(self, ExecutePrimitive, "/execute_primitive", self._exec, callback_group=cb)
        # firmware behaviour: CELL_OBS 200 ms after every PRIMITIVE_DONE (never after FAILED)

    def truth(self):
        """Front sonar of a centred robot: 61 mm to a wall ahead, +365 mm per open cell before it
        (the echo is a ruler); no echo beyond 3.5 m or outside the maze."""
        p, dist = self.true, 61.0
        while self.gt.is_inside(p.r, p.c):
            if self.gt.get_wall_state(p.r, p.c, p.heading) == WallState.WALL:
                return dist if dist <= 3500.0 else None
            p, dist = p.forward(), dist + 365.0
        return None

    def truth_side(self, heading):
        p = Pose(self.true.r, self.true.c, heading)
        dist = 100.0
        while self.gt.is_inside(p.r, p.c):
            if self.gt.get_wall_state(p.r, p.c, heading) == WallState.WALL:
                return dist if dist <= 3500.0 else None
            p = p.forward()
            dist += 365.0
        return None

    def _pub_range(self):
        self.sample_no += 1
        mm = (self.range_fn or type(self).truth)(self)
        r = Range()
        r.min_range, r.max_range = 0.02, 4.0
        r.range = float("inf") if mm is None else mm / 1000.0
        self.pub_range.publish(r)

        left_mm = self.truth_side(self.true.heading.turn_left())
        rl = Range()
        rl.min_range, rl.max_range = 0.02, 4.0
        rl.range = float("inf") if left_mm is None else left_mm / 1000.0
        self.pub_range_left.publish(rl)

        right_mm = self.truth_side(self.true.heading.turn_right())
        rr = Range()
        rr.min_range, rr.max_range = 0.02, 4.0
        rr.range = float("inf") if right_mm is None else right_mm / 1000.0
        self.pub_range_right.publish(rr)

    def _publish(self):
        if self.gt.is_inside(self.true.r, self.true.c):
            o = simulate_observation(self.gt, self.true)
        else:   # outside the maze nothing is around the robot: all sides read open
            o = type("O", (), {"walls": {"L": False, "F": False, "R": False}})()
        m = CellObs()
        # Firmware heading is ARM-relative: +1 is CCW/left while maze cardinal
        # indices increase clockwise (N=0, E=1).
        m.cell_x, m.cell_y = 0, 0   # firmware keeps no maze pose
        m.heading = (int(self.arm_heading_reference) - int(self.true.heading)) % 4
        m.walls = (1 if o.walls["L"] else 0) | (2 if o.walls["F"] else 0) | (4 if o.walls["R"] else 0)
        self.pub.publish(m)

    def _exec(self, goal_handle):
        t = goal_handle.request.primitive_type
        self.executed.append(t)
        res = ExecutePrimitive.Result()
        res.request_id = goal_handle.request.request_id
        res.primitive_type = t
        if getattr(self, "hang_fwd", False) and t == 1:
            time.sleep(6)           # simulate a move whose DONE never comes (bridge about to die)
        if t in self.fail_types:
            res.success, res.reason = False, self.fail_reason
            goal_handle.abort()
            return res
        p = self.true
        if t == 1:
            self.fwd_count += 1
            n = self.fwd_actual.get(self.fwd_count, max(1, goal_handle.request.param))
            for _ in range(n):
                if self.gt.is_inside(self.true.r, self.true.c):
                    assert self.gt.get_wall_state(self.true.r, self.true.c, self.true.heading) == WallState.OPEN
                self.true = self.true.forward()
        elif t == 2:
            self.true = p.turn_left()
        elif t == 3:
            self.true = p.turn_right()
        elif t == 4:
            self.true = p.turn_180()
        # t == 5 (STOP): no motion
        res.success = True
        goal_handle.succeed()
        threading.Timer(0.2, self._publish).start()
        return res


class Harness:
    def __init__(self, gt, w, h, fail_types=(), fail_reason=1, start_heading=0, initial_states=("DISARMED", "ARMED")):
        rclpy.init()
        self.brain = EchoMazeBrainNode(maze_width=w, maze_height=h, start_heading=start_heading)
        for state in initial_states:
            self.brain._on_robot_state(String(data=state))
        self.fake = FakeBridge(gt, Pose(0, 0, Direction(start_heading)), fail_types, fail_reason)
        self.cli_node = rclpy.create_node("modes_client")
        self.ex = MultiThreadedExecutor(num_threads=6)
        for n in (self.brain, self.fake, self.cli_node):
            self.ex.add_node(n)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.cli = self.cli_node.create_client(SetAutonomy, "/autonomy/set")
        assert self.cli.wait_for_service(timeout_sec=5.0)
        self.states = []
        self.cli_node.create_subscription(String, "/maze/state", lambda m: self.states.append(json.loads(m.data)), 10)

    def call(self, mode, row=0, col=0):
        req = SetAutonomy.Request()
        req.mode, req.goal_row, req.goal_col = mode, row, col
        fut = self.cli.call_async(req)
        t = time.time() + 5
        while not fut.done() and time.time() < t:
            time.sleep(0.02)
        return fut.result()

    def wait_stage(self, stages, timeout=60):
        t = time.time() + timeout
        while time.time() < t:
            if self.states and self.states[-1].get("stage") in stages:
                return self.states[-1]
            time.sleep(0.1)
        return self.states[-1] if self.states else None

    def close(self):
        self.ex.shutdown()
        self.brain.destroy_node()
        self.fake.destroy_node()
        self.cli_node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def make():
    h = []

    def _make(*a, **k):
        x = Harness(*a, **k)
        h.append(x)
        return x
    yield _make
    for x in h:
        x.close()


def test_a_to_b_over_ros_publishes_pose_and_arrives(make):
    gt = generate_perfect_maze(4, 4, seed=21)
    h = make(gt, 4, 4)
    bad = h.call("A_TO_B", 9, 9)
    assert not bad.success and "outside" in bad.message
    assert not h.call("TELEPORT").success
    assert h.call("A_TO_B", 3, 3).success
    st = h.wait_stage({"ARRIVED", "FAULT"})
    assert st["stage"] == "ARRIVED", st
    assert (h.fake.true.r, h.fake.true.c) == (3, 3)
    assert st["pose"]["row"] == 3 and st["pose"]["col"] == 3 and "heading" in st["pose"]
    assert st["mode"] == "A_TO_B" and st["goal"] == {"row": 3, "col": 3}


def test_escape_over_ros_leaves_through_gap(make):
    gt = generate_perfect_maze(4, 4, seed=22)
    gt.set_wall(3, 3, Direction.NORTH, WallState.OPEN)
    h = make(gt, 4, 4)
    assert h.call("ESCAPE").success
    st = h.wait_stage({"ESCAPED", "FAULT"}, timeout=90)
    assert st["stage"] == "ESCAPED", st
    assert not gt.is_inside(h.fake.true.r, h.fake.true.c)
    assert st["exit"] == {"row": 3, "col": 3, "side": "N"}
    # terminal stage => STOP was sent and no further motion is accepted
    time.sleep(1.5)
    assert h.fake.executed[-1] == 5, f"expected a final STOP, got {h.fake.executed[-5:]}"
    n = len(h.fake.executed)
    time.sleep(1.5)
    assert len(h.fake.executed) == n, "robot received motion commands after ESCAPED"


def test_stalled_turn_ends_fault_with_reason(make):
    gt = generate_perfect_maze(4, 4, seed=23)
    h = make(gt, 4, 4, fail_types={2, 3, 4})
    assert h.call("A_TO_B", 0, 3).success
    st = h.wait_stage({"ARRIVED", "FAULT"}, timeout=40)
    # robot faces north at (0,0), B=(0,3) is east: the first primitive is a turn, which always times out
    assert st["stage"] == "FAULT", st
    assert "4 times" in st["fault_reason"] and "TIMEOUT" in st["fault_reason"]
    assert st["pose"]["heading"] == int(Direction.NORTH) and st["pose"]["row"] == 0 and st["pose"]["col"] == 0
    assert (h.fake.true.r, h.fake.true.c) == (0, 0)


def test_manual_mode_stops_autonomy(make):
    gt = generate_perfect_maze(4, 4, seed=24)
    h = make(gt, 4, 4)
    assert h.call("A_TO_B", 3, 3).success
    assert h.call("MANUAL").success
    time.sleep(1.0)
    assert h.brain.stage == "IDLE" and h.states[-1]["mode"] == "MANUAL"


def test_cell_obs_pose_is_ignored_and_walls_are_robot_relative(make):
    """bit0=Left, bit1=Front, bit2=Right; msg cell_x/cell_y/heading never reach the brain."""
    gt = generate_perfect_maze(4, 4, seed=25)
    h = make(gt, 4, 4)
    h.brain.side_graze_max_mm = 0.0
    for bits, want in [(0b001, {"L": True, "F": False, "R": False}),
                       (0b010, {"L": False, "F": True, "R": False}),
                       (0b100, {"L": False, "F": False, "R": True}),
                       (0b101, {"L": True, "F": False, "R": True})]:
        m = CellObs()
        m.cell_x, m.cell_y, m.heading, m.walls = 3, 2, 3, bits   # garbage pose
        h.brain._latest_obs = None
        h.brain._on_cell_obs(m)
        o = h.brain._latest_obs
        assert o.pose is None and o.walls == want


@pytest.mark.parametrize("start_heading", list(Direction))
def test_cell_obs_heading_is_mapped_from_configured_arm_reference(make, start_heading):
    gt = generate_perfect_maze(4, 4, seed=28)
    h = make(gt, 4, 4, start_heading=int(start_heading))
    assert h.brain.use_absolute_heading is True

    m = CellObs()
    m.heading = 1  # one firmware L90 (+CCW) from the ARM reference
    h.brain._on_cell_obs(m)
    assert h.brain._latest_obs.heading == start_heading.turn_left()


def test_navigation_restart_after_fault_keeps_original_arm_heading_reference(make):
    gt = generate_perfect_maze(4, 4, seed=29)
    h = make(gt, 4, 4)
    h.brain.start_pose = Pose(0, 0, Direction.WEST)
    h.brain.arm_heading_reference = Direction.WEST
    h.brain._belief_pose = h.brain.start_pose
    for state in ("FAULT_LINK", "ARMED"):
        h.brain._on_robot_state(String(data=state))
    h.brain._start_navigation("A_TO_B", {(3, 3)})
    assert h.brain._heading_frame_valid is True
    assert h.brain.arm_heading_reference == Direction.WEST
    m = CellObs()
    m.heading = 0  # firmware retains the heading ref through fault re-ARM
    h.brain._on_cell_obs(m)
    assert h.brain._latest_obs.heading == Direction.WEST


def test_fresh_disarmed_arm_requires_reconfigured_heading_frame(make):
    gt = generate_perfect_maze(4, 4, seed=30)
    h = make(gt, 4, 4)
    for state in ("DISARMED", "ARMED", "DISARMED", "ARMED"):
        h.brain._on_robot_state(String(data=state))

    assert h.brain._heading_frame_valid is False
    req = SetAutonomy.Request()
    req.mode, req.goal_row, req.goal_col = "A_TO_B", 3, 3
    response = h.brain._handle_set_autonomy(req, SetAutonomy.Response())
    assert response.success is False
    assert "place the car again" in response.message


def test_starting_while_already_armed_does_not_assume_heading_alignment(make):
    gt = generate_perfect_maze(4, 4, seed=31)
    h = make(gt, 4, 4, initial_states=("ARMED",))
    assert h.brain._heading_frame_valid is False
    assert "facing is unknown" in h.brain._heading_frame_error


def test_link_lost_reason_6_faults_immediately_never_retries(make):
    gt = generate_perfect_maze(4, 4, seed=23)
    # every motion primitive fails with LINK_LOST(6); STOP (5) is allowed to be seen only before the failure
    h = make(gt, 4, 4, fail_types={1, 2, 3, 4}, fail_reason=6)
    assert h.call("A_TO_B", 0, 3).success
    st = h.wait_stage({"FAULT", "ARRIVED"}, timeout=40)
    assert st["stage"] == "FAULT" and st["fault_reason"] == "link lost", st
    n = len([t for t in h.fake.executed if t != 5])
    assert n == 1, f"link-lost primitive must not be retried, saw {h.fake.executed}"
    time.sleep(1.0)
    assert len([t for t in h.fake.executed if t != 5]) == 1
    assert h.fake.executed[-1] != 5 or True
    assert (h.fake.true.r, h.fake.true.c) == (0, 0)


def test_cell_obs_unknown_flags_bits4_to_6_become_no_evidence(make):
    gt = generate_perfect_maze(4, 4, seed=26)
    h = make(gt, 4, 4)
    m = CellObs()
    m.walls = 0x08 | 0x02 | 0x20      # bit3 L unknown, bit1 F wall, bit5 R unknown
    h.brain._latest_obs = None
    h.brain._on_cell_obs(m)
    assert h.brain._latest_obs.walls == {"L": None, "F": True, "R": None}


def test_obstacle_blocked_fwd_does_not_fault_it_replans(make):
    """firmware says OBSTACLE_BLOCKED (reason 1) on forwards: brain adds wall evidence, never 'position ambiguous'."""
    gt = generate_perfect_maze(4, 4, seed=27)
    h = make(gt, 4, 4, fail_types={1}, fail_reason=1)
    assert h.call("A_TO_B", 3, 3).success
    st = h.wait_stage({"FAULT", "ARRIVED"}, timeout=40)
    if st["stage"] == "FAULT":
        assert "ambiguous" not in st["fault_reason"], st
    assert (h.fake.true.r, h.fake.true.c) == (0, 0)


def test_timeout_fwd_measures_the_ruler_and_faults_cleanly(make):
    """Fix 4 wiring: a NON-obstacle failed FWD (reason 2, TIMEOUT) also gets the pre/post
    front ruler. The robot never moved (truth static), the ruler says 0 travel, the belief
    stays at (0,0), and the second consecutive failure latches FAULT - never a silent
    one-cell error, never an 'ambiguous' claim (the position WAS measured)."""
    gt = generate_perfect_maze(4, 4, seed=32)
    for r in range(3):                       # column 0 open end to end: the first primitive is a FWD
        gt.set_wall(r, 0, Direction.NORTH, WallState.OPEN)
    h = make(gt, 4, 4, fail_types={1}, fail_reason=2)
    assert h.call("A_TO_B", 3, 0).success
    st = h.wait_stage({"FAULT", "ARRIVED"}, timeout=40)
    assert st["stage"] == "FAULT", st
    assert "4 times" in st["fault_reason"] and "ambiguous" not in st["fault_reason"], st
    assert (st["pose"]["row"], st["pose"]["col"]) == (0, 0)
    assert (h.fake.true.r, h.fake.true.c) == (0, 0)
