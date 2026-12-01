"""Manual driving must not leave a stale cell belief (owner complaint + design decision,
2026-11-18): the brain dead-reckons /manual/drive, invalidates the belief beyond a nudge,
exposes pose_known on /maze/state, refuses autonomy when the sonar signature cannot pin
one cell, and re-anchors when it can. Realign always restores trust."""
import json
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import String

from echomaze_interfaces.srv import Realign, SetAutonomy

from echomaze_brain.brain_node import EchoMazeBrainNode
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.types import Direction, Pose, WallState


class ManualHarness:
    """Brain + external publishers for /manual/drive and the three /range topics."""

    def __init__(self, w=4, h=4, learned_map=None):
        rclpy.init()
        self.brain = EchoMazeBrainNode(maze_width=w, maze_height=h, start_heading=0)
        self.brain._on_robot_state(String(data="DISARMED"))
        self.brain._on_robot_state(String(data="ARMED"))
        if learned_map is not None:
            self.brain.maze_map = learned_map
        self.cli = rclpy.create_node("manual_client")
        self.pub_manual = self.cli.create_publisher(Twist, "/manual/drive", 20)
        self.pub_front = self.cli.create_publisher(Range, "/range/front", 20)
        self.pub_left = self.cli.create_publisher(Range, "/range/left", 20)
        self.pub_right = self.cli.create_publisher(Range, "/range/right", 20)
        self.states = []
        self.cli.create_subscription(String, "/maze/state", lambda m: self.states.append(json.loads(m.data)), 10)
        self.cli_aut = self.cli.create_client(SetAutonomy, "/autonomy/set")
        self.ex = MultiThreadedExecutor(num_threads=4)
        for n in (self.brain, self.cli):
            self.ex.add_node(n)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        assert self.cli_aut.wait_for_service(timeout_sec=5.0)

    # -- helpers ---------------------------------------------------------------------------------
    def drive(self, v, wz, samples=3, period=0.2):
        """Publish `samples` manual commands then a stop; the PREVIOUS command is active
        between consecutive samples (the brain integrates v_prev * dt)."""
        t = Twist()
        for _ in range(samples):
            t.linear.x, t.angular.z = v, wz
            self.pub_manual.publish(t)
            time.sleep(period)
        t.linear.x, t.angular.z = 0.0, 0.0
        self.pub_manual.publish(t)
        time.sleep(0.3)

    def ranges(self, front_mm, left_mm, right_mm, hold_s=1.4):
        """Hold deterministic sonar ranges (mm; None = invalid/no echo) for the re-anchor
        evidence window (~1.2 s median)."""
        end = time.time() + hold_s
        while time.time() < end:
            for pub, mm in ((self.pub_front, front_mm), (self.pub_left, left_mm), (self.pub_right, right_mm)):
                r = Range()
                r.min_range, r.max_range = 0.02, 4.0
                r.range = float("inf") if mm is None else mm / 1000.0
                pub.publish(r)
            time.sleep(0.05)

    def realign(self, row, col, heading):
        self.brain._on_robot_state(String(data="DISARMED"))   # realign is refused while ARMED
        req, resp = Realign.Request(), Realign.Response()
        req.start_row, req.start_col, req.start_heading = row, col, heading
        res = self.brain._handle_realign(req, resp)
        self.brain._on_robot_state(String(data="ARMED"))
        return res

    def autonomy(self, mode="ESCAPE", row=0, col=0):
        req = SetAutonomy.Request()
        req.mode, req.goal_row, req.goal_col = mode, row, col
        fut = self.cli_aut.call_async(req)
        t = time.time() + 5
        while not fut.done() and time.time() < t:
            time.sleep(0.02)
        return fut.result()

    def pose_known_published(self, min_idx=0, timeout=3.0):
        """pose_known from the FIRST /maze/state message with index >= min_idx (the
        publish timer runs at 2 Hz; checking a stale pre-action message would lie)."""
        t = time.time() + timeout
        while time.time() < t:
            if len(self.states) > min_idx:
                return bool(self.states[min_idx].get("pose_known", True))
            time.sleep(0.1)
        return None

    def stop_autonomy(self):
        self.autonomy("MANUAL")
        time.sleep(0.3)

    def close(self):
        self.ex.shutdown()
        self.brain.destroy_node()
        self.cli.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def make():
    held = []

    def _make(**k):
        h = ManualHarness(**k)
        held.append(h)
        return h

    yield _make
    for h in held:
        h.close()


def test_manual_drive_invalidates_pose_and_publishes_it(make):
    h = make()
    assert h.pose_known_published(min_idx=1) is True
    i0 = len(h.states)
    h.drive(0.5, 0.0)                      # ~0.3 m of forward manual driving
    assert h.brain._manual_pose_valid is False
    assert h.pose_known_published(min_idx=i0) is False


def test_tiny_nudge_keeps_pose_known(make):
    h = make()
    h.drive(0.3, 0.0, samples=2, period=0.05)   # ~15 mm
    assert h.brain._manual_pose_valid is True


def test_manual_rotation_invalidates_pose(make):
    h = make()
    h.drive(0.0, 1.5, samples=2, period=0.2)     # ~34 deg of turning in place
    assert h.brain._manual_pose_valid is False


def test_realign_restores_pose_known(make):
    h = make()
    h.drive(0.5, 0.0)
    assert h.brain._manual_pose_valid is False
    i0 = len(h.states)
    res = h.realign(2, 1, 0)
    assert res.success
    assert h.brain._manual_pose_valid is True
    assert h.pose_known_published(min_idx=i0) is True


def test_autonomy_refuses_when_signature_cannot_pin_one_cell(make):
    """Fresh map (border known, interior UNKNOWN), robot mid-maze with open sides: every
    candidate has < 2 decisive matches -> autonomy must refuse with the honest message,
    never plan from the stale cell."""
    h = make()                              # 4x4, border-only map
    h.realign(1, 1, 0)                      # mid-maze, facing N
    h.drive(0.5, 0.0)                       # manual driving -> pose unknown
    assert h.brain._manual_pose_valid is False
    threading.Thread(target=h.ranges, args=(547, 547, 547), daemon=True).start()
    time.sleep(1.3)                         # evidence window fills
    res = h.autonomy("ESCAPE")
    assert not res.success
    assert "position unknown after manual driving" in res.message


def test_reanchor_pins_unique_cell_with_learned_map(make):
    """Learned map + physically consistent sonar: exactly one candidate survives and the
    autonomy start adopts it (dead-reckon + range evidence, no disarm needed). Reference
    (2,0) + ~0.3 m north: within the search radius only (3,1) facing N matches in seed 21."""
    gt = generate_perfect_maze(4, 4, seed=21)
    h = make(learned_map=gt)
    # Where the robot really is after the drive: cell (3,1) facing N.
    real = Pose(r=3, c=1, heading=Direction(0))

    def mm(rel):
        d = real.heading.relative_to_absolute(rel)
        st, _ = gt.get_wall(real.r, real.c, d)
        return 100 if st == WallState.WALL else 547

    h.realign(2, 0, 0)                      # only (3,1)-N has this cell's signature in radius
    h.drive(0.5, 0.0)                       # ~0.3 m north of the reference
    assert h.brain._manual_pose_valid is False
    threading.Thread(target=h.ranges, args=(mm("F"), mm("L"), mm("R")), daemon=True).start()
    time.sleep(1.3)
    res = h.autonomy("A_TO_B", 0, 0)
    assert res.success, res.message
    assert (h.brain._belief_pose.r, h.brain._belief_pose.c) == (3, 1), (
        f"re-anchored to ({h.brain._belief_pose.r},{h.brain._belief_pose.c}), expected (3,1)")
    assert h.brain._manual_pose_valid is True
    h.stop_autonomy()


def test_navigation_end_rebases_and_manual_after_it_reinvalidates(make):
    """Stopping autonomy rebases the dead-reckon reference to the navigator's final pose;
    driving manually afterwards invalidates again (the S-MIX manual->A->B path)."""
    gt = generate_perfect_maze(4, 4, seed=21)
    h = make(learned_map=gt)
    h.realign(2, 1, 0)
    res = h.autonomy("A_TO_B", 3, 1)
    assert res.success, res.message
    h.stop_autonomy()                       # navigator pose (2,1) becomes the reference
    assert h.brain._manual_pose_valid is True
    h.drive(0.5, 0.0)
    assert h.brain._manual_pose_valid is False


def test_autonomy_start_stop_command_does_not_invalidate_next_target(make):
    """The bridge relays the zero-wheel command used to stop manual motion at handover."""
    from echomaze_brain.core.navigator import NavStatus

    h = make()
    brain = h.brain
    with brain._lock:
        brain._start_navigation("A_TO_B", [(1, 0)])
    brain._on_manual_drive(Twist())
    with brain._lock:
        nav = brain.navigator
        nav.tracker.set_pose(Pose(1, 0, Direction.NORTH))
        nav.status = NavStatus.ARRIVED
        brain._finish_navigation(nav)
    assert brain._manual_pose_valid
    assert h.autonomy("A_TO_B", 2, 0).success


def test_nonzero_manual_takeover_still_invalidates_autonomous_pose(make):
    from echomaze_brain.core.navigator import NavStatus

    brain = make().brain
    with brain._lock:
        brain._start_navigation("A_TO_B", [(1, 0)])
    motion = Twist()
    motion.linear.x = 0.4
    brain._on_manual_drive(motion)
    brain._on_manual_drive(Twist())
    with brain._lock:
        nav = brain.navigator
        nav.status = NavStatus.ARRIVED
        brain._finish_navigation(nav)
    assert not brain._manual_pose_valid


def test_reanchor_converts_manual_clockwise_rotation_to_maze_heading(make):
    from echomaze_brain.core.maze_map import MazeMap

    maze = MazeMap(4, 4)
    for row in range(4):
        for col in range(4):
            if row < 3:
                maze.set_wall(row, col, Direction.NORTH, WallState.OPEN)
            if col < 3:
                maze.set_wall(row, col, Direction.EAST, WallState.OPEN)
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL)

    h = make(learned_map=maze)
    assert h.realign(0, 0, int(Direction.EAST)).success
    h.drive(0.0, -1.57, samples=5, period=0.2)
    h.ranges(165, 95, 105)
    reply = h.autonomy("A_TO_B", 1, 0)
    assert reply.success, reply.message
    assert h.brain._belief_pose == Pose(0, 0, Direction.SOUTH)


def test_reanchor_pins_seed11_landmark_after_straight_reverse(make):
    from echomaze_brain.core.maze_map import MazeMap
    from tools.gen_maze_world import MazeGenerator

    gen = MazeGenerator(4, 4, seed=11, loop_fraction=0.0, exit_opening=(3, 3, "E"))
    gen.generate()
    d = gen.to_dict()

    maze = MazeMap(4, 4, known_border=True)
    for r in range(4):
        for c in range(4):
            w = d["cells"][r][c]
            for dir_name, dir_enum in [("north", Direction.NORTH), ("east", Direction.EAST), ("south", Direction.SOUTH), ("west", Direction.WEST)]:
                st = WallState.WALL if w[dir_name] else WallState.OPEN
                if r == 3 and c == 3 and dir_enum == Direction.EAST:
                    st = WallState.OPEN  # exit
                maze.set_wall(r, c, dir_enum, st)

    h = make(learned_map=maze)
    assert h.realign(3, 3, int(Direction.EAST)).success
    # Reverse straight 2.2m (~7 cells), 0 rotation
    h.drive(-0.4, 0.0, samples=11, period=0.5)
    # At (3,0) facing East: Front Open (547mm), Left Wall (100mm), Right Open (547mm)
    h.ranges(547, 100, 547)
    reply = h.autonomy("A_TO_B", 2, 0)
    assert reply.success, reply.message
    assert h.brain._belief_pose == Pose(3, 0, Direction.EAST)


# --- 2026-11-23: "switch to manual" after a run must not re-trust a stale pose -------------------------
# AI-agent step (b), open risk 6: after a run ended and the owner then teleops, /autonomy/set MANUAL and /maze/stop
# copied the finished Navigator's pose back and re-trusted it, throwing the manual dead-reckon away.

def _finished_run(h, provisional=False):
    """A run that has ended, leaving its Navigator in place the way the brain does (a finished Navigator lives on)."""
    from echomaze_brain.core.navigator import NavStatus

    brain = h.brain
    with brain._lock:
        brain._start_navigation("A_TO_B", [(1, 0)])
        nav = brain.navigator
        nav.tracker.set_pose(Pose(1, 0, Direction.NORTH))
        nav.status = NavStatus.ARRIVED
        nav.pose_provisional = provisional
        brain._finish_navigation(nav)
    return nav


def test_manual_switch_after_a_run_keeps_the_pose_manual_driving_invalidated(make):
    h = make(learned_map=generate_perfect_maze(4, 4, seed=21))
    h.realign(2, 1, 0)
    _finished_run(h)
    assert h.brain._manual_pose_valid is True                 # the run ended on a trusted pose
    published = len(h.states)
    h.drive(0.5, 0.0)                                        # the owner then pushes the car (~200 mm)
    assert h.brain._manual_pose_valid is False
    dead_reckon = h.brain._manual_disp_mm
    assert h.autonomy("MANUAL").success
    assert h.brain._manual_pose_valid is False               # used to be True again here: the stale cell re-trusted
    assert h.brain._manual_disp_mm == dead_reckon            # the dead-reckon since the last trusted pose is kept
    assert h.pose_known_published(published) is False        # so Recover will not prefill the stale cell
    # The next run re-anchors from that dead-reckon or refuses: it never plans from the stale cell.
    res = h.autonomy("A_TO_B", 3, 1)
    assert not res.success and "position unknown after manual driving" in res.message, res.message
    assert h.brain.navigator is None and h.brain._manual_pose_valid is False


def test_maze_stop_after_a_run_keeps_the_pose_manual_driving_invalidated(make):
    from std_srvs.srv import Trigger

    h = make(learned_map=generate_perfect_maze(4, 4, seed=21))
    h.realign(2, 1, 0)
    _finished_run(h)
    h.drive(0.5, 0.0)
    assert h.brain._manual_pose_valid is False
    response = h.brain._handle_stop(Trigger.Request(), Trigger.Response())
    assert response.success and h.brain.nav_mode == "MANUAL" and h.brain.navigator is None
    assert h.brain._manual_pose_valid is False               # /maze/stop used to re-trust it too
    assert not h.autonomy("A_TO_B", 3, 1).success


def test_manual_switch_after_a_run_that_left_the_pose_provisional_keeps_it_untrusted(make):
    h = make()
    _finished_run(h, provisional=True)
    assert h.brain._manual_pose_valid is False               # the run itself did not trust its final pose
    assert h.autonomy("MANUAL").success
    assert h.brain._manual_pose_valid is False               # "switch to manual" used to re-trust it
    assert not h.autonomy("A_TO_B", 1, 0).success


def test_manual_switch_after_a_clean_run_still_trusts_the_pose(make):
    h = make()
    _finished_run(h)
    assert h.autonomy("MANUAL").success and h.brain._manual_pose_valid is True
    assert h.autonomy("A_TO_B", 2, 0).success                 # nothing to re-anchor: the pose was never in doubt
