"""/agent/motion wiring (AI agent step b, 2026-11-23): the REAL brain service against the REAL client.

The brain node, the real EchoMazeUiBridgeNode (its /agent/motion client) and a fake /execute_primitive action
server share one MultiThreadedExecutor, as in the stack. Needs rclpy and both packages (docker run).
Also pins the keyword contract between the brain's refusal wording and the gateway's classification.
"""
import asyncio
import threading
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import rclpy  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Range  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from echomaze_interfaces.action import ExecutePrimitive  # noqa: E402
from echomaze_brain.brain_node import EchoMazeBrainNode  # noqa: E402
from echomaze_brain.core.maze_map import MazeMap  # noqa: E402
from echomaze_brain.core.types import Direction, Pose, WallState  # noqa: E402
from echomaze_ui_bridge.assistant_tools import ToolError, ToolExecutor  # noqa: E402
from echomaze_ui_bridge.server import state  # noqa: E402
from echomaze_ui_bridge.ui_bridge_node import AgentMotion, EchoMazeUiBridgeNode  # noqa: E402

FWD, LEFT, RIGHT, ABOUT, STOP, BACK = 1, 2, 3, 4, 5, 7


class FakeRobot(Node):
    """/execute_primitive server that moves a pose in an open 4x4 grid (border walls) and publishes a physically
    consistent front sonar, so the brain's travel ruler and map check see what a real robot would."""

    def __init__(self):
        super().__init__("agent_wiring_fake_robot")
        self.gt = MazeMap(4, 4)
        for r in range(4):
            for c in range(4):
                if r + 1 < 4:
                    self.gt.set_wall(r, c, Direction.NORTH, WallState.OPEN)
                if c + 1 < 4:
                    self.gt.set_wall(r, c, Direction.EAST, WallState.OPEN)
        self.true = Pose(0, 0, Direction.NORTH)
        self.executed = []
        self.fail = {}            # primitive_type -> PrimitiveFailReason
        self.no_move = False      # FWD reports DONE without moving (a lying firmware)
        self._pub = self.create_publisher(Range, "/range/front", 20)
        self.create_timer(0.05, self._publish_range)
        self._server = ActionServer(self, ExecutePrimitive, "/execute_primitive", self._execute,
                                    callback_group=ReentrantCallbackGroup())

    def front_mm(self):
        """A centred robot reads 61 mm at a border wall, +365 mm per open cell before it."""
        p, dist = self.true, 61.0
        while self.gt.is_inside(p.r, p.c):
            if self.gt.get_wall_state(p.r, p.c, p.heading) == WallState.WALL:
                return dist
            p, dist = p.forward(), dist + 365.0
        return None

    def _publish_range(self):
        m = Range()
        m.min_range, m.max_range = 0.02, 4.0
        mm = self.front_mm()
        m.range = float("inf") if mm is None else mm / 1000.0
        self._pub.publish(m)

    def _execute(self, goal_handle):
        t = goal_handle.request.primitive_type
        self.executed.append(t)
        res = ExecutePrimitive.Result()
        res.request_id, res.primitive_type = goal_handle.request.request_id, t
        if t in self.fail:
            res.success, res.reason = False, self.fail[t]
            goal_handle.abort()
            return res
        if t == FWD:
            if not self.no_move:
                self.true = self.true.forward(max(1, goal_handle.request.param))
        elif t == LEFT:
            self.true = self.true.turn_left()
        elif t == RIGHT:
            self.true = self.true.turn_right()
        elif t == ABOUT:
            self.true = self.true.turn_180()
        res.success = True
        goal_handle.succeed()
        return res


@pytest.fixture
def stack():
    # The real ui_bridge node folds live ROS data (/map, /maze/state, ...) into the module-level bridge state that
    # every other test file shares: restore it, or later tests see a map and a pose this fixture never meant to set.
    saved = dict(vars(state))
    rclpy.init()
    brain = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    for s in ("DISARMED", "ARMED"):
        brain._on_robot_state(String(data=s))
    robot = FakeRobot()
    ui = EchoMazeUiBridgeNode()
    ex = MultiThreadedExecutor(num_threads=6)
    for n in (brain, robot, ui):
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    yield SimpleNamespace(brain=brain, robot=robot, ui=ui)
    ex.shutdown()                      # waits for the running callbacks: nothing writes to `state` after this
    for n in (brain, robot, ui):
        n.destroy_node()
    rclpy.shutdown()
    state.__dict__.clear()
    state.__dict__.update(saved)


def _await(fut, timeout_s=20.0):
    end = time.time() + timeout_s
    while fut is not None and not fut.done() and time.time() < end:
        time.sleep(0.02)
    assert fut is not None and fut.done(), "the /agent/motion call did not answer"
    return fut.result()


def _gateway(**pose):
    """The bridge state the gateway's motion tools read, with the real ui_bridge node attached."""
    state.armed = True
    state.autonomy_mode, state.autonomy_stage = "MANUAL", "IDLE"
    state.current_lease = None
    state.pose_known, state.pose_provisional = True, False
    state.pose_row, state.pose_col, state.pose_heading = pose.get("row", 0), pose.get("col", 0), pose.get("heading", 0)
    state.maze_rows, state.maze_cols = 4, 4
    state.front_range_mm = None
    return ToolExecutor(state)


def _run(executor, tool, args=None):
    return asyncio.run(executor.execute(tool, args or {}))


def test_turn_reaches_the_brain_through_the_real_client(stack):
    assert AgentMotion is not None, "echomaze_interfaces was built without AgentMotion.srv"
    assert stack.ui.cli_agent_motion is not None
    assert stack.ui.cli_agent_motion.wait_for_service(timeout_sec=5.0), "the client never found /agent/motion"
    res = _await(stack.ui.call_agent_motion(RIGHT, 0))
    assert res.success is True and res.message == "now at (0,0) facing E" and res.ticks_traveled == 0
    assert stack.robot.executed == [RIGHT]
    assert stack.brain._belief_pose.heading == Direction.EAST


def test_forward_and_halt_through_the_gateway_executor(stack):
    ex = _gateway()
    assert _run(ex, "move_forward", {"cells": 2}) == {"ok": True, "ticks_traveled": 0, "cells": 2}
    assert stack.robot.executed == [FWD]
    assert (stack.brain._belief_pose.r, stack.brain._belief_pose.c) == (2, 0)
    out = _run(ex, "halt")
    assert out["ok"] is True and out["motion_stopped"] is True
    assert stack.robot.executed == [FWD, STOP]


def test_brain_refusals_reach_the_owner_as_the_right_tool_error(stack):
    stack.brain._fw_state = "DISARMED"                      # the gateway still believes ARMED: the brain must win
    with pytest.raises(ToolError) as err:
        _run(_gateway(), "move_forward", {"cells": 1})
    assert err.value.code == "not_armed"
    stack.brain._fw_state = "ARMED"
    with pytest.raises(ToolError) as err:                   # nothing scanned: no reverse
        _run(_gateway(), "move_back")
    assert err.value.code == "rear_unknown"
    assert stack.robot.executed == [], "a refused request moved the robot"


def test_reverse_composite_runs_turn_fwd_turn_through_the_gateway(stack):
    b, robot = stack.brain, stack.robot
    robot.true = Pose(1, 0, Direction.NORTH)
    b._belief_pose = b._belief_pose.forward()               # (1,0) facing N: (0,0) is behind
    b._manual_pose_rebase(b._belief_pose)
    b.maze_map.set_wall(1, 0, Direction.SOUTH, WallState.OPEN)
    out = _run(_gateway(row=1), "move_back")                # the gateway pre-checks the border behind with ITS pose copy
    assert out["ok"] is True and out["cells"] == 1
    assert stack.robot.executed == [ABOUT, FWD, ABOUT]
    assert (b._belief_pose.r, b._belief_pose.c, b._belief_pose.heading) == (0, 0, Direction.NORTH)
    assert b._manual_pose_valid is True


def test_outcomes_of_a_move_that_ran_are_not_mistaken_for_a_refusal_class(stack):
    """The gateway classifies by keywords, and 'back' means 'cannot see behind me'. What the brain reports
    about a move that DID run must never land in the refusal classes (disarmed, cannot see behind, scan
    stopping). A pose or a heading the brain no longer trusts is its own class, carrying the brain's evidence
    and the one fix that helps: say 'recover', or place the robot (2026-11-23, step (b) follow-up 7)."""
    ex = _gateway()
    stack.robot.no_move = True                              # DONE reported, the robot stayed: the ruler disagrees
    with pytest.raises(ToolError) as err:
        _run(ex, "move_forward", {"cells": 1})             # map unknown: no wall corroborates either cell
    assert err.value.code == "pose_unverified", err.value.why["en"]
    assert "can no longer trust my position estimate" in err.value.why["en"]
    assert "front-range correction withheld" in err.value.why["en"]       # the brain's measurement is kept
    assert "Say 'recover'" in err.value.fix["en"] and "استعادة" in err.value.fix["ar"]
    assert stack.brain._manual_pose_valid is False
    stack.robot.no_move, stack.robot.fail = False, {FWD: 1}  # OBSTACLE_BLOCKED
    with pytest.raises(ToolError) as err:
        _run(ex, "move_forward", {"cells": 1})
    assert err.value.code == "brain_refused" and "blocked by an obstacle" in err.value.why["en"]
    stack.robot.fail = {LEFT: 2}                             # TIMEOUT mid-turn
    with pytest.raises(ToolError) as err:
        _run(ex, "turn", {"angle_deg": -90})
    assert err.value.code == "heading_uncertain", err.value.why["en"]
    assert "A turn did not complete (timed out)" in err.value.why["en"] and "which way I'm facing" in err.value.why["en"]
    assert "Say 'recover'" in err.value.fix["en"]
    assert stack.robot.executed == [FWD, FWD, LEFT]
    # ... and no autonomous mode starts until the owner places the robot again.
    assert stack.brain._heading_uncertain is True
    with pytest.raises(ValueError, match="heading is uncertain"):
        with stack.brain._lock:
            stack.brain._start_navigation("A_TO_B", {(3, 3)})


def test_maze_parts_travel_from_the_brain_map_to_the_agent_through_maze_state(stack):
    """L2b end to end: the brain labels ITS map, publishes it on /maze/state, the real bridge node folds it in,
    get_maze_parts hands it to the agent and the grammar answers with the brain's own sentence."""
    from echomaze_brain.core.types import Direction, WallState
    from echomaze_ui_bridge.assistant_agent import agent_turn

    brain = stack.brain
    for direction, wall in ((Direction.NORTH, WallState.OPEN), (Direction.EAST, WallState.WALL),
                            (Direction.SOUTH, WallState.WALL), (Direction.WEST, WallState.WALL)):
        brain.maze_map.set_wall(0, 0, direction, wall)      # the start cell: a dead end, open to the north

    def wait_parts(want):
        end = time.time() + 5.0                             # /maze/state is published at 2 Hz
        while time.time() < end:
            if (state.maze_parts or {}).get("part") == want:
                return state.maze_parts
            time.sleep(0.05)
        raise AssertionError(f"the bridge never received maze_parts '{want}': {state.maze_parts}")

    parts = wait_parts("dead_end")
    assert parts["available"] is True and parts["summary"]["cells"] == 16
    out = _run(_gateway(), "get_maze_parts")
    assert out["source"] == "brain" and out["part"] == "dead_end"
    assert out["description"] == "Dead end: the only way out is north (ahead)."
    reply = asyncio.run(agent_turn("what part of the maze am i in", "en-US", state, "parts-client"))
    assert reply["reply"].startswith("Dead end: the only way out is north (ahead)."), reply["reply"]
    assert "unexplored cell(s) left" in reply["reply"] and "% explored" in reply["reply"]

    with brain._lock:                                       # the pose stops being trusted: the part is not named
        brain._manual_pose_valid = False
    assert wait_parts("unknown")["pose"]["known"] is False
    out = _run(_gateway(), "get_maze_parts")
    assert out["part"] == "unknown" and "cannot be named" in out["description"]
    with brain._lock:
        brain._manual_pose_valid = True
    wait_parts("dead_end")


def test_every_brain_refusal_classifies_as_the_gateway_intends(stack):
    """One table, both sides: the brain's refusal wording (read through its own _agent_refusal) against the
    gateway's keyword classifier. A mis-classification would tell the owner the wrong reason and fix."""
    b = stack.brain
    fields = ("_fw_state", "_running", "stage", "_pitch_error", "_heading_frame_valid", "_manual_pose_valid")

    def fw(value):
        return lambda: setattr(b, "_fw_state", value)

    def running(stage):
        return lambda: (setattr(b, "_running", True), setattr(b, "stage", stage))

    cases = [
        (fw("ARMED"), FWD, 0, None),                           # param out of range: generic
        (fw("DISARMED"), FWD, 1, "not_armed"),
        (fw("FAULT_ESTOP"), FWD, 1, "not_armed"),
        (fw(""), FWD, 1, "not_armed"),                         # firmware state never seen
        (running("SCANNING"), FWD, 1, None),                   # NOT scan_stopping: no scan stop is in progress
        (running("ESCAPING"), FWD, 1, None),
        (running("IDLE"), FWD, 1, None),                       # the navigator runs: stage alone is not the test
        (lambda: setattr(b, "stage", "SCAN_STOPPING"), FWD, 1, "scan_stopping"),
        (lambda: setattr(b, "_pitch_error", "cell pitch 0.350 m is not greater than the inner size"), FWD, 1, "brain_refused"),
        (lambda: setattr(b, "_heading_frame_valid", False), FWD, 1, "brain_refused"),   # NOT not_armed
        (fw("ARMED"), BACK, 2, "rear_unknown"),
        (lambda: setattr(b, "_manual_pose_valid", False), BACK, 1, "rear_unknown"),
        (fw("ARMED"), BACK, 1, "rear_unknown"),                # unscanned map: the edge behind is unknown
    ]
    saved = {f: getattr(b, f) for f in fields}

    def restore():
        for f, v in saved.items():
            setattr(b, f, v)

    try:
        for mutate, code, param, want in cases:
            restore()
            mutate()
            with b._lock:
                message = b._agent_refusal(code, param)
            restore()
            mapped = ToolExecutor._map_brain_refusal(message)
            got = mapped.code if mapped else None
            assert message and got == want, (message, got, want)
            if want == "brain_refused":
                assert "Read the reason above" in mapped.fix["en"] or "Place the robot again" in mapped.fix["en"]
    finally:
        restore()
    # An unknown code (RECENTRE is the brain's own) is refused before validation, with the same generic class.
    assert ToolExecutor._map_brain_refusal("unknown primitive type 6") is None
