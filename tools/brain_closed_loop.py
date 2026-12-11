#!/usr/bin/env python3
"""Closed-loop ROS harness for EchoMazeBrainNode.

This deliberately uses the same in-process, multi-threaded DDS boundary as the
brain's existing ROS tests: the real brain node talks to a fake bridge only via
topics, ``/autonomy/set``, and ``/execute_primitive``.  ROS 2's documented
launch-testing isolation pattern is useful when the node-under-test must be a
separate process, but process startup per random maze makes this stress runner
needlessly slow; see docs/BRAIN-CLOSED-LOOP.md.

Run inside ``echomaze-dev`` after sourcing ``environments/setup_ros2.sh`` with
``ROS_DOMAIN_ID=77``.  The sonar model uses the 2026-12-09 stationary-car
measurements and conservative standard-deviation floors documented in
docs/KALMAN-FILTER.md.
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
import json
import math
import random
import threading
import time
from typing import Iterable, Optional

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
from echomaze_brain.core.maze_generator import add_loops_to_maze, generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import Direction, Pose, WallState


PITCH_MM = 365.0
FRONT_WALL_MM = 61.0
SIDE_WALL_MM = 100.0
MAX_RANGE_MM = 4000.0
HARNESS_TIME_SCALE = 0.25

# Today's post-firmware-median variances were front=0.42, left=29.73 and
# right=11.20 mm^2.  Floors cover different surfaces and single-echo variance.
# Calibration evidence: docs/KALMAN-FILTER.md#real-car-stationary-dataset.
SONAR_SIGMA_MM = {"front": 3.0, "left": math.sqrt(29.73), "right": 5.0}

TERMINAL_STAGES = {
    "SCAN": {"SCAN_COMPLETE", "SCAN_INCOMPLETE", "FAULT"},
    "A_TO_B": {"ARRIVED", "UNREACHABLE", "FAULT"},
    "ESCAPE": {"ESCAPED", "NO_EXIT", "FAULT"},
}
SUCCESS_STAGE = {"SCAN": "SCAN_COMPLETE", "A_TO_B": "ARRIVED", "ESCAPE": "ESCAPED"}


@dataclass(frozen=True)
class Scenario:
    index: int
    mode: str
    maze: MazeMap
    start: Pose
    goal: tuple[int, int]
    exit_edge: Optional[tuple[int, int, Direction]]


@dataclass(frozen=True)
class RunResult:
    index: int
    mode: str
    stage: str
    accepted: bool
    reason: str
    collisions: int
    obstacle_stops: int
    map_errors: int
    primitives: int
    elapsed_s: float
    heading_corrections: int = 0

    @property
    def success(self) -> bool:
        return self.accepted and self.stage == SUCCESS_STAGE[self.mode]


class SonarModel:
    """Post-median HC-SR04 model with range-dependent specular dropouts.

    Each returned topic sample is a median of three synthetic echoes, matching
    ``SonarChannel::samples[3]``.  Nearby perpendicular walls use the measured
    stationary noise and almost never drop; open/oblique rays are intentionally
    much less likely to return, matching the real-car observations.  A missing
    echo stays invalid and is never converted to OPEN.
    """

    def __init__(self, maze: MazeMap, rng: random.Random, noisy: bool = True):
        self.maze = maze
        self.rng = rng
        self.noisy = noisy

    def _ray(self, pose: Pose, direction: Direction) -> Optional[int]:
        r, c = pose.r, pose.c
        cells = 0
        while self.maze.is_inside(r, c):
            if self.maze.get_wall_state(r, c, direction) == WallState.WALL:
                return cells
            dr, dc = direction.delta
            r, c = r + dr, c + dc
            cells += 1
        return None

    def _single_echo(self, pose: Pose, channel: str) -> Optional[float]:
        rel = {"front": "F", "left": "L", "right": "R"}[channel]
        direction = pose.heading.relative_to_absolute(rel)
        cells = self._ray(pose, direction)
        if cells is None:
            return None
        base = FRONT_WALL_MM if channel == "front" else SIDE_WALL_MM
        truth = base + cells * PITCH_MM
        if truth > MAX_RANGE_MM:
            return None
        if not self.noisy:
            return truth

        # Near walls: zero dropouts in ~250 independent readings gives a small
        # conservative dropout probability.  Open/oblique side rays reproduce
        # the measured 6--75% echo availability instead of pretending no-echo
        # means open.  Far front returns also weaken beyond the 760 mm reliable
        # window documented in brain_node.py.
        if cells == 0:
            echo_probability = 0.995
        elif channel == "front":
            echo_probability = 0.95 if truth <= 760.0 else 0.35
        else:
            echo_probability = 0.45
        if self.rng.random() > echo_probability:
            return None
        if self.rng.random() < 0.002:
            return self.rng.uniform(20.0, 65.0)
        return max(20.0, truth + self.rng.gauss(0.0, SONAR_SIGMA_MM[channel]))

    def sample(self, pose: Pose, channel: str) -> Optional[float]:
        vals = [v for v in (self._single_echo(pose, channel) for _ in range(3)) if v is not None]
        if not vals:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def classify(self, pose: Pose, samples: int = 12, unknown_below: int = 3) -> int:
        """Mirror WallObservation's majority/UNKNOWN contract for one CELL_OBS."""
        bits = 0
        for channel, wall_bit, unknown_bit in (
            ("left", 1 << 0, 1 << 3),
            ("front", 1 << 1, 1 << 4),
            ("right", 1 << 2, 1 << 5),
        ):
            values = [v for v in (self.sample(pose, channel) for _ in range(samples)) if v is not None]
            if len(values) < unknown_below:
                bits |= unknown_bit
                continue
            values.sort()
            median = values[len(values) // 2]
            if sum(v <= 220.0 for v in values) * 2 > len(values):
                if channel != "front" and median > 170.0:
                    bits |= unknown_bit
                else:
                    bits |= wall_bit
        return bits


class ClosedLoopBridge(Node):
    """A fake bridge/firmware boundary; it never calls brain internals."""

    def __init__(
        self,
        scenario: Scenario,
        rng: random.Random,
        *,
        noisy: bool,
        motion_fail_rate: float,
    ):
        super().__init__(f"closed_loop_bridge_{scenario.index}_{scenario.mode.lower()}")
        self.scenario = scenario
        self.gt = scenario.maze
        self.true = scenario.start
        self.arm_heading_reference = scenario.start.heading
        # Separate streams keep outcomes reproducible even when DDS schedules a
        # telemetry callback between DONE and the delayed CELL_OBS callback.
        topic_seed = rng.randrange(1 << 63)
        observation_seed = rng.randrange(1 << 63)
        motion_seed = rng.randrange(1 << 63)
        self.topic_sensor = SonarModel(self.gt, random.Random(topic_seed), noisy)
        self.observation_sensor = SonarModel(self.gt, random.Random(observation_seed), noisy)
        self.motion_rng = random.Random(motion_seed)
        self.motion_fail_rate = motion_fail_rate
        self.collisions = 0
        self.obstacle_stops = 0
        self.executed: list[int] = []
        self._lock = threading.Lock()
        self._closed = False
        self._obs_timers: list[threading.Timer] = []

        cb = ReentrantCallbackGroup()
        self.pub_obs = self.create_publisher(CellObs, "/cell_obs", 10)
        self.pub_state = self.create_publisher(String, "/robot_state", 10)
        self.range_publishers = {
            "front": self.create_publisher(Range, "/range/front", 20),
            "left": self.create_publisher(Range, "/range/left", 20),
            "right": self.create_publisher(Range, "/range/right", 20),
        }
        self._latest_range = {k: None for k in self.range_publishers}
        now = time.monotonic()
        # Preserve the real 120 ms refresh / 40 ms phase / 44 Hz telemetry
        # ratios at 4x wall-clock speed so 60 random scenarios finish in under
        # ten minutes.  Noise, ordering, repeats, and independent sample counts
        # are unchanged; only elapsed test time is scaled.
        self._next_refresh = {
            "front": now,
            "left": now + 0.040 * HARNESS_TIME_SCALE,
            "right": now + 0.080 * HARNESS_TIME_SCALE,
        }
        self.range_timer = self.create_timer(HARNESS_TIME_SCALE / 44.0, self._publish_ranges, callback_group=cb)
        self.state_timer = self.create_timer(
            0.05, lambda: self.pub_state.publish(String(data="HEARTBEAT")), callback_group=cb
        )
        self.server = ActionServer(
            self, ExecutePrimitive, "/execute_primitive", self._execute, callback_group=cb
        )

    def _publish_ranges(self) -> None:
        now = time.monotonic()
        with self._lock:
            pose = self.true
            for channel in ("front", "left", "right"):
                if now >= self._next_refresh[channel]:
                    self._latest_range[channel] = self.topic_sensor.sample(pose, channel)
                    while self._next_refresh[channel] <= now:
                        self._next_refresh[channel] += 0.120 * HARNESS_TIME_SCALE
                mm = self._latest_range[channel]
                msg = Range()
                msg.min_range, msg.max_range = 0.02, 4.0
                msg.range = float("inf") if mm is None else mm / 1000.0
                self.range_publishers[channel].publish(msg)

    def _publish_observation(self) -> None:
        with self._lock:
            if self._closed:
                return
            pose = self.true
            bits = self.observation_sensor.classify(pose) if self.gt.is_inside(pose.r, pose.c) else 0
        msg = CellObs()
        msg.cell_x = msg.cell_y = 0
        msg.heading = (int(self.arm_heading_reference) - int(pose.heading)) % 4
        msg.walls = bits
        self.pub_obs.publish(msg)

    def _schedule_observation(self) -> None:
        # Preserve DONE-before-CELL_OBS ordering but accelerate the firmware's
        # physical settle/acquisition delay for a sub-10-minute stress suite.
        timer = threading.Timer(0.03, self._publish_observation)
        timer.daemon = True
        self._obs_timers.append(timer)
        timer.start()

    def _execute(self, goal_handle):
        request = goal_handle.request
        primitive = int(request.primitive_type)
        self.executed.append(primitive)
        result = ExecutePrimitive.Result()
        result.request_id = request.request_id
        result.primitive_type = primitive

        if primitive != 5 and self.motion_rng.random() < self.motion_fail_rate:
            result.success, result.reason = False, 2
            goal_handle.abort()
            return result

        blocked = False
        with self._lock:
            if primitive == 1:
                for _ in range(max(1, int(request.param))):
                    if self.gt.is_inside(self.true.r, self.true.c) and (
                        self.gt.get_wall_state(self.true.r, self.true.c, self.true.heading) != WallState.OPEN
                    ):
                        # Firmware's obstacle gate stops before contact.  Record
                        # the unsafe request separately; it is not a collision.
                        self.obstacle_stops += 1
                        blocked = True
                        break
                    self.true = self.true.forward()
            elif primitive == 2:
                self.true = self.true.turn_left()
            elif primitive == 3:
                self.true = self.true.turn_right()
            elif primitive == 4:
                self.true = self.true.turn_180()

        if blocked:
            result.success, result.reason = False, 1
            goal_handle.abort()
            return result

        result.success = True
        # Non-zero turn ticks keep the brain's post-turn bookkeeping on the
        # same branch as real firmware; FWD distance is verified by sonar.
        result.ticks_traveled = 90 if primitive in (2, 3, 4) else 0
        goal_handle.succeed()
        self._schedule_observation()
        return result

    def close(self) -> None:
        with self._lock:
            self._closed = True
        for timer in self._obs_timers:
            timer.cancel()


class ClosedLoopHarness:
    def __init__(self, scenario: Scenario, *, noisy: bool, motion_fail_rate: float, seed: int,
                 heading_check: bool = True):
        self.scenario = scenario
        self.brain = EchoMazeBrainNode(
            maze_width=scenario.maze.width,
            maze_height=scenario.maze.height,
            start_heading=int(scenario.start.heading),
        )
        self.brain.turn_heading_check_enabled = heading_check
        # ARM remains an explicit operator-side event.  The fake only reports
        # the state transition; it never invokes /arm or auto-arms the robot.
        self.brain._on_robot_state(String(data="DISARMED"))
        self.brain._on_robot_state(String(data="ARMED"))
        self.bridge = ClosedLoopBridge(
            scenario, random.Random(seed), noisy=noisy, motion_fail_rate=motion_fail_rate
        )
        self.client_node = rclpy.create_node(f"closed_loop_client_{scenario.index}_{scenario.mode.lower()}")
        self.states: list[dict] = []
        self.client_node.create_subscription(
            String, "/maze/state", lambda msg: self.states.append(json.loads(msg.data)), 10
        )
        self.client = self.client_node.create_client(SetAutonomy, "/autonomy/set")
        self.executor = MultiThreadedExecutor(num_threads=8)
        for node in (self.brain, self.bridge, self.client_node):
            self.executor.add_node(node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()
        if not self.client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("/autonomy/set did not become available")

    def call(self) -> tuple[bool, str]:
        req = SetAutonomy.Request()
        req.mode = self.scenario.mode
        req.goal_row, req.goal_col = self.scenario.goal
        future = self.client.call_async(req)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done() or future.result() is None:
            return False, "service timeout"
        response = future.result()
        return bool(response.success), str(response.message)

    def wait_terminal(self, timeout_s: float) -> tuple[str, str]:
        terminal = TERMINAL_STAGES[self.scenario.mode]
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.states and self.states[-1].get("stage") in terminal:
                state = self.states[-1]
                scan = state.get("scan") or {}
                return str(state["stage"]), str(state.get("fault_reason") or scan.get("reason") or "")
            time.sleep(0.02)
        state = self.states[-1] if self.states else {}
        return "HARNESS_TIMEOUT", str(state.get("fault_reason") or "no terminal /maze/state")

    def close(self) -> None:
        # A terminal stage is published just before the final STOP action can
        # even be dispatched.  Let STOP and its result callback drain before
        # destroying waitables; this also verifies the terminal-stage safety
        # invariant rather than racing the worker's `_stop_pending` branch.
        deadline = time.monotonic() + 2.0
        while (self.brain._stop_pending or self.brain._motion_active) and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.05)
        self.bridge.close()
        self.brain.stop_background(timeout_s=2.0)
        self.executor.shutdown(timeout_sec=2.0)
        self.spin_thread.join(timeout=2.0)
        for node in (self.brain, self.bridge, self.client_node):
            node.destroy_node()


def make_scenario(index: int, mode: str, seed: int) -> Scenario:
    rng = random.Random(seed * 100_003 + index * 97 + sum(map(ord, mode)))
    height, width = rng.choice(((3, 3), (3, 4), (4, 3), (4, 4)))
    maze_seed = seed * 10_000 + index
    maze = generate_perfect_maze(height, width, seed=maze_seed)
    if index % 2:
        maze = add_loops_to_maze(maze, 0.12, seed=maze_seed)
    exit_edge = None
    if mode == "ESCAPE":
        border = [
            (r, c, direction)
            for r in range(height)
            for c in range(width)
            for direction in maze.border_edges(r, c)
        ]
        exit_edge = rng.choice(border)
        maze.set_wall(*exit_edge, WallState.OPEN)
    start = Pose(0, 0, rng.choice(list(Direction)))
    goal = (rng.randrange(height), rng.randrange(width))
    if mode == "A_TO_B" and goal == (0, 0):
        goal = (height - 1, width - 1)
    return Scenario(index, mode, maze, start, goal, exit_edge)


def count_map_errors(truth: MazeMap, learned: MazeMap) -> int:
    """Count contradictory physical edges once; UNKNOWN is never an error."""
    errors = 0
    for r in range(truth.height):
        for c in range(truth.width):
            for direction in Direction:
                dr, dc = direction.delta
                nr, nc = r + dr, c + dc
                if truth.is_inside(nr, nc) and (nr, nc) < (r, c):
                    continue
                learned_state = learned.get_wall_state(r, c, direction)
                if learned_state != WallState.UNKNOWN and learned_state != truth.get_wall_state(r, c, direction):
                    errors += 1
    return errors


def _rclpy_args() -> list[str]:
    return [
        "--ros-args",
        "--log-level", "fatal",
        "-p", f"front_check_settle_s:={0.3 * HARNESS_TIME_SCALE}",
        "-p", f"front_check_timeout_s:={1.0 * HARNESS_TIME_SCALE}",
        "-p", f"front_check_independent_sample_s:={0.12 * HARNESS_TIME_SCALE}",
    ]


def run_suite(
    count: int,
    *,
    seed: int = 1,
    modes: Iterable[str] = ("SCAN", "A_TO_B", "ESCAPE"),
    noisy: bool = True,
    motion_fail_rate: float = 0.02,
    timeout_s: float = 45.0,
    heading_check: bool = True,
) -> list[RunResult]:
    if rclpy.ok():
        raise RuntimeError("run_suite owns the rclpy context; call it outside an active ROS test fixture")
    rclpy.init(args=_rclpy_args())
    results: list[RunResult] = []
    try:
        for mode in modes:
            if mode not in TERMINAL_STAGES:
                raise ValueError(f"unsupported mode {mode!r}")
            for index in range(count):
                scenario = make_scenario(index, mode, seed)
                harness = ClosedLoopHarness(
                    scenario,
                    noisy=noisy,
                    motion_fail_rate=motion_fail_rate,
                    seed=seed * 1_000_003 + index * 101 + sum(map(ord, mode)),
                    heading_check=heading_check,
                )
                started = time.monotonic()
                try:
                    accepted, message = harness.call()
                    stage, terminal_reason = harness.wait_terminal(timeout_s) if accepted else ("REFUSED", message)
                    errors = count_map_errors(scenario.maze, harness.brain.maze_map)
                    results.append(
                        RunResult(
                            index=index,
                            mode=mode,
                            stage=stage,
                            accepted=accepted,
                            reason=terminal_reason or message,
                            collisions=harness.bridge.collisions,
                            obstacle_stops=harness.bridge.obstacle_stops,
                            map_errors=errors,
                            heading_corrections=getattr(harness.brain, "heading_corrections", 0),
                            primitives=len(harness.bridge.executed),
                            elapsed_s=time.monotonic() - started,
                        )
                    )
                finally:
                    harness.close()
    finally:
        rclpy.shutdown()
    return results


def format_report(results: list[RunResult]) -> str:
    lines = []
    for mode in ("SCAN", "A_TO_B", "ESCAPE"):
        subset = [result for result in results if result.mode == mode]
        if not subset:
            continue
        stages = Counter(result.stage for result in subset)
        reasons = Counter(result.reason for result in subset if not result.success)
        lines.append(
            f"{mode:7s} pass {sum(result.success for result in subset):3d}/{len(subset):3d}  "
            f"collisions={sum(r.collisions for r in subset)} map_errors={sum(r.map_errors for r in subset)} "
            f"heading_corrections={sum(r.heading_corrections for r in subset)} "
            f"obstacle_stops={sum(r.obstacle_stops for r in subset)} "
            f"elapsed={sum(r.elapsed_s for r in subset):.1f}s stages={dict(stages)}"
        )
        if reasons:
            lines.append("         failures: " + ", ".join(f"{k or '<none>'}={v}" for k, v in reasons.most_common()))
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("count", nargs="?", type=int, default=20, help="random mazes per mode")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--mode", action="append", choices=tuple(TERMINAL_STAGES), dest="modes")
    parser.add_argument("--ideal", action="store_true", help="disable sonar noise/dropout")
    parser.add_argument("--motion-fail-rate", type=float, default=0.02)
    parser.add_argument("--no-heading-check", action="store_true", help="A/B: disable the post-turn sonar heading check")
    parser.add_argument("--timeout", type=float, default=45.0, help="per-maze terminal-stage timeout")
    args = parser.parse_args()
    results = run_suite(
        args.count,
        seed=args.seed,
        modes=args.modes or tuple(TERMINAL_STAGES),
        noisy=not args.ideal,
        motion_fail_rate=args.motion_fail_rate,
        timeout_s=args.timeout,
        heading_check=not args.no_heading_check,
    )
    print(format_report(results))
    collisions = sum(result.collisions for result in results)
    map_errors = sum(result.map_errors for result in results)
    return 1 if collisions or map_errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
