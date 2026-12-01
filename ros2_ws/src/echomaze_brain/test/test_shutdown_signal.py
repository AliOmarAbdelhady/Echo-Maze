"""Shutdown regression: SIGTERM/SIGINT must end brain_node cleanly (exit 0, no traceback, no signal death).

2026-12-01: scripts/e2e_down.sh SIGTERMed the stack and brain_node died with SIGSEGV (170 MB core in the repo
root). Measured before the fix: 6/60 SIGTERMs -> returncode -11, 2/60 -> exit 1 with an uncaught RCLError
("failed to initialize wait set: the given context is not valid"). Root cause: rclpy's own SIGTERM handler shut
the context down under the spinning executor, and the daemon autonomy thread was never joined, so it was still
inside rclpy while the interpreter finalised. The crash is a race, so the subprocess test repeats it with
varying delays; the in-process tests pin the mechanism deterministically.
"""
import os
import signal
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from echomaze_interfaces.action import ExecutePrimitive

from echomaze_brain.brain_node import SHUTDOWN_REASON, EchoMazeBrainNode, shutdown_node
from echomaze_brain.core.types import Primitive

READY_MARKER = "Initializing echomaze_brain_node"
E2E_DOWN_GRACE_S = 3.0          # scripts/e2e_down.sh SIGKILLs after 3 s


def _run_and_signal(sig, delay_after_ready_s):
    env = dict(os.environ)
    env.setdefault("ROS_DOMAIN_ID", "77")
    proc = subprocess.Popen(
        [sys.executable, "-X", "faulthandler", "-c", "from echomaze_brain.brain_node import main; main()",
         "--ros-args", "-p", "start_heading:=0"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    err_lines = []
    ready = threading.Event()

    def _drain():
        for line in proc.stderr:
            err_lines.append(line)
            if READY_MARKER in line:
                ready.set()

    reader = threading.Thread(target=_drain, daemon=True)
    reader.start()
    try:
        assert ready.wait(30), "brain_node never started:\n" + "".join(err_lines)[-2000:]
        time.sleep(delay_after_ready_s)
        t_sig = time.monotonic()
        proc.send_signal(sig)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pytest.fail("brain_node did not exit within 10 s of the signal")
        elapsed = time.monotonic() - t_sig
        reader.join(5)
        return proc.returncode, elapsed, "".join(err_lines)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()


@pytest.mark.parametrize("sig,delay", [
    (signal.SIGTERM, 0.0), (signal.SIGTERM, 0.3), (signal.SIGTERM, 0.7), (signal.SIGTERM, 1.2),
    (signal.SIGTERM, 0.1), (signal.SIGTERM, 0.5), (signal.SIGTERM, 1.0), (signal.SIGTERM, 2.0),
    (signal.SIGINT, 0.5),
])
def test_signal_exits_cleanly_without_segfault(sig, delay):
    code, elapsed, err = _run_and_signal(sig, delay)
    assert code == 0, f"returncode {code} (negative = killed by that signal, -11 = SIGSEGV):\n{err[-2500:]}"
    assert "Traceback" not in err and "Fatal Python error" not in err, err[-2500:]
    assert elapsed < E2E_DOWN_GRACE_S, f"took {elapsed:.2f} s: e2e_down.sh would SIGKILL it"


class _HangingBridge(Node):
    """Accepts every primitive and never finishes it (a move in flight at shutdown)."""

    def __init__(self):
        super().__init__("hanging_bridge")
        self.goals = 0
        self.release = threading.Event()
        self.server = ActionServer(self, ExecutePrimitive, "/execute_primitive", self._exec,
                                   cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())

    def _exec(self, goal_handle):
        self.goals += 1
        self.release.wait(30)
        goal_handle.abort()
        return ExecutePrimitive.Result()


@pytest.fixture
def ros():
    rclpy.init()
    brain = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    bridge = _HangingBridge()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(brain)
    ex.add_node(bridge)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    yield brain, bridge, ex
    bridge.release.set()
    ex.shutdown(timeout_sec=5)
    spin.join(5)
    brain.destroy_node()
    bridge.destroy_node()
    rclpy.try_shutdown()


def test_stop_background_ends_in_flight_primitive_wait_and_joins_the_autonomy_thread(ros):
    brain, bridge, _ = ros
    assert brain.worker_thread.is_alive()
    result = {}
    waiter = threading.Thread(
        target=lambda: result.setdefault("r", brain._execute_primitive_detail(Primitive.FWD_CELL, 1)), daemon=True)
    waiter.start()
    t = time.monotonic() + 5
    while bridge.goals == 0 and time.monotonic() < t:
        time.sleep(0.02)
    assert bridge.goals == 1, "the primitive never reached the fake bridge"

    t0 = time.monotonic()
    assert brain.stop_background() is True
    waiter.join(2)
    assert not waiter.is_alive(), "the primitive wait did not end on shutdown (would wait out the 15 s result)"
    assert time.monotonic() - t0 < 1.0
    assert not brain.worker_thread.is_alive(), "autonomy thread still running after stop_background()"
    assert result["r"] == (False, SHUTDOWN_REASON, 0)

    # Nothing may be commanded once shutdown started.
    assert brain._execute_primitive_detail(Primitive.TURN_L90, 0) == (False, SHUTDOWN_REASON, 0)
    assert bridge.goals == 1


def test_shutdown_node_order_leaves_no_live_thread_and_is_idempotent():
    rclpy.init()
    brain = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(brain)
    spin = threading.Thread(target=lambda: [ex.spin_once(0.05) for _ in range(20)], daemon=True)
    spin.start()
    spin.join(5)
    shutdown_node(brain, ex)
    assert not brain.worker_thread.is_alive()
    assert not rclpy.ok()
    shutdown_node(None, None)      # a second teardown (signal during teardown) must not raise
