"""
test_bridge_spin.py
~~~~~~~~~~~~~~~~~~~
Focused tests for APPS007:
- Verify expected rclpy shutdown exceptions exit cleanly without traceback or log spam.
- Verify unexpected runtime spin exceptions emit safe traceback with timestamp/context to stderr
  and trigger emergency_close() on the bridge node.
- Verify emergency_close exceptions are safely handled without crash.
"""

import io
import sys
import pytest
from rclpy.executors import ExternalShutdownException
from echomaze_bridge.bridge_node import run_spin_worker


class FakeNode:
    def __init__(self, close_raises=False):
        self.emergency_closed = False
        self.close_raises = close_raises

    def emergency_close(self):
        self.emergency_closed = True
        if self.close_raises:
            raise RuntimeError("Hardware socket already closed")


class FakeRclpy:
    def __init__(self, exc_to_raise=None, ok_return=True):
        self.exc_to_raise = exc_to_raise
        self.ok_return = ok_return

    def spin(self, node):
        if self.exc_to_raise:
            raise self.exc_to_raise

    def ok(self):
        return self.ok_return


def test_spin_worker_clean_external_shutdown():
    node = FakeNode()
    rclpy_mod = FakeRclpy(exc_to_raise=ExternalShutdownException(), ok_return=False)
    stderr_buf = io.StringIO()

    run_spin_worker(node, rclpy_module=rclpy_mod, stderr=stderr_buf)

    assert node.emergency_closed is False
    assert stderr_buf.getvalue() == ""


def test_spin_worker_clean_teardown_when_context_not_ok():
    node = FakeNode()
    rclpy_mod = FakeRclpy(exc_to_raise=RuntimeError("context shutdown"), ok_return=False)
    stderr_buf = io.StringIO()

    run_spin_worker(node, rclpy_module=rclpy_mod, stderr=stderr_buf)

    assert node.emergency_closed is False
    assert stderr_buf.getvalue() == ""


def test_spin_worker_unexpected_runtime_exception_triggers_emergency_close_and_traceback():
    node = FakeNode()
    err = RuntimeError("Critical unexpected callback failure")
    rclpy_mod = FakeRclpy(exc_to_raise=err, ok_return=True)
    stderr_buf = io.StringIO()

    run_spin_worker(node, rclpy_module=rclpy_mod, stderr=stderr_buf)

    assert node.emergency_closed is True
    output = stderr_buf.getvalue()
    assert "[ERROR] bridge_node: Unexpected runtime exception in rclpy.spin" in output
    assert "Critical unexpected callback failure" in output
    assert "Traceback (most recent call last):" in output


def test_spin_worker_emergency_close_failure_is_caught_safely():
    node = FakeNode(close_raises=True)
    err = RuntimeError("Spin crashed")
    rclpy_mod = FakeRclpy(exc_to_raise=err, ok_return=True)
    stderr_buf = io.StringIO()

    # Must not raise / crash
    run_spin_worker(node, rclpy_module=rclpy_mod, stderr=stderr_buf)

    assert node.emergency_closed is True
    output = stderr_buf.getvalue()
    assert "Unexpected runtime exception in rclpy.spin" in output
    assert "Emergency close failed during spin error recovery: Hardware socket already closed" in output
