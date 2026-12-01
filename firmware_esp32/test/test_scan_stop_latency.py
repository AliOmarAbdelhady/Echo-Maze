"""Measure the real native_sim PWM cutoff on a bridge-requested SCAN stop."""

from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import monotonic

from echomaze_bridge.tcp_client import EchoMazeTcpClient
from echomaze_proto.constants import PrimitiveFailReason, PrimitiveType, RobotState

from test_adversarial import harness  # noqa: F401 - reuse the native_sim pytest fixture


def test_scan_bridge_stop_reaches_zero_pwm_within_500_ms(harness):
    cancel = Event()
    armed = Event()
    states = []

    def on_telemetry(telemetry):
        states.append(telemetry.state)
        if telemetry.state == RobotState.ARMED:
            armed.set()

    harness.plant.front_mm = 850
    client = EchoMazeTcpClient(
        host="127.0.0.1", port=harness.tcp_port, on_telemetry=on_telemetry,
    )
    client.start()
    try:
        deadline = monotonic() + 2.0
        while not client.is_connected and monotonic() < deadline:
            armed.wait(0.01)
        assert client.is_connected
        assert client.send_arm()
        assert armed.wait(2.0), "Test robot never armed"

        with ThreadPoolExecutor(max_workers=1) as executor:
            move = executor.submit(
                client.execute_primitive_sync,
                42, PrimitiveType.FWD_CELL, 1, timeout=2.0, cancel_requested=cancel.is_set,
            )
            assert harness.wait_for_pwm(lambda left, right: left > 0 and right > 0), (
                f"Test robot must be driving before Stop. "
                f"Result: {move.result() if move.done() else 'pending'}"
            )
            state_start = len(states)
            requested_at = monotonic()
            cancel.set()
            assert harness.wait_for_pwm(lambda left, right: left == right == 0), (
                "Native firmware PWM did not reach zero within 0.5 s of Stop"
            )
            elapsed_ms = (monotonic() - requested_at) * 1000
            print(f"Confirmed native_sim SCAN stop to zero PWM: {elapsed_ms:.1f} ms")
            assert elapsed_ms <= 500.0
            result = move.result(timeout=1.0)

        assert result["cancelled"] is True
        assert result["success"] is False
        assert result["reason"] == PrimitiveFailReason.DISARMED_ABORT
        assert all(state == RobotState.ARMED for state in states[state_start:])
        assert client.is_connected
    finally:
        client.stop()


def test_scan_bridge_stop_during_recentre_reaches_zero_pwm_within_500_ms(harness):
    """Batch-7 adversarial case 11: the bridge cancels a running RECENTRE (type 6, cancellable like FWD; only STOP is not) in the
    middle of its creep. static front 239 mm -> the firmware reverses (fold +171 mm); the cancel must cut the wheels and surface
    a cancelled DISARMED_ABORT result while the robot stays ARMED and the link stays up."""
    cancel = Event()
    armed = Event()
    states = []

    def on_telemetry(telemetry):
        states.append(telemetry.state)
        if telemetry.state == RobotState.ARMED:
            armed.set()

    harness.plant.front_mm = 239
    client = EchoMazeTcpClient(
        host="127.0.0.1", port=harness.tcp_port, on_telemetry=on_telemetry,
    )
    client.start()
    try:
        deadline = monotonic() + 2.0
        while not client.is_connected and monotonic() < deadline:
            armed.wait(0.01)
        assert client.is_connected
        assert client.send_arm()
        assert armed.wait(2.0), "Test robot never armed"

        with ThreadPoolExecutor(max_workers=1) as executor:
            move = executor.submit(
                client.execute_primitive_sync,
                42, PrimitiveType.RECENTRE, 0, timeout=4.0, cancel_requested=cancel.is_set,
            )
            assert harness.wait_for_pwm(lambda left, right: left < 0 and right < 0, timeout=3.0), (
                f"RECENTRE must be creeping in reverse before Stop. "
                f"Result: {move.result() if move.done() else 'pending'}"
            )
            state_start = len(states)
            requested_at = monotonic()
            cancel.set()
            assert harness.wait_for_pwm(lambda left, right: left == right == 0), (
                "Native firmware PWM did not reach zero within 0.5 s of Stop"
            )
            elapsed_ms = (monotonic() - requested_at) * 1000
            print(f"Confirmed native_sim RECENTRE bridge stop to zero PWM: {elapsed_ms:.1f} ms")
            assert elapsed_ms <= 500.0
            result = move.result(timeout=1.0)

        assert result["cancelled"] is True
        assert result["success"] is False
        assert result["reason"] == PrimitiveFailReason.DISARMED_ABORT
        assert all(state == RobotState.ARMED for state in states[state_start:])
        assert client.is_connected
    finally:
        client.stop()
