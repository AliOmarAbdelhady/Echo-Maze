"""Owner decision 2026-12-09: the car is always armed. The bridge re-sends ARM from DISARMED (boot) and
FAULT_LINK (link watchdog), never from the E-STOP latch or a sensor fault, at most once per retry period."""

import types

import pytest

from echomaze_bridge.bridge_node import EchoMazeBridgeNode


class FakeClient:
    def __init__(self, ok=True):
        self.ok, self.arms = ok, 0

    def send_arm(self, session_id=1):
        self.arms += 1
        return self.ok


def _node(always=True, retry=1.0, ok=True):
    logger = types.SimpleNamespace(info=lambda *_a, **_k: None)
    node = types.SimpleNamespace(always_armed=always, auto_arm_retry_s=retry, _last_auto_arm=float("-inf"),
                                 auto_arm_count=0, client=FakeClient(ok), get_logger=lambda: logger,
                                 AUTO_ARM_STATES=EchoMazeBridgeNode.AUTO_ARM_STATES)
    node.arm = lambda s: EchoMazeBridgeNode._maybe_auto_arm(node, s)
    return node


@pytest.mark.parametrize("state", ["DISARMED", "FAULT_LINK"])
def test_arms_from_boot_and_link_loss(state):
    node = _node()
    assert node.arm(state) is True
    assert node.client.arms == 1 and node.auto_arm_count == 1


@pytest.mark.parametrize("state", ["ARMED", "FAULT_ESTOP", "FAULT_SENSOR", "UNKNOWN_9"])
def test_never_clears_estop_or_faults_or_rearms_an_armed_car(state):
    node = _node()
    assert node.arm(state) is False
    assert node.client.arms == 0


def test_rate_limited_to_one_arm_per_retry_period(monkeypatch):
    now = [100.0]
    monkeypatch.setattr("echomaze_bridge.bridge_node.time.monotonic", lambda: now[0])
    node = _node(retry=1.0)
    assert node.arm("DISARMED") is True
    now[0] += 0.5
    assert node.arm("DISARMED") is False          # 20 Hz telemetry must not flood the car with ARM
    now[0] += 0.6
    assert node.arm("DISARMED") is True
    assert node.client.arms == 2


def test_can_be_switched_off():
    node = _node(always=False)
    assert node.arm("DISARMED") is False and node.client.arms == 0


def test_failed_send_is_not_counted_and_retries_after_the_period(monkeypatch):
    now = [5.0]
    monkeypatch.setattr("echomaze_bridge.bridge_node.time.monotonic", lambda: now[0])
    node = _node(ok=False)
    assert node.arm("FAULT_LINK") is False and node.auto_arm_count == 0
    now[0] += 1.0
    node.client.ok = True
    assert node.arm("FAULT_LINK") is True and node.auto_arm_count == 1
