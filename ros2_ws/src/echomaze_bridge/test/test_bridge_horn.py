"""Horn: /horn (std_srvs/SetBool) -> firmware CMD_HORN with a lease (protocol v2.4)."""

import time
from types import SimpleNamespace

from echomaze_proto.constants import Capability
from echomaze_proto.messages import CmdHornMsg, HelloAckMsg
from echomaze_bridge.bridge_node import EchoMazeBridgeNode
from echomaze_bridge.tcp_client import EchoMazeTcpClient

from test_bridge import MockRobotServer

V24_HORN_CAPS = int(HelloAckMsg().capabilities) | int(Capability.HORN)


def _connect(port, hello_ack):
    server = MockRobotServer(port=port, hello_ack=hello_ack)
    client = EchoMazeTcpClient(host="127.0.0.1", port=port, min_backoff_s=0.2, max_backoff_s=0.5)
    client.start()
    deadline = time.time() + 3
    while not client.is_connected and time.time() < deadline:
        time.sleep(0.05)
    assert client.is_connected
    return server, client


def _sent_horns(server, n, timeout=2.0):
    deadline = time.time() + timeout
    sent = []
    while len(sent) < n and time.time() < deadline:
        sent = [m for m in server.received_msgs if isinstance(m, CmdHornMsg)]
        time.sleep(0.05)
    return sent


def test_horn_on_then_off_reaches_the_firmware():
    server, client = _connect(5886, HelloAckMsg(fw_version_minor=4, capabilities=V24_HORN_CAPS))
    try:
        assert client.supports_horn
        assert client.send_horn(True, 400) is True
        assert client.send_horn(False, 400) is True
        sent = _sent_horns(server, 2)
        assert [(m.on, m.ttl_ms) for m in sent[:2]] == [(1, 400), (0, 0)]
    finally:
        client.stop()
        server.close()


def test_firmware_without_horn_is_never_sent_cmd_horn():
    server, client = _connect(5887, HelloAckMsg(fw_version_minor=3))
    try:
        assert client.supports_horn is False
        assert client.send_horn(True, 400) is False
        time.sleep(0.2)
        assert not any(isinstance(m, CmdHornMsg) for m in server.received_msgs)
    finally:
        client.stop()
        server.close()


def test_send_horn_refused_while_disconnected():
    assert EchoMazeTcpClient(host="127.0.0.1", port=5888).send_horn(True, 400) is False


class _FakeClient:
    def __init__(self, connected=True, horn=True):
        self.is_connected, self.supports_horn, self.calls = connected, horn, []

    def send_horn(self, on, ttl_ms):
        self.calls.append((on, ttl_ms))
        return True


def _call(client, data):
    node = SimpleNamespace(client=client, horn_ttl_ms=400)
    return EchoMazeBridgeNode._handle_horn(node, SimpleNamespace(data=data), SimpleNamespace(success=None, message=""))


def test_horn_service_sends_the_lease_and_release():
    c = _FakeClient()
    assert _call(c, True).success and _call(c, False).success
    assert c.calls == [(True, 400), (False, 400)]


def test_horn_service_explains_why_it_cannot_sound():
    r = _call(_FakeClient(connected=False), True)
    assert r.success is False and "not connected" in r.message
    r = _call(_FakeClient(horn=False), True)
    assert r.success is False and "no buzzer" in r.message
