"""Owner cell size -> firmware SET_GEOMETRY (protocol v2.3)."""

import time

import pytest

from echomaze_proto.constants import Capability
from echomaze_proto.messages import HelloAckMsg, SetGeometryMsg
from echomaze_bridge.bridge_node import geometry_from_json
from echomaze_bridge.tcp_client import EchoMazeTcpClient

from test_bridge import MockRobotServer

V23_CAPS = int(HelloAckMsg().capabilities) | int(Capability.GEOMETRY)


def _connect(port, hello_ack):
    server = MockRobotServer(port=port, hello_ack=hello_ack)
    client = EchoMazeTcpClient(host="127.0.0.1", port=port, min_backoff_s=0.2, max_backoff_s=0.5)
    client.start()
    deadline = time.time() + 3
    while not client.is_connected and time.time() < deadline:
        time.sleep(0.05)
    assert client.is_connected
    return server, client


def test_v23_firmware_receives_set_geometry():
    server, client = _connect(5893, HelloAckMsg(fw_version_minor=3, capabilities=V23_CAPS))
    try:
        assert client.supports_geometry
        assert client.send_geometry(400.4, 420.0) is True
        deadline = time.time() + 2
        sent = []
        while not sent and time.time() < deadline:
            sent = [m for m in server.received_msgs if isinstance(m, SetGeometryMsg)]
            time.sleep(0.05)
        assert sent and (sent[-1].inner_mm, sent[-1].pitch_mm) == (400, 420)
    finally:
        client.stop()
        server.close()


def test_v22_firmware_still_connects_and_geometry_is_skipped():
    server, client = _connect(5894, HelloAckMsg(fw_version_minor=2))
    try:
        assert client.supports_geometry is False
        assert client.send_geometry(350, 365) is False
        time.sleep(0.2)
        assert not any(isinstance(m, SetGeometryMsg) for m in server.received_msgs)
    finally:
        client.stop()
        server.close()


def test_send_geometry_refused_while_disconnected():
    client = EchoMazeTcpClient(host="127.0.0.1", port=5895)
    assert client.send_geometry(350, 365) is False


@pytest.mark.parametrize(("text", "expected"), [
    ('{"rows":4,"cols":4,"inner_mm":350.0,"wall_mm":15.0,"pitch_mm":365.0}', (350, 365)),
    ('{"inner_mm":450.6,"pitch_mm":470.6}', (451, 471)),
    ('{"inner_mm":350}', None),
    ('not json', None),
    ('{"inner_mm":400,"pitch_mm":300}', None),
    ('{"inner_mm":"x","pitch_mm":365}', None),
])
def test_geometry_from_json(text, expected):
    assert geometry_from_json(text) == expected
