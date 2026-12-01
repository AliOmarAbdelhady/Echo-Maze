"""Keep SCAN cancellation bound to the original firmware primitive."""

from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import monotonic

from echomaze_bridge.tcp_client import EchoMazeTcpClient
from echomaze_proto.constants import PrimitiveFailReason, PrimitiveType
from echomaze_proto.messages import PrimitiveDoneMsg, PrimitiveFailedMsg


def test_cancel_before_dispatch_suppresses_motion(monkeypatch):
    client = EchoMazeTcpClient()
    sent = []
    monkeypatch.setattr(client, "send_cmd_primitive", lambda *command: sent.append(command))

    result = client.execute_primitive_sync(
        42, PrimitiveType.FWD_CELL, 1, timeout=0.25, cancel_requested=lambda: True,
    )

    assert result["cancelled"] is True
    assert result["success"] is False
    assert sent == []


def test_cancel_waits_for_abort_of_the_interrupted_request(monkeypatch):
    client = EchoMazeTcpClient()
    original_sent = Event()
    stop_sent = Event()
    cancel = Event()
    sent = []

    def send(request_id, primitive_type, param):
        sent.append((request_id, primitive_type, param))
        if primitive_type == PrimitiveType.STOP:
            stop_sent.set()
        else:
            original_sent.set()
        return True

    monkeypatch.setattr(client, "send_cmd_primitive", send)
    with ThreadPoolExecutor(max_workers=1) as executor:
        motion = executor.submit(
            client.execute_primitive_sync,
            42, PrimitiveType.FWD_CELL, 1, timeout=0.8, cancel_requested=cancel.is_set,
        )
        assert original_sent.wait(0.25)
        requested_at = monotonic()
        cancel.set()
        assert stop_sent.wait(0.5), "Cancel did not put STOP on the wire within 0.5 s"
        assert monotonic() - requested_at <= 0.5
        assert len(sent) == 2
        assert sent[0] == (42, PrimitiveType.FWD_CELL, 1)
        stop_id = sent[1][0]
        assert stop_id != 42

        # Possible if motion completed just before STOP arrived at the firmware.
        stop_done = PrimitiveDoneMsg(request_id=stop_id, primitive_type=PrimitiveType.STOP)
        client._dispatch_message(stop_done.MSG_ID, 0, stop_done)
        assert not motion.done(), "STOP's own result cannot settle the interrupted request"

        abort = PrimitiveFailedMsg(
            request_id=42, primitive_type=PrimitiveType.FWD_CELL,
            reason=PrimitiveFailReason.DISARMED_ABORT,
        )
        client._dispatch_message(abort.MSG_ID, 0, abort)
        result = motion.result(timeout=0.25)

    assert result["cancelled"] is True
    assert result["success"] is False
    assert result["reason"] == PrimitiveFailReason.DISARMED_ABORT


def test_completion_that_wins_the_cancel_race_stays_successful(monkeypatch):
    client = EchoMazeTcpClient()
    cancel = Event()
    sent = []

    def send(request_id, primitive_type, param):
        sent.append((request_id, primitive_type, param))
        done = PrimitiveDoneMsg(request_id=request_id, primitive_type=primitive_type, ticks_traveled=12)
        client._dispatch_message(done.MSG_ID, 0, done)
        cancel.set()
        return True

    monkeypatch.setattr(client, "send_cmd_primitive", send)
    result = client.execute_primitive_sync(
        42, PrimitiveType.FWD_CELL, 1, timeout=0.25, cancel_requested=cancel.is_set,
    )

    assert result["success"] is True
    assert result["ticks_traveled"] == 12
    assert not result.get("cancelled", False)
    assert sent == [(42, PrimitiveType.FWD_CELL, 1)]
