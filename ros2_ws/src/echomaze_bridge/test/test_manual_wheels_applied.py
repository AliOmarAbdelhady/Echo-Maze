"""Firmware-APPLIED wheels tracking for the honest manual HUD (design decision, 2026-11-18).

applied_wheels_snapshot() derives what the motors actually do from what the bridge
observes: the last CMD_WHEELS on the wire, the firmware's ERROR rejection for a
CMD_WHEELS, and the telemetry OBSTACLE flag. The requested value must never be
reported as applied while the firmware refuses it (wedge hold: HUD 255/255, motors 0).
"""
from __future__ import annotations

import time

from echomaze_bridge.bridge_node import FAULT_FLAG_OBSTACLE, applied_wheels_snapshot
from echomaze_proto.constants import MsgId
from echomaze_proto.messages import ErrorMsg


def snap(cmd, rej=None, flags=0, now=None):
    return applied_wheels_snapshot(cmd, rej, flags, now if now is not None else time.monotonic())


def test_no_command_means_zero():
    out = snap(None)
    assert out == {"l": 0, "r": 0, "blocked": "", "age_ms": None}


def test_fresh_forward_command_inside_ttl_is_applied():
    now = time.monotonic()
    cmd = {"l": 255, "r": 255, "seq": 7, "t": now - 0.1, "ttl_ms": 300}
    out = snap(cmd, now=now)
    assert (out["l"], out["r"]) == (255, 255) and out["blocked"] == ""


def test_rejection_newer_than_command_means_refused_zero():
    now = time.monotonic()
    cmd = {"l": 255, "r": 255, "seq": 7, "t": now - 0.2, "ttl_ms": 300}
    rej = {"code": 1, "ref_seq": 7, "t": now - 0.15}
    out = snap(cmd, rej, now=now)
    assert (out["l"], out["r"]) == (0, 0) and out["blocked"] == "refused"


def test_obstacle_flag_zeroes_forward_but_not_reverse_or_turn():
    now = time.monotonic()
    fwd = {"l": 255, "r": 255, "seq": 1, "t": now - 0.1, "ttl_ms": 300}
    out = snap(fwd, flags=FAULT_FLAG_OBSTACLE, now=now)
    assert (out["l"], out["r"]) == (0, 0) and out["blocked"] == "obstacle"

    rev = {"l": -255, "r": -255, "seq": 2, "t": now - 0.1, "ttl_ms": 300}
    out = snap(rev, flags=FAULT_FLAG_OBSTACLE, now=now)
    assert (out["l"], out["r"]) == (-255, -255) and out["blocked"] == ""

    turn = {"l": -120, "r": 120, "seq": 3, "t": now - 0.1, "ttl_ms": 300}
    out = snap(turn, flags=FAULT_FLAG_OBSTACLE, now=now)
    assert (out["l"], out["r"]) == (-120, 120) and out["blocked"] == ""


def test_expired_lease_reports_zero_without_blocked():
    now = time.monotonic()
    cmd = {"l": 200, "r": 200, "seq": 9, "t": now - 1.0, "ttl_ms": 300}
    out = snap(cmd, now=now)
    assert (out["l"], out["r"]) == (0, 0) and out["blocked"] == ""


def test_tcp_client_tracks_command_and_wheels_rejection(monkeypatch):
    from echomaze_bridge.tcp_client import EchoMazeTcpClient

    c = EchoMazeTcpClient(host="127.0.0.1", port=5999)
    assert c.last_wheels_command() is None and c.wheels_rejection() is None

    # not connected: nothing recorded
    assert c.send_cmd_wheels(100, 100) is False
    assert c.last_wheels_command() is None

    c._connected = True
    c._socket = object()  # fake: send_message would fail on sendall; monkeypatch it
    monkeypatch.setattr(EchoMazeTcpClient, "send_message", lambda self, msg: True)
    assert c.send_cmd_wheels(120, -120, ttl_ms=400) is True
    cmd = c.last_wheels_command()
    assert (cmd["l"], cmd["r"], cmd["ttl_ms"]) == (120, -120, 400)

    # a rejection of a DIFFERENT message type is not a wheels rejection
    c._dispatch_message(int(MsgId.ERROR), 1, ErrorMsg(ref_msg_id=int(MsgId.ARM), ref_seq=1, error_code=1))
    assert c.wheels_rejection() is None

    # a CMD_WHEELS rejection is recorded
    c._dispatch_message(int(MsgId.ERROR), 2, ErrorMsg(ref_msg_id=int(MsgId.CMD_WHEELS), ref_seq=cmd["seq"], error_code=1))
    rej = c.wheels_rejection()
    assert rej["ref_seq"] == cmd["seq"] and rej["code"] == 1

    # and the snapshot flips to refused-zero with that rejection active
    out = applied_wheels_snapshot(c.last_wheels_command(), c.wheels_rejection(), 0, time.monotonic() + 0.05)
    assert (out["l"], out["r"]) == (0, 0) and out["blocked"] == "refused"
