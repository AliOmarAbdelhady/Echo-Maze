#!/usr/bin/env python3
"""Drive EchoMaze firmware directly over protocol v2 for plant checks."""

from __future__ import annotations

import argparse
import random
import socket
import time

import echomaze_proto as ep


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--left", type=int, default=120, help="left PWM (-255..255)")
    parser.add_argument("--right", type=int, default=120, help="right PWM (-255..255)")
    parser.add_argument("--ttl-ms", type=int, default=300)
    parser.add_argument("--heartbeat-hz", type=float, default=10.0)
    args = parser.parse_args()

    if args.seconds <= 0 or args.heartbeat_hz <= 0:
        parser.error("--seconds and --heartbeat-hz must be positive")
    if not -255 <= args.left <= 255 or not -255 <= args.right <= 255:
        parser.error("wheel PWM values must be within -255..255")
    if not 50 <= args.ttl_ms <= 2000:
        parser.error("--ttl-ms must be within 50..2000")

    sock = socket.create_connection((args.host, args.port), timeout=3.0)
    sock.settimeout(0.02)
    stream = ep.StreamParser()
    seq = 1

    def send(message: ep.BaseMessage) -> None:
        nonlocal seq
        sock.sendall(ep.encode_frame(message, seq))
        seq = (seq + 1) & 0xFFFF

    def read_frames() -> list[tuple[int, ep.BaseMessage | None, int, bytes]]:
        try:
            data = sock.recv(4096)
        except socket.timeout:
            return []
        if not data:
            raise ConnectionError("firmware closed the TCP connection")
        frames = []
        for raw_frame in stream.feed(data):
            try:
                frames.append(ep.decode_frame(raw_frame))
            except ValueError:
                continue
        return frames

    try:
        send(ep.HelloMsg())
        hello_deadline = time.monotonic() + 2.0
        while time.monotonic() < hello_deadline:
            if any(frame[2] == int(ep.MsgId.HELLO_ACK) for frame in read_frames()):
                break
        else:
            raise TimeoutError("firmware did not return HELLO_ACK")

        session_id = random.SystemRandom().getrandbits(32)
        send(ep.ArmMsg(session_id=session_id))
        send(ep.CmdWheelsMsg(left=args.left, right=args.right, ttl_ms=args.ttl_ms))

        start = time.monotonic()
        next_heartbeat = start
        wheel_period = max(0.05, args.ttl_ms / 2000.0)
        next_wheels = start + wheel_period
        heartbeat_period = 1.0 / args.heartbeat_hz
        while time.monotonic() - start < args.seconds:
            now = time.monotonic()
            if now >= next_heartbeat:
                send(ep.HeartbeatMsg(t_ms=int((now - start) * 1000)))
                next_heartbeat += heartbeat_period
            if now >= next_wheels:
                send(ep.CmdWheelsMsg(left=args.left, right=args.right, ttl_ms=args.ttl_ms))
                next_wheels += wheel_period

            for _, message, msg_id, _ in read_frames():
                if msg_id == int(ep.MsgId.TELEMETRY) and isinstance(message, ep.TelemetryMsg):
                    print(
                        f"t={message.t_ms}ms state={message.state} "
                        f"battery={message.battery_mv}mV sonar="
                        f"({message.front_range_mm},{message.left_range_mm},{message.right_range_mm})mm"
                    )
        send(ep.DisarmMsg(reason=0))
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
