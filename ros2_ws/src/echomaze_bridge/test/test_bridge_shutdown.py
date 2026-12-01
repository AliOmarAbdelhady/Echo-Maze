"""SIGTERM/SIGINT: the robot must be told to stop (DISARM) and see TCP EOF within 100 ms; no traceback."""
import os
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest

from echomaze_proto.codec import decode_frame, encode_frame
from echomaze_proto.constants import MsgId
from echomaze_proto.messages import HelloAckMsg


class TimedRobot:
    def __init__(self, port):
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(1)
        self.events = []          # (t, msg_id or "EOF")
        self.conn = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        self.conn, _ = self.srv.accept()
        buf = bytearray()
        while True:
            try:
                chunk = self.conn.recv(1024)
            except OSError:
                chunk = b""
            if not chunk:
                self.events.append((time.monotonic(), "EOF"))
                return
            buf.extend(chunk)
            while b"\x00" in buf:
                i = buf.index(b"\x00")
                frame = bytes(buf[: i + 1])
                del buf[: i + 1]
                _, msg, mid, _ = decode_frame(frame)
                self.events.append((time.monotonic(), mid))
                if mid == MsgId.HELLO:
                    self.conn.sendall(encode_frame(HelloAckMsg(), seq=0))

    def ids(self):
        return [e[1] for e in self.events]


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT])
def test_signal_sends_disarm_and_closes_socket_within_100ms_without_traceback(sig):
    port = 5794
    robot = TimedRobot(port)
    env = dict(os.environ, ROS_DOMAIN_ID="97")
    proc = subprocess.Popen(
        [sys.executable, "-c", "from echomaze_bridge.bridge_node import main; main()",
         "--ros-args", "-p", "host:=127.0.0.1", "-p", f"port:={port}"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        deadline = time.time() + 15
        while time.time() < deadline and sum(1 for e in robot.events if e[1] == MsgId.HEARTBEAT) < 5:
            time.sleep(0.05)
        assert sum(1 for e in robot.events if e[1] == MsgId.HEARTBEAT) >= 5, "bridge never connected / heartbeats"
        t_sig = time.monotonic()
        proc.send_signal(sig)
        deadline = time.time() + 3
        while time.time() < deadline and robot.events[-1][1] != "EOF":
            time.sleep(0.005)
        after = [e for e in robot.events if e[0] >= t_sig]
        assert after and after[-1][1] == "EOF", f"no EOF after signal: {after}"
        t_eof = after[-1][0]
        assert t_eof - t_sig < 0.100, f"robot saw EOF {1000 * (t_eof - t_sig):.0f} ms after the signal"
        ids = [e[1] for e in after]
        assert MsgId.DISARM in ids, f"DISARM not sent before closing: {ids}"
        assert ids.index(MsgId.DISARM) < ids.index("EOF")
        # no heartbeats after the DISARM
        assert MsgId.HEARTBEAT not in ids[ids.index(MsgId.DISARM) + 1:]
        _, err = proc.communicate(timeout=10)
        assert "Traceback" not in err and "rcl_shutdown already called" not in err, err
        assert proc.returncode in (0, -signal.SIGTERM, -signal.SIGINT, 130, 143), proc.returncode
    finally:
        if proc.poll() is None:
            proc.kill()
        robot.srv.close()
