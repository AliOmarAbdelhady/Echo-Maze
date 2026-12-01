"""Shutdown regression: SIGTERM/SIGINT must end ui_bridge_node cleanly (exit 0, no traceback, no signal death).

Before the fix (2026-12-01) 9/12 stops exited 1 with an uncaught ExternalShutdownException from rclpy.spin():
rclpy's own SIGTERM handler shut the context down under the spin and main() only caught KeyboardInterrupt.
"""
import os
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest

READY_MARKER = "Initializing echomaze_ui_bridge"
E2E_DOWN_GRACE_S = 3.0          # scripts/e2e_down.sh SIGKILLs after 3 s


def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.mark.parametrize("sig,delay", [
    (signal.SIGTERM, 0.0), (signal.SIGTERM, 0.5), (signal.SIGTERM, 1.0), (signal.SIGTERM, 1.5),
    (signal.SIGINT, 0.5),
])
def test_signal_exits_cleanly(sig, delay):
    env = dict(os.environ)
    env.setdefault("ROS_DOMAIN_ID", "77")
    proc = subprocess.Popen(
        [sys.executable, "-X", "faulthandler", "-c", "from echomaze_ui_bridge.ui_bridge_node import main; main()",
         "--ros-args", "-p", f"port:={_free_port()}"],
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
        assert ready.wait(30), "ui_bridge_node never started:\n" + "".join(err_lines)[-2000:]
        time.sleep(delay)
        t_sig = time.monotonic()
        proc.send_signal(sig)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pytest.fail("ui_bridge_node did not exit within 10 s of the signal")
        elapsed = time.monotonic() - t_sig
        reader.join(5)
        err = "".join(err_lines)
        assert proc.returncode == 0, f"returncode {proc.returncode} (negative = killed by that signal):\n{err[-2500:]}"
        assert "Traceback" not in err and "Fatal Python error" not in err, err[-2500:]
        assert elapsed < E2E_DOWN_GRACE_S, f"took {elapsed:.2f} s: e2e_down.sh would SIGKILL it"
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
