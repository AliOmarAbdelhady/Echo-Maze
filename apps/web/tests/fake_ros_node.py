"""In-process stand-in for the ROS side of the UI bridge (the real ui_bridge fails closed without a ROS node).

Implements the call_* interface echomaze_ui_bridge.server uses for ARM / DISARM / ESTOP / wheels / realign with
firmware-like behaviour: the ACK means "transmitted", and the armed state arrives later as /robot_state telemetry
(apply_robot_state). It deliberately has NO call_autonomy, so the server keeps using its standalone autonomy
stand-in for ESCAPE / A_TO_B progress.
"""
from __future__ import annotations

import asyncio
import threading


class _Fut:
    def __init__(self, success: bool, message: str):
        self._r = type("R", (), {"success": success, "message": message})()

    def done(self):
        return True

    def result(self):
        return self._r


class FakeUiRosNode:
    def __init__(self, server_module, telemetry_lag_s: float = 0.05):
        self.server = server_module
        self.lag = telemetry_lag_s
        self.fw_state = "DISARMED"
        self.realigns = []

    def _telemetry(self, value: str):
        self.fw_state = value
        threading.Timer(self.lag, lambda: self.server.apply_robot_state(value)).start()

    def call_arm(self):
        self._telemetry("ARMED")
        return _Fut(True, "Arm command transmitted")

    def call_disarm(self):
        self._telemetry("DISARMED")
        return _Fut(True, "Disarm command transmitted")

    def call_estop(self):
        self._telemetry("FAULT_ESTOP")
        return _Fut(True, "ESTOP command transmitted")

    def call_cmd_wheels(self, left, right, ttl_ms):
        return self.fw_state == "ARMED"

    def call_realign(self, row, col, heading):
        if self.fw_state != "DISARMED":
            return _Fut(False, f"realign refused: robot state is {self.fw_state}; DISARM first, then place the robot")
        self.realigns.append((row, col, heading))
        return _Fut(True, f"placed at ({row},{col}); pick a mission")

    # The legacy /ws/maze toggle: the real brain would publish /maze/state; this fixture reuses the server's own
    # standalone progression coroutine so the legacy cockpit test keeps its SPEED_RUN -> SOLVED expectations.
    def call_maze_start(self):
        loop = self.server.state.loop
        if loop is not None:
            self._maze_future = asyncio.run_coroutine_threadsafe(
                self.server._simulate_maze_progression("WAVEFRONT"), loop)

    def call_maze_stop(self):
        fut = getattr(self, "_maze_future", None)
        if fut is not None:
            fut.cancel()
