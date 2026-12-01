"""Helpers for the target-mode E2E scenarios (ESCAPE / MANUAL / A->B / faults).

PLANNED apps API (the target-modes design notes, "Minimal plan").
Everything marked PLANNED is written against that plan and is skipped (or failed,
when ECHOMAZE_REQUIRE_MODES=1) until the apps worker lands it. Only this module
knows the wire shapes, so a contract change is a one-place edit.

  PLANNED  POST /api/autonomy/start  {"mode": "ESCAPE"}
  PLANNED  POST /api/autonomy/start  {"mode": "A_TO_B", "goal_cell": {"row": r, "col": c}}
           (A is the brain's current tracked cell; invalid cells -> 4xx)
  PLANNED  /maze/state stage names: ESCAPE -> ESCAPED, A_TO_B -> ARRIVED
           (COMPLETED/REACHED also accepted); failures surface as FAULT.
  EXISTING POST /api/teleop/acquire|release, POST /ws/teleop {vx,wz,client_id,ttl_ms}

Verdicts are always taken from Gazebo ground truth (dynamic_pose/info), never from
the brain's own claim: "brain says done" must imply "ground truth is there".
"""
from __future__ import annotations

import math
import os
import re
import subprocess
import time
from typing import Iterable, Optional

import httpx
import pytest

CONTAINER = "echomaze-e2e-gazebo"
WORLD = "echomaze_world"
ROBOT = "echomaze_robot"
REQUIRE_MODES = os.getenv("ECHOMAZE_REQUIRE_MODES") == "1"

ESCAPE_DONE = {"ESCAPED", "COMPLETED"}
ARRIVED_DONE = {"ARRIVED", "REACHED", "COMPLETED"}
FAILED = {"FAULT"}

_SIDE_VEC = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}


def pending(reason: str):
    """Skip a scenario whose dependency has not landed (fail it in the full run)."""
    if REQUIRE_MODES:
        pytest.fail("PENDING dependency missing (ECHOMAZE_REQUIRE_MODES=1): " + reason)
    pytest.skip("pending: " + reason)


# ---------------------------------------------------------------- ground truth
_POSE_BLOCK = re.compile(r"pose\s*\{(.*?)\n\}", re.S)


def parse_dynamic_pose(text: str, name: str = ROBOT) -> Optional[dict]:
    """Parse `gz topic -e` Pose_V text for the named model -> {x,y,yaw} (world frame)."""
    for block in re.split(r"(?m)^pose \{", text):
        if not re.search(rf'name:\s*"{re.escape(name)}"', block):
            continue

        def num(section: str, key: str, default=0.0) -> float:
            sec = re.search(rf"{section}\s*\{{([^}}]*)\}}", block)
            if not sec:
                return default
            m = re.search(rf"\b{key}:\s*(-?[0-9.eE+-]+)", sec.group(1))
            return float(m.group(1)) if m else default

        x, y = num("position", "x"), num("position", "y")
        qx, qy, qz, qw = (num("orientation", k, 1.0 if k == "w" else 0.0) for k in "xyzw")
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return {"x": x, "y": y, "yaw": yaw}
    return None


def ground_truth_pose(timeout: float = 6.0) -> dict:
    """True robot pose from Gazebo (not wheel odometry, which slips)."""
    out = subprocess.run(
        ["docker", "exec", CONTAINER, "bash", "-lc",
         f"source /opt/ros/jazzy/setup.bash; timeout 5 gz topic -e -n 1 -t /world/{WORLD}/dynamic_pose/info"],
        text=True, capture_output=True, timeout=timeout)
    pose = parse_dynamic_pose(out.stdout)
    assert pose is not None, f"no {ROBOT} pose in Gazebo dynamic_pose/info: {out.stdout[:300]!r} {out.stderr[:300]!r}"
    return pose


def cell_of(maze: dict, x: float, y: float) -> tuple[int, int]:
    """(row, col) of a world point; cell (r,c) is centred at (c*pitch, r*pitch)."""
    pitch = maze["metadata"]["cell_pitch"]
    return round(y / pitch), round(x / pitch)


def cell_centre(maze: dict, row: int, col: int) -> tuple[float, float]:
    pitch = maze["metadata"]["cell_pitch"]
    return col * pitch, row * pitch


def outside_through_exit(maze: dict, pose: dict, margin: float = 0.05) -> bool:
    """True when ground truth is beyond the outer wall plane at the exit cell."""
    meta = maze["metadata"]
    er, ec, side = meta["exit"]
    pitch = meta["cell_pitch"]
    cx, cy = cell_centre(maze, er, ec)
    dx, dy = _SIDE_VEC[side.upper()]
    along = (pose["x"] - cx) * dx + (pose["y"] - cy) * dy          # distance past the cell centre
    lateral = abs((pose["x"] - cx) * dy) + abs((pose["y"] - cy) * dx)  # offset sideways from the gap
    return along > pitch / 2 + margin and lateral < pitch / 2


def at_cell(maze: dict, pose: dict, row: int, col: int, tol: float = 0.12) -> bool:
    cx, cy = cell_centre(maze, row, col)
    return math.hypot(pose["x"] - cx, pose["y"] - cy) <= tol


def exit_arg(size: int, seed: int) -> str:
    """Deterministic exit: north wall of the top-right cell (never the start cell)."""
    return f"{size - 1},{size - 1},N"


# ------------------------------------------------------------------ autonomy API
def autonomy_post(api: httpx.Client, body: dict) -> httpx.Response:
    return api.post("/api/autonomy/start", json=body)


def require_autonomy_api(api: httpx.Client) -> None:
    """Probe the PLANNED endpoint; skip until it exists (404/405 = not landed)."""
    probe = api.post("/api/autonomy/start", json={"mode": "__probe__"})
    if probe.status_code in (404, 405):
        pending("POST /api/autonomy/start not implemented yet (apps worker, 05-target-modes-gap.md)")


def start_escape(api: httpx.Client) -> None:
    r = autonomy_post(api, {"mode": "ESCAPE"})
    assert r.status_code in (200, 202), f"ESCAPE start rejected: {r.status_code} {r.text}"


def start_a_to_b(api: httpx.Client, row: int, col: int) -> None:
    r = autonomy_post(api, {"mode": "A_TO_B", "goal_cell": {"row": row, "col": col}})
    assert r.status_code in (200, 202), f"A_TO_B start rejected: {r.status_code} {r.text}; status={api.get('/api/status').text}"


def wait_stage(watcher, done: Iterable[str], timeout: float) -> tuple[Optional[dict], list[str]]:
    """Follow /maze/state until a stage in `done` or FAULT; return (last_state, stage_history)."""
    done = set(done) | FAILED
    deadline = time.monotonic() + timeout
    latest, stages = None, []
    while time.monotonic() < deadline:
        try:
            latest = watcher.next(timeout=2)
        except AssertionError:
            continue
        st = latest.get("stage")
        if st and (not stages or stages[-1] != st):
            stages.append(st)
        if st in done:
            break
    return latest, stages


def settle(timeout: float = 3.0) -> dict:
    """Wait until the robot is physically still, then return its ground-truth pose."""
    deadline = time.monotonic() + timeout
    prev = ground_truth_pose()
    while time.monotonic() < deadline:
        time.sleep(0.4)
        cur = ground_truth_pose()
        if math.hypot(cur["x"] - prev["x"], cur["y"] - prev["y"]) < 0.003:
            return cur
        prev = cur
    return prev


# -------------------------------------------------------------------- manual keys
class KeyboardTeleop:
    """What the web app's arrow-key handler does, driven through the ui_bridge API.

    hold(): acquire/refresh the lease and POST /ws/teleop every `period` s with ttl_ms.
    release(): explicit zero + lease release (keyup / blur). Not calling release()
    models a dead tab: only the TTL stops the motors.
    """
    # 0.4 m/s -> PWM ~204. The plant has a ~25% PWM deadband (04-plant-characterization.md): 0.2 m/s
    # (PWM 102) only crawls at ~0.012 m/s, below any usable motion threshold.
    KEYS = {"ArrowUp": (0.4, 0.0), "ArrowDown": (-0.4, 0.0),
            "ArrowLeft": (0.0, 1.5), "ArrowRight": (0.0, -1.5)}

    def __init__(self, api: httpx.Client, client_id: str = "e2e-keys", ttl_ms: int = 300):
        self.api, self.client_id, self.ttl_ms = api, client_id, ttl_ms

    def _send(self, vx: float, wz: float) -> httpx.Response:
        return self.api.post("/ws/teleop", json={"vx": vx, "wz": wz,
                                                 "client_id": self.client_id, "ttl_ms": self.ttl_ms})

    def hold(self, key: str, seconds: float, period: float = 0.1) -> float:
        """Hold a key; returns the monotonic time of the LAST command sent."""
        vx, wz = self.KEYS[key]
        end, last = time.monotonic() + seconds, time.monotonic()
        while time.monotonic() < end:
            lease = self.api.post("/api/teleop/acquire", json={"client_id": self.client_id, "duration_ms": 1000})
            assert lease.status_code == 200 and lease.json()["granted"], lease.text
            r = self._send(vx, wz)
            assert r.status_code == 200, r.text
            last = time.monotonic()
            time.sleep(period)
        return last

    def release(self) -> float:
        """keyup: zero immediately, free the lease. Returns the monotonic send time."""
        t = time.monotonic()
        self._send(0.0, 0.0)
        self.api.post("/api/teleop/release", json={"client_id": self.client_id})
        return t
