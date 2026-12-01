"""
server.py
~~~~~~~~~
FastAPI HTTP REST & WebSocket server implementing the canonical :8080 contract.
All endpoints match the schemas in tests/contract/schemas/ exactly.
Crucial guarantees:
- NO async locks held across awaits (fixes router deadlock regression).
- Immediate PWM zeroing upon /api/disarm.
- 20 Hz +- 25% cadence on /ws/telemetry.
- Multi-client streaming support.
- 4xx rejection for malformed JSON and type mismatches.
"""

from __future__ import annotations
import asyncio
from contextlib import asynccontextmanager
import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Set

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, status, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, Field

from echomaze_ui_bridge.assistant_llm import ask_assistant
from echomaze_ui_bridge.assistant_agent import (
    agent_turn, agent_confirm, agent_sessions_snapshot, agent_compact,
    note_stage_transition, note_coverage,
)

# Application State (Thread-safe shared state)
class BridgeState:
    def __init__(self):
        self.source = "SIMULATION"
        self.port = "127.0.0.1:5000"
        self.baud_rate = 115200
        self.connected = True
        self.armed = False
        self.state_hold = None            # (value, until_monotonic): API command ACK shown at once, stale telemetry ignored
        self.robot_state = "DISARMED"   # firmware truth: DISARMED|ARMED|FAULT_LINK|FAULT_SENSOR|FAULT_ESTOP
        self.maze_active = False
        self.telemetry_rate_hz = 20.0

        # Telemetry values
        self.start_time = time.time()
        self.ack_count = 0
        self.ticks_l = 0
        self.ticks_r = 0
        self.front_range_mm = 350
        self.left_range_mm = 420
        self.right_range_mm = 380
        self.pwm_l = 0
        self.pwm_r = 0
        # Firmware-APPLIED wheels PWM (from the bridge's /manual_wheels; None when the
        # bridge predates the topic -> fall back to the requested values). The UI must
        # show what the motors ACTUALLY do; requested-as-applied hid the wedge refusal
        # (HUD "255/255" while the firmware held the motors at 0; 2026-11-18).
        self.pwm_applied = None                # {"l","r","blocked","age_ms"} or None
        self.pwm_source = "requested"
        self.manual_blocked = ""
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.battery_mv = 7400
        self.battery_pct = 85.0

        # Maze telemetry
        self.maze_stage = "IDLE"
        self.turns_count = 0
        self.net_turn_degrees = 0
        self.explored_percent = 0.0
        self.maze_sim_task = None
        self.map_payload = None

        # Lease arbitration
        self.current_lease: Optional[Dict[str, Any]] = None
        self.teleop_command_expires_at_ms = 0
        self.teleop_command_generation = 0

        # WebSocket broadcaster sets
        self.telemetry_clients: Set[WebSocket] = set()
        self.maze_clients: Set[WebSocket] = set()
        self.map_clients: Set[WebSocket] = set()

        # Owner modes (additive): mode = MANUAL | ESCAPE | A_TO_B
        self.autonomy_mode = "MANUAL"
        self.autonomy_stage = "IDLE"          # IDLE | ESCAPING | NAVIGATING | ESCAPED | ARRIVED | FAULT
        self.autonomy_goal: Optional[Dict[str, int]] = None
        self.autonomy_fault_reason = ""
        self.autonomy_exit: Optional[Dict[str, Any]] = None
        self.autonomy_scan: Optional[Dict[str, Any]] = None
        self.autonomy_scan_path: Optional[List[Dict[str, int]]] = None
        self.autonomy_decisions: List[Dict[str, Any]] = []
        self.autonomy_last_decision: Optional[Dict[str, Any]] = None
        # What part of the maze the robot is in (brain /maze/state "maze_parts", echomaze_brain.core.maze_parts):
        # None until the brain published it. The agent's get_maze_parts tool reads it.
        self.maze_parts: Optional[Dict[str, Any]] = None
        # Advisory block of the brain's completion-prior shadow (only while the brain's ml_completion_shadow is on).
        self.ml_completion_shadow: Optional[Dict[str, Any]] = None
        self.pose_row = 0
        self.pose_col = 0
        self.pose_heading = 0                 # 0=N 1=E 2=S 3=W
        self.pose_inside_maze = True
        self.pose_provisional = False
        self.pose_known = True                # brain: belief cell still trusted after manual driving
        self.maze_rows = 8                    # authoritative values arrive from the brain (/maze/state "maze")
        self.maze_cols = 8
        self.cell_size_m = 0.35
        self.cell_pitch_m = 0.365            # R6: centre-to-centre pitch (geometry uses this, not the inner size)
        self.autonomy_sim_task = None
        self.loop = None                      # uvicorn event loop (for ROS-thread -> WS broadcasts)

        # Brain self-diagnostics surfaced to the UI (belief corrections by the range ruler, realigns, frame state)
        self.brain_diagnostics: Dict[str, Any] = {"travel_corrections": 0, "travel_unverified": 0,
                                                  "front_check_failures": 0, "realign_count": 0,
                                                  "heading_frame_valid": True}

        # ROS 2 node reference (optional, when running in ROS graph)
        self.ros_node = None

        # Sim-only ground-truth pose (filled by ui_bridge_node._on_sim_odom
        # from the Gazebo-bridged /odom). None on a real robot -> the
        # /api/sim/pose endpoint reports unavailable and the web hides its
        # "Use simulator position" button (owner item 8, 2026-11-18).
        self.sim_pose = None
        self.sim_clock_t = None


state = BridgeState()


@asynccontextmanager
async def lifespan(app: FastAPI):
    state.loop = asyncio.get_running_loop()
    yield


app = FastAPI(title="EchoMaze UI Bridge", version="1.0.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


# --- Error handlers for 4xx contract ---
@app.exception_handler(RequestValidationError)
async def validation_exception_handler(request, exc):
    return JSONResponse(status_code=400, content={"detail": "Bad Request or Validation Error"})


# --- Pydantic Request Models ---
class ModeSetRequest(BaseModel):
    source: str
    port: Optional[str] = None


class TeleopRequest(BaseModel):
    vx: float
    wz: float
    client_id: Optional[str] = None
    ttl_ms: int = Field(default=300, ge=1, le=5000)


class NavRequest(BaseModel):
    id: str
    x: float
    y: float
    theta: float


class MazeRequest(BaseModel):
    algorithm: str = "WAVEFRONT"
    active: bool


class LeaseAcquireRequest(BaseModel):
    client_id: str
    duration_ms: int = 1500


class LeaseReleaseRequest(BaseModel):
    client_id: str


class GoalCell(BaseModel):
    row: int
    col: int


class AutonomyRequest(BaseModel):
    mode: str
    goal_cell: Optional[GoalCell] = None


class RealignRequest(BaseModel):
    start_row: int
    start_col: int
    start_heading: int       # 0=N 1=E 2=S 3=W: the direction the robot faces at the next ARM


AUTONOMY_MODES = ("ESCAPE", "A_TO_B", "MANUAL", "SCAN")
HEADING_LABELS = ("N", "E", "S", "W")
RUNNING_STAGES = ("EXPLORING", "ESCAPING", "NAVIGATING", "RETURNING", "SPEED_RUN", "SCANNING")


class MazeSolveRequest(BaseModel):
    start: Dict[str, float]
    goal: Dict[str, float]
    algorithm: str = "WAVEFRONT"


class AssistantAskRequest(BaseModel):
    question: str = Field(..., max_length=1000)
    locale: Optional[str] = "en-US"


class AssistantTurnRequest(BaseModel):
    text: str = Field(..., max_length=1000)
    locale: Optional[str] = "en-US"
    client_id: Optional[str] = None


class AssistantConfirmRequest(BaseModel):
    decision: str                      # "confirm" | "cancel"
    token: Optional[str] = None
    locale: Optional[str] = "en-US"
    client_id: Optional[str] = None


# --- HTTP REST Endpoints ---

@app.post("/api/assistant/ask")
async def post_assistant_ask(req: AssistantAskRequest, request: Request):
    client_ip = request.client.host if request.client else "127.0.0.1"
    return await ask_assistant(req.question, req.locale, state, client_ip)


@app.post("/api/assistant/turn")
async def post_assistant_turn(req: AssistantTurnRequest, request: Request):
    """One agent turn: deterministic stop fast path -> parser -> LLM tool loop.
    The reply carries the session snapshot (pending plan/arm, tool log) for the
    action cards."""
    client_ip = request.client.host if request.client else "127.0.0.1"
    client_id = (req.client_id or f"ip_{client_ip}").strip() or f"ip_{client_ip}"
    return await agent_turn(req.text, req.locale, state, client_id)


@app.post("/api/assistant/confirm")
async def post_assistant_confirm(req: AssistantConfirmRequest, request: Request):
    """Owner's single tap: confirm or cancel a pending plan / arm proposal."""
    client_ip = request.client.host if request.client else "127.0.0.1"
    client_id = (req.client_id or f"ip_{client_ip}").strip() or f"ip_{client_ip}"
    decision = (req.decision or "").strip().lower()
    if decision not in ("confirm", "cancel"):
        raise HTTPException(status_code=400, detail="decision must be 'confirm' or 'cancel'.")
    return await agent_confirm(decision, req.token, state, client_id, req.locale)


@app.get("/api/assistant/state")
async def get_assistant_state():
    """Polled by the panels while an action runs: sessions, pending cards, tool log."""
    return {"sessions": agent_sessions_snapshot()}


@app.get("/api/status")
async def get_status():
    applied = state.pwm_applied
    if applied is not None:
        pwm_l = applied["l"] if state.armed else 0
        pwm_r = applied["r"] if state.armed else 0
        manual_blocked = applied.get("blocked", "") if state.armed else ""
    else:
        pwm_l = state.pwm_l if state.armed else 0
        pwm_r = state.pwm_r if state.armed else 0
        manual_blocked = ""
    return {
        "source": state.source,
        "port": state.port,
        "baud_rate": state.baud_rate,
        "connected": state.connected,
        "armed": state.armed,
        "robot_state": state.robot_state,
        "maze_active": state.maze_active,
        "telemetry_rate_hz": state.telemetry_rate_hz,
        # Honest manual wheels (design decision 2026-11-18): pwm_l/pwm_r are the
        # firmware-APPLIED values, pwm_source says which, manual_blocked ("refused" |
        # "obstacle") says why forward does nothing. Mirror these in mobile.
        "pwm_l": pwm_l,
        "pwm_r": pwm_r,
        "pwm_source": "firmware_applied" if applied is not None else "requested",
        "manual_blocked": manual_blocked,
    }


@app.post("/api/arm")
async def post_arm():
    if not state.ros_node or not hasattr(state.ros_node, "call_arm"):
        state.armed = False
        state.robot_state = "DISARMED"
        state.state_hold = None
        raise HTTPException(
            status_code=503,
            detail="Bridge ROS node absent; ARM command cannot be delivered to vehicle",
        )

    try:
        arm_future = state.ros_node.call_arm()
        if arm_future is None:
            state.armed = False
            state.robot_state = "DISARMED"
            state.state_hold = None
            raise HTTPException(status_code=503, detail="ARM service unavailable; check the robot bridge connection")
        deadline = time.monotonic() + 3.0
        while not arm_future.done() and time.monotonic() < deadline:
            await asyncio.sleep(0.01)
        if not arm_future.done():
            state.armed = False
            state.robot_state = "DISARMED"
            state.state_hold = None
            raise HTTPException(status_code=504, detail="Timed out waiting for compatible firmware ARM response")
        response = arm_future.result()
        if not response.success:
            state.armed = False
            state.robot_state = "DISARMED"
            state.state_hold = None
            raise HTTPException(status_code=409, detail=response.message)
    except HTTPException:
        raise
    except Exception as exc:
        state.armed = False
        state.robot_state = "DISARMED"
        state.state_hold = None
        raise HTTPException(status_code=503, detail=f"ARM command failed: {exc}") from exc

    # APPS008: Transmission success is NOT confirmation of armed state.
    # Do NOT set state_hold or force state.armed = True prematurely without actual firmware telemetry.
    return {
        "status": "OK",
        "transmitted": True,
        "message": response.message,
        "firmware_state": state.robot_state,
        "armed": state.armed,
    }


@app.post("/api/disarm")
async def post_disarm():
    # CRITICAL: Local inhibition and immediate PWM zeroing must never be bypassed
    _stop_motion()
    state.armed = False
    state.robot_state = "DISARMED"
    state.state_hold = ("DISARMED", time.monotonic() + 1.0)

    if not state.ros_node or not hasattr(state.ros_node, "call_disarm"):
        raise HTTPException(
            status_code=503,
            detail="Bridge ROS node absent; DISARM command not delivered to vehicle",
        )

    try:
        fut = state.ros_node.call_disarm()
        if fut is None:
            raise HTTPException(status_code=503, detail="DISARM service unavailable; check bridge connection")
        deadline = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < deadline:
            await asyncio.sleep(0.01)
        if not fut.done():
            raise HTTPException(status_code=504, detail="Timed out waiting for DISARM confirmation from bridge")
        res = fut.result()
        if not res.success:
            raise HTTPException(status_code=503, detail=f"DISARM command rejected: {res.message}")
    except HTTPException:
        raise
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"DISARM command failed: {exc}") from exc

    return {
        "status": "OK",
        "transmitted": True,
        "local_stopped": True,
        "firmware_state": state.robot_state,
        "armed": False,
    }


@app.post("/api/estop")
async def post_estop():
    # CRITICAL: Local safety latch and immediate PWM zeroing must never be bypassed
    _stop_motion()
    state.armed = False
    state.robot_state = "FAULT_ESTOP"
    state.state_hold = ("FAULT_ESTOP", time.monotonic() + 1.0)

    if not state.ros_node or not hasattr(state.ros_node, "call_estop"):
        raise HTTPException(
            status_code=503,
            detail="Bridge ROS node absent; ESTOP command not delivered to vehicle",
        )

    try:
        fut = state.ros_node.call_estop()
        if fut is None:
            raise HTTPException(status_code=503, detail="ESTOP service unavailable; check bridge connection")
        deadline = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < deadline:
            await asyncio.sleep(0.01)
        if not fut.done():
            raise HTTPException(status_code=504, detail="Timed out waiting for ESTOP confirmation from bridge")
        res = fut.result()
        if not res.success:
            raise HTTPException(status_code=503, detail=f"ESTOP command rejected: {res.message}")
    except HTTPException:
        raise
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"ESTOP command failed: {exc}") from exc

    return {
        "status": "OK",
        "transmitted": True,
        "local_stopped": True,
        "firmware_state": state.robot_state,
        "estopped": True,
        "armed": False,
    }


@app.post("/api/mode/toggle")
async def post_mode_toggle():
    # Toggle source
    state.source = "REAL_HARDWARE" if state.source == "SIMULATION" else "SIMULATION"
    return await get_status()


@app.post("/api/mode")
async def post_mode(req: ModeSetRequest):
    # CRITICAL: NO lock held across awaits to avoid deadlocks
    state.source = req.source
    if req.port is not None:
        state.port = req.port
    return await get_status()


@app.get("/api/map")
async def get_map():
    if state.map_payload is not None:
        return state.map_payload
    width = 80
    height = 80
    resolution = 0.05
    data = [0] * (width * height)
    return {
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": {"x": 0.0, "y": 0.0, "theta": 0.0},
        "data": data,
        "stats": {
            "total_cells": width * height,
            "free_cells": width * height,
            "occupied_cells": 0,
            "unknown_cells": 0,
        },
    }


@app.get("/api/maze/heatmap")
async def get_heatmap():
    width = 80
    height = 80
    resolution = 0.05
    data = [0.0] * (width * height)
    return {
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": {"x": 0.0, "y": 0.0, "theta": 0.0},
        "max_potential": 100.0,
        "data": data,
    }


@app.post("/api/maze/solve")
async def post_maze_solve(req: MazeSolveRequest):
    gx = req.goal.get("x", 1.0)
    gy = req.goal.get("y", 1.0)
    sx = req.start.get("x", 0.0)
    sy = req.start.get("y", 0.0)
    dist = math.hypot(gx - sx, gy - sy)
    state.maze_stage = "SOLVED"
    _broadcast_maze(req.algorithm, "SOLVED")
    return {
        "status": "SOLVED",
        "algorithm": req.algorithm,
        "path_grid": [[0, 0], [1, 1]],
        "path_world": [[sx, sy], [gx, gy]],
        "path_length": 2,
        "distance_meters": dist,
        "goal": {"x": gx, "y": gy},
        "frontiers_count": 0,
    }


@app.post("/api/teleop/acquire")
async def post_teleop_acquire(req: LeaseAcquireRequest):
    now_ms = int(time.time() * 1000)
    # Check existing lease
    if state.current_lease is not None:
        if now_ms < state.current_lease["expires_at_ms"]:
            if state.current_lease["client_id"] != req.client_id:
                # 409 Conflict: another client holds an unexpired lease
                return JSONResponse(
                    status_code=409,
                    content={
                        "granted": False,
                        "lease": None,
                        "current_owner": state.current_lease["client_id"],
                    },
                )

    # Clamp duration to 100..5000 ms
    clamped_dur = max(100, min(5000, req.duration_ms))
    lease = {
        "client_id": req.client_id,
        "acquired_at_ms": now_ms,
        "expires_at_ms": now_ms + clamped_dur,
        "active": True,
    }
    state.current_lease = lease
    asyncio.create_task(_expire_lease(req.client_id, lease["expires_at_ms"]))
    return {
        "granted": True,
        "lease": lease,
        "current_owner": req.client_id,
    }


@app.post("/api/teleop/release")
async def post_teleop_release(req: LeaseReleaseRequest):
    if state.current_lease is not None:
        if state.current_lease["client_id"] == req.client_id:
            state.current_lease = None
            _stop_motion()
    return {"status": "OK"}


@app.get("/api/teleop/lease")
async def get_teleop_lease():
    now_ms = int(time.time() * 1000)
    if state.current_lease is not None:
        if now_ms < state.current_lease["expires_at_ms"]:
            return state.current_lease
        else:
            state.current_lease = None
    return None


async def _apply_teleop(vx: float, wz: float, client_id: Optional[str], ttl_ms: int) -> Dict[str, Any]:
    """Single teleop path for REST and WebSocket: lease check -> PWM -> CMD_WHEELS(ttl) -> firmware.
    Nothing here ever publishes /cmd_vel: motion always goes bridge -> TCP -> firmware."""
    now_ms = int(time.time() * 1000)
    lease = state.current_lease
    if lease is not None and now_ms >= lease["expires_at_ms"]:
        state.current_lease = None
        lease = None
    if lease is not None and client_id != lease["client_id"]:
        raise HTTPException(status_code=409, detail="An active teleop lease is required")
    if client_id is not None and (lease is None or client_id != lease["client_id"]):
        raise HTTPException(status_code=409, detail="Teleop lease expired or does not belong to this client")

    if state.autonomy_stage == "SCAN_STOPPING" and (vx != 0.0 or wz != 0.0):
        raise HTTPException(status_code=409, detail="Scan stop in progress. Manual movement is blocked until safe pause.")

    # Manual input always takes over from a running autonomous mode.
    if (vx != 0.0 or wz != 0.0) and state.autonomy_mode != "MANUAL" and state.autonomy_stage in RUNNING_STAGES:
        await post_autonomy_start(AutonomyRequest(mode="MANUAL"))

    wheel_track = 0.16
    v_l = vx - wz * (wheel_track * 0.5)
    v_r = vx + wz * (wheel_track * 0.5)
    pwm_l = int(max(-255, min(255, (v_l / 0.5) * 255.0)))
    pwm_r = int(max(-255, min(255, (v_r / 0.5) * 255.0)))

    if state.armed:
        state.pwm_l = pwm_l
        state.pwm_r = pwm_r
    else:
        pwm_l = 0
        pwm_r = 0

    if lease is not None:
        ttl_ms = min(ttl_ms, max(1, lease["expires_at_ms"] - now_ms))
    state.teleop_command_generation += 1
    command_generation = state.teleop_command_generation
    state.teleop_command_expires_at_ms = now_ms + ttl_ms
    if state.ros_node and hasattr(state.ros_node, "call_cmd_wheels"):
        try:
            state.ros_node.call_cmd_wheels(pwm_l, pwm_r, ttl_ms)
        except Exception:
            pass
    asyncio.create_task(_expire_motion(command_generation, state.teleop_command_expires_at_ms))

    return {
        "status": "OK",
        "pwm_l": pwm_l,
        "pwm_r": pwm_r,
        "applied": {"pwm_left": pwm_l, "pwm_right": pwm_r},
    }


@app.post("/ws/teleop")
async def post_ws_teleop(req: TeleopRequest):
    return await _apply_teleop(req.vx, req.wz, req.client_id, req.ttl_ms)


def _stop_motion():
    state.pwm_l = 0
    state.pwm_r = 0
    state.teleop_command_generation += 1
    state.teleop_command_expires_at_ms = 0
    if state.ros_node and hasattr(state.ros_node, "call_cmd_wheels"):
        try:
            state.ros_node.call_cmd_wheels(0, 0, 0)
        except Exception:
            pass


async def _expire_motion(generation: int, expires_at_ms: int):
    await asyncio.sleep(max(0, (expires_at_ms - int(time.time() * 1000)) / 1000))
    if generation == state.teleop_command_generation and int(time.time() * 1000) >= expires_at_ms:
        _stop_motion()


async def _expire_lease(client_id: str, expires_at_ms: int):
    await asyncio.sleep(max(0, (expires_at_ms - int(time.time() * 1000)) / 1000))
    lease = state.current_lease
    if lease and lease["client_id"] == client_id and lease["expires_at_ms"] == expires_at_ms:
        state.current_lease = None
        _stop_motion()


def apply_robot_state(value: str) -> None:
    """Firmware state from the bridge (/robot_state). Stale telemetry that was in flight when an
    ARM/DISARM/E-STOP command was accepted is ignored for 1 s; any FAULT_* always wins at once."""
    hold = state.state_hold
    if hold is not None:
        if time.monotonic() >= hold[1] or value.startswith("FAULT") or value == hold[0]:
            state.state_hold = None
        elif value != hold[0]:
            return
    state.robot_state = value
    state.armed = (value == "ARMED")
    if not state.armed:
        state.pwm_l = 0
        state.pwm_r = 0
    if value == "FAULT_ESTOP":
        state.autonomy_stage = "FAULT"
        state.autonomy_fault_reason = "E-STOP latched: press DISARM, then PLACE ROBOT, then ARM"


def autonomy_snapshot() -> Dict[str, Any]:
    return {
        "mode": state.autonomy_mode,
        "stage": state.autonomy_stage,
        "goal": state.autonomy_goal,
        "fault_reason": state.autonomy_fault_reason,
        "exit": state.autonomy_exit,
        "pose": {
            "row": state.pose_row,
            "col": state.pose_col,
            "heading": state.pose_heading,
            "heading_label": HEADING_LABELS[state.pose_heading % 4],
            "x": state.x,
            "y": state.y,
            "theta": state.theta,
            "inside_maze": state.pose_inside_maze,
            # False after manual driving: the belief cell may be stale; the Recover/Place
            # panel must not prefill it (owner complaint + design decision, 2026-11-18).
            "pose_known": state.pose_known,
            "pose_provisional": state.pose_provisional,
        },
        "maze": {"rows": state.maze_rows, "cols": state.maze_cols, "cell_size_m": state.cell_size_m,
                 "cell_pitch_m": state.cell_pitch_m},
        "diagnostics": dict(state.brain_diagnostics),
        "scan": state.autonomy_scan,
        "scan_path": state.autonomy_scan_path,
        "decisions": state.autonomy_decisions,
        "last_decision": state.autonomy_last_decision,
        "maze_parts": state.maze_parts,
    }


def apply_brain_state(data: Dict[str, Any]) -> None:
    """Fold a brain /maze/state JSON dict into bridge state (called from the ROS thread)."""
    prev_stage = state.autonomy_stage
    state.turns_count = data.get("turns_count", state.turns_count)
    state.net_turn_degrees = data.get("net_turn_degrees", state.net_turn_degrees)
    state.explored_percent = data.get("explored_percent", state.explored_percent)
    stage = data.get("stage")
    if stage:
        if state.autonomy_stage in ("SCAN_STOPPING", "SCAN_COMPLETE") and stage == "SCANNING":
            pass
        else:
            state.autonomy_stage = stage
            state.maze_stage = stage
            state.maze_active = stage in RUNNING_STAGES or data.get("state") == "EXPLORING"
    if data.get("mode"):
        state.autonomy_mode = data["mode"]
    state.autonomy_goal = data.get("goal")
    state.autonomy_fault_reason = data.get("fault_reason", "") or ""
    state.autonomy_exit = data.get("exit")
    if "scan" in data:
        state.autonomy_scan = data["scan"]
    if "scan_path" in data:
        state.autonomy_scan_path = data["scan_path"]
    state.autonomy_decisions = list(data.get("decisions") or [])
    state.autonomy_last_decision = data.get("last_decision")
    if "maze_parts" in data:                           # absent on an older brain: the last one stays
        state.maze_parts = data.get("maze_parts")
    if "ml_completion_shadow" in data:                 # published only while the brain's completion shadow is on
        state.ml_completion_shadow = data.get("ml_completion_shadow")
    pose = data.get("pose")
    if pose:
        state.pose_row = int(pose.get("row", state.pose_row))
        state.pose_col = int(pose.get("col", state.pose_col))
        state.pose_heading = int(pose.get("heading", state.pose_heading)) % 4
        state.pose_inside_maze = bool(pose.get("inside_maze", True))
        state.x = float(pose.get("x", state.x))
        state.y = float(pose.get("y", state.y))
        state.theta = float(pose.get("theta", state.theta))
        state.pose_provisional = bool(pose.get("pose_provisional", False))
        state.pose_known = bool(pose.get("pose_known", True)) and not state.pose_provisional
    for key in ("travel_corrections", "travel_unverified", "front_check_failures", "realign_count",
                "heading_frame_valid"):
        if key in data:
            state.brain_diagnostics[key] = data[key]
    maze = data.get("maze")
    if maze:
        state.maze_rows = int(maze.get("rows", state.maze_rows))
        state.maze_cols = int(maze.get("cols", state.maze_cols))
        state.cell_size_m = float(maze.get("cell_size_m", state.cell_size_m))
        if "cell_pitch_m" in maze:                      # R6: brain reports the pitch explicitly
            state.cell_pitch_m = float(maze["cell_pitch_m"])
        elif state.cell_pitch_m <= state.cell_size_m:   # older brain: inner + wall thickness
            state.cell_pitch_m = state.cell_size_m + 0.015
    broadcast_maze_threadsafe()
    # Agent progress watcher: stage transitions and scan-coverage marks land in
    # every active assistant session as chat lines (see the assistant design).
    try:
        coverage = None
        if isinstance(state.autonomy_scan, dict):
            coverage = state.autonomy_scan.get("coverage")
        if coverage is None:
            coverage = state.explored_percent
        note_stage_transition(prev_stage, state.autonomy_stage, coverage)
        note_coverage(coverage if state.autonomy_stage == "SCANNING" else None)
    except Exception:
        pass


def broadcast_maze_threadsafe() -> None:
    loop = state.loop
    if loop is None or loop.is_closed():
        return
    try:
        loop.call_soon_threadsafe(_broadcast_maze, "MICROMOUSE", state.maze_stage)
    except RuntimeError:
        pass


async def _await_ros_future(fut, timeout_s: float = 4.0):
    """Poll a ROS future without blocking the event loop or holding any lock."""
    deadline = time.monotonic() + timeout_s
    while not fut.done() and time.monotonic() < deadline:
        await asyncio.sleep(0.02)
    return fut.result() if fut.done() else None


async def _sim_autonomy(mode: str, goal: Optional[Dict[str, int]]):
    """Standalone (no ROS) stand-in so the UI and tests work without the brain."""
    try:
        if mode == "ESCAPE":
            target = (state.maze_rows - 1, state.maze_cols - 1)
        else:
            target = (goal["row"], goal["col"])
        while (state.pose_row, state.pose_col) != target:
            await asyncio.sleep(0.15)
            if state.autonomy_mode != mode:
                return
            if state.pose_row != target[0]:
                step = 1 if target[0] > state.pose_row else -1
                state.pose_row += step
                state.pose_heading = 0 if step > 0 else 2
            elif state.pose_col != target[1]:
                step = 1 if target[1] > state.pose_col else -1
                state.pose_col += step
                state.pose_heading = 1 if step > 0 else 3
            state.x = (state.pose_col + 0.5) * state.cell_pitch_m
            state.y = (state.pose_row + 0.5) * state.cell_pitch_m
            state.theta = math.pi / 2 - state.pose_heading * math.pi / 2
            _broadcast_maze("MICROMOUSE", state.autonomy_stage)
        state.autonomy_stage = "ESCAPED" if mode == "ESCAPE" else "ARRIVED"
        state.maze_stage = state.autonomy_stage
        state.maze_active = False
        _broadcast_maze("MICROMOUSE", state.autonomy_stage)
    except asyncio.CancelledError:
        pass


@app.post("/api/autonomy/start")
async def post_autonomy_start(req: AutonomyRequest):
    """
    Additive owner-mode endpoint.
      {"mode":"ESCAPE"} | {"mode":"A_TO_B","goal_cell":{"row":r,"col":c}} | {"mode":"MANUAL"}
    A = the robot's current tracked cell. 400 with a clear message on any bad input.
    """
    mode = (req.mode or "").strip().upper()
    if state.ros_node is not None and hasattr(state.ros_node, "get_logger"):
        state.ros_node.get_logger().info(f"POST /api/autonomy/start mode={mode} goal={req.goal_cell}")
    if mode not in AUTONOMY_MODES:
        raise HTTPException(status_code=400, detail=f"Unknown mode '{req.mode}'. Use ESCAPE, A_TO_B, MANUAL or SCAN.")
    if state.autonomy_stage == "SCAN_STOPPING":
        raise HTTPException(status_code=409, detail="Scan stop in progress. Cannot start autonomy until safely paused.")
    if mode == "SCAN" and (state.ros_node is None or not hasattr(state.ros_node, "call_autonomy")):
        raise HTTPException(status_code=503, detail="Brain /autonomy/set service is not available.")
    goal = None
    if mode == "A_TO_B":
        if req.goal_cell is None:
            raise HTTPException(status_code=400, detail="A_TO_B requires goal_cell {row, col}.")
        goal = {"row": req.goal_cell.row, "col": req.goal_cell.col}
        if not (0 <= goal["row"] < state.maze_rows and 0 <= goal["col"] < state.maze_cols):
            raise HTTPException(
                status_code=400,
                detail=f"goal_cell ({goal['row']},{goal['col']}) is outside the {state.maze_rows}x{state.maze_cols} maze "
                       f"(row 0..{state.maze_rows - 1}, col 0..{state.maze_cols - 1}).",
            )
    if mode != "MANUAL" and not state.armed:
        raise HTTPException(status_code=409, detail="Robot is not ARMED. Arm it before starting an autonomous mode.")

    if state.autonomy_sim_task and not state.autonomy_sim_task.done():
        state.autonomy_sim_task.cancel()
    state.current_lease = None if mode != "MANUAL" else state.current_lease
    if mode != "MANUAL":
        _stop_motion()

    if state.ros_node is not None and hasattr(state.ros_node, "call_autonomy"):
        fut = state.ros_node.call_autonomy(mode, goal["row"] if goal else 0, goal["col"] if goal else 0)
        if fut is None:
            raise HTTPException(status_code=503, detail="Brain /autonomy/set service is not available.")
        res = await _await_ros_future(fut)
        if res is None:
            raise HTTPException(status_code=504, detail="Brain did not answer /autonomy/set in time.")
        if not res.success:
            raise HTTPException(status_code=400, detail=res.message)
        message = res.message
        state.autonomy_mode = mode
        state.autonomy_goal = goal
        state.autonomy_fault_reason = ""
        if mode == "MANUAL":
            state.autonomy_stage = "IDLE"
        elif mode == "SCAN":
            if "already complete" in res.message.lower() or res.message == "SCAN_COMPLETE":
                state.autonomy_stage = "SCAN_COMPLETE"
            elif state.autonomy_stage in ("SCAN_COMPLETE", "FAULT"):
                pass
            else:
                state.autonomy_stage = "SCANNING"
        else:
            state.autonomy_stage = "ESCAPING" if mode == "ESCAPE" else "NAVIGATING"
    else:
        state.autonomy_mode = mode
        state.autonomy_goal = goal
        state.autonomy_fault_reason = ""
        state.autonomy_exit = None
        if mode == "MANUAL":
            state.autonomy_stage = "IDLE"
            message = "Manual control"
        else:
            state.autonomy_stage = "ESCAPING" if mode == "ESCAPE" else "NAVIGATING"
            state.autonomy_sim_task = asyncio.create_task(_sim_autonomy(mode, goal))
            message = f"{mode} started (simulated, no brain attached)"
    state.maze_stage = state.autonomy_stage
    state.maze_active = state.autonomy_stage in RUNNING_STAGES
    _broadcast_maze("MICROMOUSE", state.maze_stage)
    return {"status": "ACCEPTED", "message": message, **autonomy_snapshot()}


@app.post("/api/autonomy/stop")
async def post_autonomy_stop():
    """
    Bodyless POST /api/autonomy/stop requests a scan pause and awaits ack.
    Sends internal /autonomy/set mode SCAN_STOP.
    Refuses absent brain. Never disarms or E-STOPs.
    """
    if state.ros_node is None or not hasattr(state.ros_node, "call_autonomy"):
        raise HTTPException(status_code=503, detail="Brain /autonomy/set service is not available.")
    fut = state.ros_node.call_autonomy("SCAN_STOP", 0, 0)
    if fut is None:
        raise HTTPException(status_code=503, detail="Brain /autonomy/set service is not available.")
    res = await _await_ros_future(fut)
    if res is None:
        raise HTTPException(status_code=504, detail="Brain did not answer /autonomy/set in time.")
    if not res.success:
        raise HTTPException(status_code=400, detail=res.message)
    if state.autonomy_stage in ("SCAN_PAUSED", "FAULT"):
        pass
    elif res.message in ("SCAN_STOPPING", "SCAN_PAUSED"):
        state.autonomy_stage = res.message
        state.maze_stage = res.message
    else:
        state.autonomy_stage = "SCAN_STOPPING"
        state.maze_stage = "SCAN_STOPPING"
    _broadcast_maze("MICROMOUSE", state.maze_stage)
    return {"status": "ACCEPTED", "message": res.message, **autonomy_snapshot()}


@app.get("/api/autonomy")
async def get_autonomy():
    return autonomy_snapshot()


@app.get("/api/sim/pose")
async def get_sim_pose():
    """Sim-only ground truth for Recover's "Use simulator position" (owner item 8).

    Serves the latest Gazebo GROUND-TRUTH pose (the /tf stream of the pose
    publisher /world/echomaze_world/dynamic_pose/info, model frame
    "echomaze_robot" - never /odom, which drifts under braking; fixer #8,
    2026-11-18) converted to the maze grid using the brain-reported geometry
    (state.maze_rows/cols/cell_size_m). Always 200:
    `available: false` with a reason when there is no fresh sim pose (real
    robot, or sim not publishing yet) - the caller treats that as "hide the
    button", never as an error. Stale beyond 3 s = unavailable (a paused sim
    must not hand out a frozen position as current)."""
    import math as _math
    p = getattr(state, "sim_pose", None)
    if not p:
        return {"available": False, "reason": "no simulator position (real robot or sim not publishing)"}
    # Freshness = the sim /clock heartbeat (fixer #8, 2026-11-18): the ground-truth
    # publisher only fires when something MOVES, so a parked robot has an arbitrarily
    # old last pose. A fresh clock with no new pose means the robot has not moved -
    # the last pose is still the truth. A stale clock (sim paused/stopped) must not
    # hand out a frozen position as current.
    clock_t = getattr(state, "sim_clock_t", None)
    if not clock_t or time.time() - float(clock_t) > 2.0:
        return {"available": False, "reason": "simulator is paused or not publishing (clock stale)"}
    yaw_deg = _math.degrees(float(p["yaw"]))
    heading = int(round((90.0 - yaw_deg) / 90.0)) % 4
    pitch = float(state.cell_pitch_m) or 0.365    # R6: cells are laid out centre-to-centre at the pitch
    row = int(round(float(p["y"]) / pitch))
    col = int(round(float(p["x"]) / pitch))
    inside = 0 <= row < int(state.maze_rows) and 0 <= col < int(state.maze_cols)
    return {
        "available": True,
        "x": round(float(p["x"]), 4),
        "y": round(float(p["y"]), 4),
        "yaw_deg": round(yaw_deg, 2),
        "row": row,
        "col": col,
        "heading": heading,
        "heading_label": HEADING_LABELS[heading],
        "inside_maze": inside,
        "age_ms": int((time.time() - float(p["t"])) * 1000),
    }


@app.post("/api/brain/realign")
async def post_brain_realign(req: RealignRequest):
    """'Place robot': tell the brain where the robot physically stands (cell + facing at the next ARM).
    Only while DISARMED (the brain enforces it from firmware telemetry). Fails closed: 503 without a ROS
    brain, 504 on timeout, 409 when the brain refuses (not DISARMED), 400 on a bad cell/heading."""
    if not 0 <= req.start_heading <= 3:
        raise HTTPException(status_code=400, detail="start_heading must be 0=N, 1=E, 2=S or 3=W.")
    if not (0 <= req.start_row < state.maze_rows and 0 <= req.start_col < state.maze_cols):
        raise HTTPException(
            status_code=400,
            detail=f"cell ({req.start_row},{req.start_col}) is outside the {state.maze_rows}x{state.maze_cols} maze "
                   f"(row 0..{state.maze_rows - 1}, col 0..{state.maze_cols - 1}).")
    if state.armed:
        raise HTTPException(status_code=409, detail="realign refused: robot is ARMED; DISARM first, then place the robot")
    if not state.ros_node or not hasattr(state.ros_node, "call_realign"):
        raise HTTPException(status_code=503, detail="Bridge ROS node absent; the brain cannot be realigned")
    fut = state.ros_node.call_realign(req.start_row, req.start_col, req.start_heading)
    if fut is None:
        raise HTTPException(status_code=503, detail="Brain /brain/realign service is not available.")
    res = await _await_ros_future(fut, timeout_s=3.0)
    if res is None:
        raise HTTPException(status_code=504, detail="Brain did not answer /brain/realign in time.")
    if not res.success:
        raise HTTPException(status_code=409 if "DISARM" in res.message else 400, detail=res.message)
    state.pose_row, state.pose_col, state.pose_heading = req.start_row, req.start_col, req.start_heading
    state.pose_known = True   # the owner just declared where the robot stands
    state.pose_provisional = False
    state.autonomy_mode, state.autonomy_stage, state.autonomy_fault_reason = "MANUAL", "IDLE", ""
    return {"status": "OK", "message": res.message, **autonomy_snapshot()}


@app.post("/ws/nav", status_code=status.HTTP_202_ACCEPTED)
async def post_ws_nav(req: NavRequest):
    return {
        "id": req.id,
        "status": "ACCEPTED",
        "message": "Waypoint goal queued",
    }


def _broadcast_maze(algorithm: str = "WAVEFRONT", current_stage: str = "IDLE"):
    update_data = {
        "algorithm": algorithm,
        "state": current_stage,
        "turns_count": state.turns_count,
        "net_turn_degrees": state.net_turn_degrees,
        "explored_percent": state.explored_percent,
        "planned_path": [{"x": 0.0, "y": 0.0}, {"x": 0.5, "y": 0.5}, {"x": 1.0, "y": 1.0}] if current_stage in ("SPEED_RUN", "SOLVED") else None,
        "heatmap_max": 100.0,
        "agent": agent_compact(),
        **autonomy_snapshot(),
    }
    update_data["state"] = current_stage
    update_data["stage"] = current_stage   # legacy maze runs and brain runs share one stage field
    payload_text = json.dumps(update_data)
    for ws in list(state.maze_clients):
        try:
            asyncio.create_task(ws.send_text(payload_text))
        except Exception:
            pass


async def _simulate_maze_progression(algorithm: str):
    try:
        await asyncio.sleep(0.4)
        if not state.maze_active:
            return
        state.maze_stage = "EXPLORING"
        state.explored_percent = 50.0
        state.map_payload = _simulated_maze_map(24)
        _broadcast_maze(algorithm, "EXPLORING")

        await asyncio.sleep(0.5)
        if not state.maze_active:
            return
        state.maze_stage = "SPEED_RUN"
        state.explored_percent = 100.0
        state.map_payload = _simulated_maze_map(64)
        _broadcast_maze(algorithm, "SPEED_RUN")

        await asyncio.sleep(0.5)
        if not state.maze_active:
            return
        state.maze_stage = "SOLVED"
        state.map_payload = _simulated_maze_map(64)
        _broadcast_maze(algorithm, "SOLVED")
    except asyncio.CancelledError:
        pass


def _simulated_maze_map(occupied_cells: int):
    width = height = 8
    data = [100 if index < occupied_cells else 0 for index in range(width * height)]
    return {
        "width": width,
        "height": height,
        "resolution": 0.35,
        "origin": {"x": 0.0, "y": 0.0, "theta": 0.0},
        "data": data,
        "stats": {
            "total_cells": len(data),
            "free_cells": data.count(0),
            "occupied_cells": data.count(100),
            "unknown_cells": 0,
        },
    }


@app.post("/ws/maze")
async def post_ws_maze(req: MazeRequest):
    state.maze_active = req.active
    state.maze_stage = "EXPLORING" if req.active else "IDLE"
    if not req.active:
        state.explored_percent = 0.0
        if state.maze_sim_task and not state.maze_sim_task.done():
            state.maze_sim_task.cancel()
        if state.ros_node and hasattr(state.ros_node, "call_maze_stop"):
            state.ros_node.call_maze_stop()
    else:
        if state.ros_node is None:
            if state.maze_sim_task and not state.maze_sim_task.done():
                state.maze_sim_task.cancel()
            state.maze_sim_task = asyncio.create_task(_simulate_maze_progression(req.algorithm))
        elif hasattr(state.ros_node, "call_maze_start"):
            state.ros_node.call_maze_start()

    _broadcast_maze(req.algorithm, state.maze_stage)

    return {
        "algorithm": req.algorithm,
        "active": req.active,
        "state": state.maze_stage,
    }


# --- WebSocket Endpoints ---

def build_telemetry_frame() -> Dict[str, Any]:
    """One /ws/telemetry frame. pwm_l/pwm_r are the firmware-APPLIED values when the
    bridge publishes /manual_wheels (pwm_source="firmware_applied"); the requested
    values are only a fallback for pre-2026-11-18 bridges. manual_blocked ("refused"
    or "obstacle") explains a forward refusal so the UI can say WHY forward does
    nothing instead of showing the requested PWM as if applied (design decision)."""
    applied = state.pwm_applied
    if applied is not None:
        pwm_l = applied["l"] if state.armed else 0
        pwm_r = applied["r"] if state.armed else 0
        pwm_source = "firmware_applied"
        manual_blocked = applied.get("blocked", "") if state.armed else ""
    else:
        pwm_l = state.pwm_l if state.armed else 0
        pwm_r = state.pwm_r if state.armed else 0
        pwm_source = "requested"
        manual_blocked = ""
    state.manual_blocked = manual_blocked
    return {
        "ms": int((time.time() - state.start_time) * 1000),
        "ack": state.ack_count,
        "state": state.robot_state,
        "ticks_l": state.ticks_l,
        "ticks_r": state.ticks_r,
        "range_mm": state.front_range_mm,
        "left_range_mm": state.left_range_mm,
        "right_range_mm": state.right_range_mm,
        "valid": True,
        "fault": 0,
        "pwm_l": pwm_l,
        "pwm_r": pwm_r,
        "pwm_source": pwm_source,
        "manual_blocked": manual_blocked,
        "x": state.x,
        "y": state.y,
        "theta": state.theta,
        "battery_mv": state.battery_mv,
        "battery_pct": state.battery_pct,
        "wheel_slip": False,
        "pose": autonomy_snapshot()["pose"],
        "autonomy": autonomy_snapshot(),
    }


@app.websocket("/ws/telemetry")
async def ws_telemetry(websocket: WebSocket):
    await websocket.accept()
    state.telemetry_clients.add(websocket)
    try:
        # Cadence: 20 Hz (50 ms interval)
        while True:
            state.ack_count = (state.ack_count + 1) & 0xFFFFFFFF
            await websocket.send_text(json.dumps(build_telemetry_frame()))
            await asyncio.sleep(0.050)
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
    finally:
        state.telemetry_clients.discard(websocket)


@app.websocket("/ws/teleop")
async def ws_teleop(websocket: WebSocket):
    """Same lease + TTL rules as POST /ws/teleop; errors are returned as {"error", "status"} frames."""
    await websocket.accept()
    try:
        while True:
            msg = await websocket.receive_text()
            try:
                cmd = json.loads(msg)
                vx = float(cmd.get("vx", 0.0))
                wz = float(cmd.get("wz", 0.0))
                ttl_ms = int(cmd.get("ttl_ms", 300))
                if not 1 <= ttl_ms <= 5000:
                    raise ValueError("ttl_ms must be 1..5000")
                client_id = cmd.get("client_id")
                if client_id is not None:
                    client_id = str(client_id)
            except (ValueError, TypeError, AttributeError) as exc:
                await websocket.send_text(json.dumps({"error": f"bad teleop frame: {exc}", "status": 400}))
                continue
            try:
                result = await _apply_teleop(vx, wz, client_id, ttl_ms)
                await websocket.send_text(json.dumps(result))
            except HTTPException as exc:
                await websocket.send_text(json.dumps({"error": exc.detail, "status": exc.status_code}))
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass


@app.websocket("/ws/maze")
async def ws_maze(websocket: WebSocket):
    await websocket.accept()
    state.maze_clients.add(websocket)
    try:
        # Send initial state update
        init_update = {
            "algorithm": "WAVEFRONT",
            "state": "EXPLORING" if state.maze_active else "IDLE",
            "turns_count": state.turns_count,
            "net_turn_degrees": state.net_turn_degrees,
            "explored_percent": state.explored_percent,
            "planned_path": None,
            "heatmap_max": 100.0,
            "agent": agent_compact(),
            **autonomy_snapshot(),
        }
        init_update["stage"] = state.maze_stage
        await websocket.send_text(json.dumps(init_update))
        while True:
            try:
                # Receive occasionally so a clean client close becomes visible
                # even when no maze update is being broadcast.
                await asyncio.wait_for(websocket.receive_text(), timeout=1.0)
            except asyncio.TimeoutError:
                continue
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
    finally:
        state.maze_clients.discard(websocket)


@app.websocket("/ws/map")
async def ws_map(websocket: WebSocket):
    await websocket.accept()
    state.map_clients.add(websocket)
    try:
        width = 80
        height = 80
        resolution = 0.05
        init_map = state.map_payload or {
            "width": width,
            "height": height,
            "resolution": resolution,
            "origin": {"x": 0.0, "y": 0.0, "theta": 0.0},
            "data": [0] * (width * height),
            "stats": {
                "total_cells": width * height,
                "free_cells": width * height,
                "occupied_cells": 0,
                "unknown_cells": 0,
            },
        }
        await websocket.send_text(json.dumps(init_map))
        while True:
            try:
                # The map channel is otherwise outbound only; a receive wait
                # is still needed to observe client disconnects promptly.
                await asyncio.wait_for(websocket.receive_text(), timeout=1.0)
            except asyncio.TimeoutError:
                continue
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
    finally:
        state.map_clients.discard(websocket)
