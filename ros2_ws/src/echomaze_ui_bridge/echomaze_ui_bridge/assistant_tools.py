"""
assistant_tools.py
~~~~~~~~~~~~~~~~~~
Tool registry + single executor for the Echo agent.

Every tool the agent (LLM loop OR deterministic parser) can run is declared in
TOOL_SPECS (OpenAI tool-calling format) and executed by ToolExecutor, which
calls the SAME internal functions the UI endpoints use. There is no new motor
path: cell-accurate motion goes to the brain's /agent/motion service
(AgentMotion.srv, served by echomaze_brain), which wraps the existing
/execute_primitive firmware action. All existing guards stay in force:
armed gate, lease arbitration, SCAN_STOPPING gate, mode gates, firmware
front-sonar gate. How long the gateway waits for one motion request is
derived from the primitive (motion_timeout_s): a HALT is dispatched first
and only confirmed, never waited for like a move.

Safety policy implemented here (design decision, 2026-11-23):
- While a mode is RUNNING (SCANNING/ESCAPING/NAVIGATING/...), only READ tools,
  halt, pause_scan and disarm are allowed. Everything else is refused with an
  explanation.
- move_back: the car has NO rear sonar. At most 1 cell, and only when the
  brain's map knows the edge behind the robot is OPEN and the pose is certain.
  Otherwise refuse with WHY + HOW TO FIX ("I can't see behind me; turn 180
  then go forward").
- request_arm never arms: it returns a pending-arm marker; only the
  confirm (assistant_agent) executes the arm path.
"""

from __future__ import annotations

import asyncio
import json
import logging
import re
import time
from typing import Any, Dict, List, Optional, Tuple

from .assistant_policy import MOTION_AND_MODE_TOOLS, ORIGIN_GRAMMAR, ORIGIN_LLM

logger = logging.getLogger("echomaze_ui_bridge.assistant_agent")

# AgentMotion primitive codes (mirrors brain PRIMITIVE_TYPE_MAP + the planned
# BACK_CELL=7 which the brain implements as a guarded composite; older brains
# answer FAILED and the refusal surfaces to the owner).
PRIM_FWD_CELL = 1
PRIM_TURN_L90 = 2
PRIM_TURN_R90 = 3
PRIM_TURN_180 = 4
PRIM_HALT = 5
PRIM_BACK_CELL = 7

# How long the brain's answer to one /agent/motion request may take. The derivation and the numbers live in the
# brain's echomaze_brain.core.motion_budget (the firmware's own deadlines plus the brain's waits): a FWD scales
# with its cell count, the reverse composite covers its three primitives, and a HALT is only confirmed. A brain
# without that module gets one flat conservative wait.
FALLBACK_MOTION_TIMEOUT_S = 90.0
HALT_CONFIRM_S = 2.0


def motion_timeout_s(prim: int, param: int = 0) -> float:
    """How long the gateway waits for the brain's answer to one /agent/motion request."""
    try:
        from echomaze_brain.core.motion_budget import gateway_timeout_s    # one source of truth with the brain's waits
    except Exception:
        return HALT_CONFIRM_S if prim == PRIM_HALT else FALLBACK_MOTION_TIMEOUT_S
    return gateway_timeout_s(prim, param)

RUNNING_STAGES = ("EXPLORING", "ESCAPING", "NAVIGATING", "RETURNING", "SPEED_RUN", "SCANNING")
READ_TOOLS = ("get_status", "get_map", "get_decisions", "get_maze_parts")
ALLOWED_WHILE_RUNNING = READ_TOOLS + ("halt", "pause_scan", "disarm")
AGENT_CLIENT_ID = "echo_agent"
MIN_MOTION_INTERVAL_S = 0.25

HEADING_LABELS = ("N", "E", "S", "W")
HEADING_DELTAS = {  # row/col delta per heading (0=N +row, 1=E +col, 2=S -row, 3=W -col)
    0: (1, 0), 1: (0, 1), 2: (-1, 0), 3: (0, -1),
}


def bi(en: str, ar: str) -> Dict[str, str]:
    return {"en": en, "ar": ar}


TOOL_SPECS: List[Dict[str, Any]] = [
    {"type": "function", "function": {
        "name": "get_status",
        "description": "Fresh robot snapshot: firmware state (DISARMED/ARMED/FAULT_*), armed, battery mV and %, sonars front/left/right mm, pose (row, col, heading N/E/S/W, inside_maze, pose_known), autonomy mode+stage, fault_reason, maze rows/cols, link connected. Call this BEFORE any motion when unsure, and never invent state you did not read.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "get_map",
        "description": "Map knowledge: scan coverage percent, frontier count, known-wall count, map grid size, scan stage. Use for 'how much is mapped'.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "get_decisions",
        "description": "The last brain decisions, newest last. Each one has a text explanation (why) and structured evidence (evidence): the pose and how far it is trusted, the four map edges around the robot, the sonar readings and the rule that decided. Covers scan steps, refused moves, pose recoveries and corrections, and why a run ended. Use to explain what the robot is doing and why.",
        "parameters": {"type": "object", "properties": {
            "limit": {"type": "integer", "minimum": 1, "maximum": 10, "description": "How many decisions to return (default 5)"}},
            "required": [], "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "get_maze_parts",
        "description": "What part of the maze the robot is in and the nearby structure: dead_end / corridor / corner / junction / room, a sentence describing it, plus exit candidates, the nearest frontier cells and how much of the maze is explored. Says 'unavailable' with a reason when there is no map yet, and 'unknown' when the robot's own cell is not trusted.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "move_forward",
        "description": "Drive forward exactly N maze cells (cell-accurate primitive, same firmware path the brain uses). Refused while an autonomous mode is running, while disarmed, or when the front is blocked.",
        "parameters": {"type": "object", "properties": {
            "cells": {"type": "integer", "minimum": 1, "maximum": 3, "description": "Cells to advance (1-3)"}},
            "required": ["cells"], "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "move_back",
        "description": "Drive backward at most 1 cell. The car has NO rear sonar: allowed only when the brain's map knows the edge behind the robot is OPEN and the pose is certain; otherwise refused - tell the owner to turn 180 and go forward instead.",
        "parameters": {"type": "object", "properties": {
            "cells": {"type": "integer", "minimum": 1, "maximum": 1, "default": 1}},
            "required": [], "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "turn",
        "description": "Turn in place by an exact cardinal angle: +90 = right/clockwise, -90 = left/counter-clockwise, 180 = about-face. No other angles exist on this car.",
        "parameters": {"type": "object", "properties": {
            "angle_deg": {"type": "integer", "enum": [-90, 90, 180], "description": "-90 left, +90 right, 180 turn around"}},
            "required": ["angle_deg"], "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "halt",
        "description": "Stop any agent-initiated motion immediately (HALT primitive + PWM zero). The deterministic STOP fast path also exists and always wins.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "start_scan",
        "description": "Start mapping the maze (SCAN mode). Long-running: returns immediately with stage SCANNING; watch progress with get_map.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "pause_scan",
        "description": "Pause a running scan safely (brain SCAN_STOP: finishes/parks the current move first). Does not disarm.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "start_escape",
        "description": "Start ESCAPE: drive out of the maze. Long-running; returns with stage ESCAPING.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "goto_cell",
        "description": "Autonomously navigate to a maze cell (A_TO_B). Long-running; returns with stage NAVIGATING. Cells are 0-based.",
        "parameters": {"type": "object", "properties": {
            "row": {"type": "integer", "minimum": 0, "maximum": 15},
            "col": {"type": "integer", "minimum": 0, "maximum": 15}},
            "required": ["row", "col"], "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "set_mode_manual",
        "description": "Stop autonomy and hand control to manual. Refused while a scan is mid-stop (pause first).",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "request_arm",
        "description": "PROPOSE arming the motors. Never executes by itself: shows the owner a confirmation card; only the Confirm arms. Use when motion is refused because the robot is disarmed and the owner clearly wants to drive.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "disarm",
        "description": "Disarm motors (safe direction: zeroes PWM immediately, locally first).",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
    {"type": "function", "function": {
        "name": "export_map",
        "description": "Export the current known map as a JSON file on the laptop and return its path.",
        "parameters": {"type": "object", "properties": {}, "additionalProperties": False},
    }},
]

TOOL_NAMES = tuple(spec["function"]["name"] for spec in TOOL_SPECS)


class ToolError(Exception):
    """Refusal carrying a bilingual why + how-to-fix. No motion happened."""

    def __init__(self, why: Dict[str, str], fix: Optional[Dict[str, str]] = None, code: str = "refused"):
        super().__init__(why.get("en", ""))
        self.why = why
        self.fix = fix or {}
        self.code = code


def _await_future(fut, timeout_s: float = 6.0):
    """Poll a (possibly real) ROS future without blocking anything."""
    deadline = time.monotonic() + timeout_s
    while not fut.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    return fut.result() if fut.done() else None


class ToolExecutor:
    """Executes agent tools against the live bridge state. One instance per server."""

    def __init__(self, state):
        self.state = state
        self._last_motion_t = 0.0
        self._motion_busy = False

    # --- helpers -------------------------------------------------------------

    def _running(self) -> bool:
        return self.state.autonomy_stage in RUNNING_STAGES or self.state.autonomy_stage == "SCAN_STOPPING"

    def _human_lease_active(self) -> bool:
        lease = self.state.current_lease
        if lease is None:
            return False
        if int(time.time() * 1000) >= lease.get("expires_at_ms", 0):
            return False
        return lease.get("client_id") != AGENT_CLIENT_ID

    def _gate_running_stage(self, name: str) -> None:
        if self.state.autonomy_stage in RUNNING_STAGES and name not in ALLOWED_WHILE_RUNNING:
            stage = self.state.autonomy_stage
            raise ToolError(
                bi(f"Refused: the robot is busy ({stage}). While a mode is running I can only read state, halt, pause the scan, or disarm.",
                   f"مرفوض: الروبوت مشغول ({stage}). أثناء تشغيل أي نمط أستطيع فقط قراءة الحالة أو الإيقاف أو إيقاف المسح مؤقتاً أو فصل المحركات."),
                bi("Say 'pause' first (for a scan) or 'stop' to halt the mode, then repeat the command.",
                   "قل «إيقاف مؤقت» للمسح أو «قف» لإيقاف النمط ثم أعد الطلب."),
                code="mode_running",
            )

    def _gate_motion_common(self, name: str) -> None:
        self._gate_running_stage(name)
        if self.state.autonomy_stage == "SCAN_STOPPING":
            raise ToolError(
                bi("Refused: a scan stop is in progress; movement is blocked until the robot is safely parked.",
                   "مرفوض: إيقاف المسح جارٍ الآن؛ الحركة محجوبة حتى يتوقف الروبوت بأمان."),
                bi("Wait a moment and try again.", "انتظر لحظة ثم أعد المحاولة."),
                code="scan_stopping",
            )
        if not self.state.armed:
            raise ToolError(
                bi("The car is not ready yet: it arms by itself as soon as it is connected.", "السيارة ليست جاهزة بعد: تتسلّح تلقائيًا فور اتصالها."),
                bi("Check that the car is switched on, then try again in a second.", "تأكد أن السيارة مشغّلة، ثم حاول مرة أخرى بعد ثانية."),
                code="not_armed",
            )
        if self._human_lease_active():
            raise ToolError(
                bi("Manual control is active (a teleop lease is held).", "التحكم اليدوي نشط (يوجد عقد قيادة يدوي)."),
                bi("Release the on-screen joystick/keys, then ask me again.", "اترك عصا التحكم أو المفاتيح ثم أعد الطلب."),
                code="lease_held",
            )
        if self._motion_busy:
            raise ToolError(
                bi("Another agent motion is still finishing.", "حركة أخرى من المساعد ما زالت قيد التنفيذ."),
                bi("Wait for it to finish or say 'stop'.", "انتظر انتهاءها أو قل «قف»."),
                code="agent_busy",
            )
        gap = time.monotonic() - self._last_motion_t
        if gap < MIN_MOTION_INTERVAL_S:
            time.sleep(MIN_MOTION_INTERVAL_S - gap)

    def _call_agent_motion(self, prim: int, param: int, timeout_s: Optional[float] = None) -> Dict[str, Any]:
        """One call to the brain's /agent/motion service (AgentMotion.srv).
        Returns {"success","message","ticks_traveled"}. ``timeout_s`` scales with the primitive
        (motion_timeout_s). Refusal messages from the brain are mapped to bilingual why/fix pairs by
        _map_brain_refusal."""
        node = self.state.ros_node
        if node is None or not hasattr(node, "call_agent_motion"):
            raise ToolError(
                bi("The brain motion service is not available on this robot.", "خدمة الحركة في الدماغ غير متوفرة على هذا الروبوت."),
                bi("Use the mode buttons (Scan / Escape / Go-to) for now; cell-accurate agent motion needs the brain's /agent/motion service.",
                   "استخدم أزرار الأنماط (مسح/هروب/ذهاب) حالياً؛ حركة الخلايا الدقيقة تحتاج خدمة الحركة في الدماغ."),
                code="brain_absent",
            )
        fut = node.call_agent_motion(prim, param)
        if fut is None:
            raise ToolError(
                bi("The brain motion service did not answer (service not ready).", "خدمة حركة الدماغ لم تستجب."),
                bi("Check that the brain node is running, then try again.", "تأكد من عمل عقدة الدماغ ثم أعد المحاولة."),
                code="brain_unreachable",
            )
        res = _await_future(fut, timeout_s=motion_timeout_s(prim, param) if timeout_s is None else timeout_s)
        if res is None:
            # The brain gives up on a primitive only by the firmware's own deadline, so an unanswered call here
            # means the brain is stuck or the link is down, and the car may still be moving.
            raise ToolError(
                bi("The brain did not answer that move in time, so the car may still be moving.",
                   "لم يجب الدماغ ذلك الطلب في الوقت المحدد، فقد تكون السيارة ما زالت تتحرك."),
                bi("Say 'stop' if it is moving; otherwise wait a moment and ask again.",
                   "قل «قف» إن كانت تتحرك؛ وإلا انتظر لحظة ثم أعد الطلب."),
                code="brain_timeout",
            )
        return {"success": bool(res.success), "message": getattr(res, "message", ""), "ticks": int(getattr(res, "ticks_traveled", 0))}

    @staticmethod
    def _map_brain_refusal(message: str) -> Optional[ToolError]:
        m = (message or "").lower()
        # Outcomes of a move that RAN: the brain answers success=false so that this gateway relays them. They say
        # what is no longer trusted; the fix is always to place the robot again. Checked before the classes below.
        if "heading is now uncertain" in m:
            cause = re.match(r"(?:turn did not complete|could not turn around) \(([^()]+)\)", message or "")
            why = ("A turn did not complete" + (f" ({cause.group(1)})" if cause else "")
                   + ", so I no longer know which way I'm facing. I will not start an autonomous run until I'm placed again.")
            why_ar = ("لم يكتمل اللف" + (f" ({cause.group(1)})" if cause else "")
                      + "، فلم أعد أعرف اتجاهي. لن أبدأ أي نمط ذاتي قبل أن توضعني من جديد.")
            return ToolError(
                bi(why, why_ar),
                bi("Say 'recover', or tap the car's square under Place the car (tap again to turn it), then SET CAR HERE.",
                   "قل «استعادة»، أو انقر مربع السيارة تحت ضع السيارة (انقر مجددًا لتدويرها)، ثم ضع السيارة هنا."),
                code="heading_uncertain",
            )
        if "position estimate is now unverified" in m or "position is now uncertain" in m:
            # Keep what the brain measured (its note), not only the verdict: the owner reads the evidence.
            note = re.search(r"(?:; |: )(.+?)(?:\. The position estimate is now unverified|; the position is now uncertain)",
                             message or "", re.IGNORECASE)
            detail = f": {note.group(1)}" if note else f" ({message})"
            return ToolError(
                bi("I moved, but I can no longer trust my position estimate" + detail + ".",
                   "تحركت، لكن لم أعد أثق بتقدير موقعي" + detail + "."),
                bi("Say 'recover', or tap the car's square under Place the car (tap again to turn it), then SET CAR HERE before an autonomous run.",
                   "قل «استعادة»، أو انقر مربع السيارة تحت ضع السيارة (انقر مجددًا لتدويرها)، ثم ضع السيارة هنا قبل أي نمط ذاتي."),
                code="pose_unverified",
            )
        if "not armed" in m or "disarmed" in m:
            return ToolError(bi("The car is not ready yet: it arms by itself as soon as it is connected.", "السيارة ليست جاهزة بعد: تتسلّح تلقائيًا فور اتصالها."),
                             bi("Check that the car is switched on, then try again in a second.", "تأكد أن السيارة مشغّلة، ثم حاول مرة أخرى بعد ثانية."), code="not_armed")
        if "rear" in m or "behind" in m or "back" in m:
            return ToolError(
                bi("I can't see behind me (no rear sonar) and the map doesn't confirm the cell behind is open.",
                   "لا أرى خلفي (لا يوجد حساس خلفي) والخريطة لا تؤكد أن الخلية خلفي مفتوحة."),
                bi("Turn 180 then go forward instead: say 'turn 180', then 'forward'.",
                   "استدر ١٨٠ ثم تقدم للأمام: قل «لف ١٨٠» ثم «تقدم»."),
                code="rear_unknown",
            )
        if "scan" in m and "stop" in m:
            return ToolError(bi("A scan stop is in progress.", "إيقاف المسح جارٍ."),
                             bi("Wait a moment and try again.", "انتظر لحظة ثم أعد المحاولة."), code="scan_stopping")
        if "heading frame" in m or "pitch" in m:
            return ToolError(bi("The brain refused: " + message, "رفض الدماغ: " + message),
                             bi("Place the robot again: tap its square under Place the car, then SET CAR HERE.", "أعد وضع الروبوت: انقر مربعه تحت ضع السيارة، ثم ضع السيارة هنا."),
                             code="brain_refused")
        return None

    # --- READ tools ----------------------------------------------------------

    def _tool_get_status(self) -> Dict[str, Any]:
        from .server import autonomy_snapshot  # lazy: avoid import cycle
        s = self.state
        snap = autonomy_snapshot()
        return {
            "robot_state": s.robot_state, "armed": s.armed, "connected": s.connected,
            "battery_mv": s.battery_mv, "battery_pct": s.battery_pct,
            "sonars_mm": {"front": s.front_range_mm, "left": s.left_range_mm, "right": s.right_range_mm},
            "pose": snap["pose"], "maze": snap["maze"],
            "autonomy": {"mode": s.autonomy_mode, "stage": s.autonomy_stage, "fault_reason": s.autonomy_fault_reason},
            "source": s.source,
        }

    def _tool_get_map(self) -> Dict[str, Any]:
        s = self.state
        scan = s.autonomy_scan or {}
        stats = (s.map_payload or {}).get("stats", {}) if isinstance(s.map_payload, dict) else {}
        return {
            "coverage_percent": scan.get("coverage", s.explored_percent),
            "frontier_count": scan.get("frontier_count"),
            "known_wall_cells": stats.get("occupied_cells"),
            "maze": {"rows": s.maze_rows, "cols": s.maze_cols},
            "scan_stage": s.autonomy_stage if s.autonomy_mode == "SCAN" else None,
        }

    def _tool_get_decisions(self, limit: int = 5) -> Dict[str, Any]:
        """The brain's decision ring as /maze/state published it: each entry is a text explanation with the
        structured evidence beside it (echomaze_brain.core.why_feed.WhyRecord under "evidence")."""
        decisions = list(self.state.autonomy_decisions or [])[-limit:]
        return {"decisions": decisions, "last": self.state.autonomy_last_decision}

    def _tool_get_maze_parts(self) -> Dict[str, Any]:
        """What part of the maze the robot is in, from the brain's core/maze_parts.py.

        The brain labels its own map and publishes the description on /maze/state ("maze_parts"): that copy is
        used when it has arrived. Otherwise (an older brain, no /maze/state yet) the module is imported here and
        runs on the /map grid the bridge already holds. Any absence, import error or shape error degrades to
        {'available': False, 'reason': ...}: labels are never invented."""
        s = self.state
        published = getattr(s, "maze_parts", None)
        if isinstance(published, dict) and "available" in published:
            return dict(published, source="brain")
        try:
            from echomaze_brain.core import maze_parts  # type: ignore
        except Exception as exc:
            return {"available": False, "reason": f"maze parts module not installed yet ({type(exc).__name__})"}
        payload = {
            "rows": s.maze_rows, "cols": s.maze_cols,
            "pose": {"row": s.pose_row, "col": s.pose_col, "heading": s.pose_heading,
                     "pose_known": s.pose_known, "pose_provisional": s.pose_provisional,
                     "inside_maze": s.pose_inside_maze},
            "map": s.map_payload,
        }
        for fname in ("describe", "analyze", "parts_json", "label_pose"):
            fn = getattr(maze_parts, fname, None)
            if callable(fn):
                try:
                    out = fn(payload)
                    if isinstance(out, str):
                        out = json.loads(out)
                    if isinstance(out, dict):
                        out.setdefault("available", True)
                        out.setdefault("source", "bridge")
                        return out
                except Exception as exc:
                    return {"available": False, "reason": f"maze_parts.{fname} failed: {exc}"}
        return {"available": False, "reason": "maze_parts module has no describe/analyze/parts_json/label_pose callable"}

    # --- MOTION tools --------------------------------------------------------------------------------

    async def _motion(self, name: str, prim: int, param: int, moving_check=None) -> Dict[str, Any]:
        self._gate_motion_common(name)
        if moving_check:
            moving_check()
        self._motion_busy = True
        self._last_motion_t = time.monotonic()
        try:
            loop = asyncio.get_running_loop()
            timeout_s = motion_timeout_s(prim, param)     # scales with the primitive (cells, the reverse composite)
            res = await loop.run_in_executor(None, lambda: self._call_agent_motion(prim, param, timeout_s))
        finally:
            self._motion_busy = False
        if not res["success"]:
            mapped = self._map_brain_refusal(res["message"])
            if mapped:
                raise mapped
            raise ToolError(bi(f"The brain refused: {res['message']}", f"رفض الدماغ: {res['message']}"),
                            bi("Read the reason above; fix and try again.", "اقرأ السبب أعلاه وصحّح ثم أعد المحاولة."),
                            code="brain_refused")
        self._last_motion_t = time.monotonic()
        return {"ok": True, "ticks_traveled": res.get("ticks", 0)}

    def _check_forward_bounds(self, cells: int) -> None:
        """The farthest cell of a multi-cell FWD must stay inside the maze."""
        s = self.state
        dr, dc = HEADING_DELTAS[s.pose_heading % 4]
        r, c = s.pose_row, s.pose_col
        for _ in range(cells):
            r, c = r + dr, c + dc
        if not (0 <= r < s.maze_rows and 0 <= c < s.maze_cols):
            raise ToolError(
                bi(f"Forward {cells} would leave the {s.maze_rows}x{s.maze_cols} maze from ({s.pose_row},{s.pose_col}) facing {HEADING_LABELS[s.pose_heading % 4]}.",
                   f"التقدم {cells} سيخرج من متاهة {s.maze_rows}×{s.maze_cols} من ({s.pose_row},{s.pose_col}) باتجاه {HEADING_LABELS[s.pose_heading % 4]}."),
                bi("Ask for fewer cells, or turn first.", "اطلب خلايا أقل، أو استدر أولاً."),
                code="out_of_maze",
            )

    def _check_back(self, cells: int) -> None:
        if cells is None:
            cells = 1
        if cells != 1:
            raise ToolError(
                bi("Reverse is limited to 1 cell (no rear sonar).", "الرجوع محدود بخلية واحدة (لا حساس خلفي)."),
                bi("Ask for 'back one cell' or turn 180 and go forward.", "اطلب «خلية واحدة للخلف» أو لف ١٨٠ وتقدم."),
                code="back_limit",
            )
        s = self.state
        if not s.pose_known or s.pose_provisional:
            raise ToolError(
                bi("I can't reverse safely: my position is not certain right now.", "لا أستطيع الرجوع بأمان: موقعي غير مؤكد الآن."),
                bi("Turn 180 then go forward instead (the front sonar watches the way).",
                   "لف ١٨٠ ثم تقدم للأمام (الحساس الأمامي يراقب الطريق)."),
                code="rear_unknown",
            )
        # The map-edge-behind-OPEN check is the brain's (it owns maze_map); the
        # gateway pre-checks the maze border here, the brain checks the wall bit.
        dr, dc = HEADING_DELTAS[s.pose_heading % 4]
        r, c = s.pose_row - dr, s.pose_col - dc
        if not (0 <= r < s.maze_rows and 0 <= c < s.maze_cols):
            raise ToolError(
                bi("I can't see behind me and the maze border is right behind - reversing would leave the maze.",
                   "لا أرى خلفي وحدود المتاهة خلفي مباشرة — الرجوع سيخرج من المتاهة."),
                bi("Turn 180 then go forward instead.", "لف ١٨٠ ثم تقدم بدلاً من الرجوع."),
                code="rear_unknown",
            )
        if s.front_range_mm is not None and 0 < s.front_range_mm < 120:
            raise ToolError(
                bi(f"I'm {s.front_range_mm} mm from the wall ahead; reversing now would grind the nose.",
                   f"أبعد {s.front_range_mm} مم عن الجدار الأمامي؛ الرجوع الآن سيحتك الأنف."),
                bi("Turn 180 instead, or clear the front first.", "لف ١٨٠ بدلاً من ذلك، أو حرر الأمام أولاً."),
                code="rear_unknown",
            )

    # --- executor -------------------------------------------------------------

    async def execute(self, name: str, args: Optional[Dict[str, Any]] = None,
                      origin: str = ORIGIN_GRAMMAR) -> Dict[str, Any]:
        """Run one tool. ``origin`` is the R33a policy tag: an LLM-proposed motion/mode
        tool is refused here no matter which caller reached this point (defense in
        depth: the gateway turns it into a confirm card before it ever gets here)."""
        args = dict(args or {})
        if name not in TOOL_NAMES:
            raise ToolError(bi(f"Unknown tool '{name}'.", f"أداة غير معروفة «{name}»."),
                            bi("Use only the declared tools.", "استخدم الأدوات المعرّفة فقط."), code="unknown_tool")
        if origin == ORIGIN_LLM and name in MOTION_AND_MODE_TOOLS:
            logger.info("[AGENT] tool=%s args=%s result=refused(needs_confirmation) origin=llm", name, _compact(args))
            raise ToolError(
                bi("A model-inferred action never runs directly: it needs the Confirm.",
                   "أي إجراء يستنتجه النموذج لا يُنفَّذ مباشرة: يحتاج تأكيد المالك."),
                bi("Show the confirm card and wait for the owner.", "اعرض بطاقة التأكيد وانتظر المالك."),
                code="needs_confirmation")
        started = time.monotonic()
        try:
            if name == "get_status":
                result = self._tool_get_status()
            elif name == "get_map":
                result = self._tool_get_map()
            elif name == "get_decisions":
                result = self._tool_get_decisions(int(args.get("limit", 5)))
            elif name == "get_maze_parts":
                result = self._tool_get_maze_parts()
            elif name == "move_forward":
                cells = int(args.get("cells", 1))
                if not 1 <= cells <= 3:
                    raise ToolError(bi("Forward is 1 to 3 cells.", "التقدم من خلية إلى ٣ خلايا."),
                                    bi("Say 'forward 2' for example.", "قل مثلاً «تقدم ٢»."), code="bad_args")
                result = await self._motion(name, PRIM_FWD_CELL, cells, moving_check=lambda: self._check_forward_bounds(cells))
                result["cells"] = cells
            elif name == "move_back":
                cells = int(args.get("cells", 1))
                result = await self._motion(name, PRIM_BACK_CELL, 1, moving_check=lambda: self._check_back(cells))
                result["cells"] = 1
            elif name == "turn":
                angle = int(args.get("angle_deg", 0))
                prim = {-90: PRIM_TURN_L90, 90: PRIM_TURN_R90, 180: PRIM_TURN_180}.get(angle)
                if prim is None:
                    raise ToolError(bi("This car only turns -90, +90 or 180 degrees.", "هذه السيارة تدور −٩٠ أو +٩٠ أو ١٨٠ فقط."),
                                    bi("Say 'turn left', 'turn right' or 'turn 180'.", "قل «لف يمين» أو «لف شمال» أو «لف ١٨٠»."), code="bad_args")
                result = await self._motion(name, prim, 0)
                result["angle_deg"] = angle
            elif name == "halt":
                result = await self._halt()
            elif name in ("start_scan", "pause_scan", "start_escape", "goto_cell", "set_mode_manual"):
                result = await self._autonomy_tool(name, args)
            elif name == "request_arm":
                # Propose-only: the owner confirms via the card; assistant_agent executes.
                result = {"ok": True, "pending": "arm", "requires_owner_confirm": True}
            elif name == "disarm":
                result = await self._disarm()
            elif name == "export_map":
                result = self._export_map()
            else:  # pragma: no cover - TOOL_NAMES is closed
                raise ToolError(bi(f"Unknown tool '{name}'.", f"أداة غير معروفة «{name}»."), {}, code="unknown_tool")
        except ToolError as err:
            logger.info("[AGENT] tool=%s args=%s result=refused(%s) %s", name, _compact(args), err.code, err.why.get("en", ""))
            raise
        logger.info("[AGENT] tool=%s args=%s result=ok (%.0f ms)", name, _compact(args), (time.monotonic() - started) * 1000.0)
        return result

    async def _halt(self) -> Dict[str, Any]:
        """Stop everything. The HALT is FIRED FIRST and only confirmed at the end: a primitive in flight is
        stopped by the firmware as soon as the request arrives, so it must never wait behind the autonomy
        calls below, and its confirmation never uses a motion timeout."""
        from . import server
        server._stop_motion()                              # local PWM zero: at once
        s = self.state
        node = s.ros_node
        halt_fut = None
        if node is not None and hasattr(node, "call_agent_motion"):
            try:
                halt_fut = node.call_agent_motion(PRIM_HALT, 0)    # fire first: stops any agent primitive in flight
            except Exception:
                halt_fut = None
        stopped_mode = ""
        if s.autonomy_stage == "SCAN_STOPPING":
            stopped_mode = "already stopping"
        elif s.autonomy_mode == "SCAN" or s.autonomy_stage == "SCANNING":
            try:
                await self._autonomy_tool("pause_scan", {}, from_halt=True)
            except ToolError:
                pass
            stopped_mode = "scan pausing"
        elif s.autonomy_mode != "MANUAL":
            try:
                await self._autonomy_tool("set_mode_manual", {}, from_halt=True)
            except ToolError:
                pass
            stopped_mode = "manual"
        # Then confirm, off the event loop and with the HALT's own short wait. A confirmation that fails
        # changes nothing: the HALT was sent and the wheels are already zeroed.
        halt_confirmed = False
        if halt_fut is not None:
            loop = asyncio.get_running_loop()
            try:
                answer = await loop.run_in_executor(None, lambda: _await_future(halt_fut, timeout_s=HALT_CONFIRM_S))
                halt_confirmed = bool(answer is not None and getattr(answer, "success", False))
            except Exception:
                halt_confirmed = False
        return {"ok": True, "motion_stopped": True, "autonomy": stopped_mode or "none",
                "halt_confirmed": halt_confirmed}

    async def _disarm(self) -> Dict[str, Any]:
        from . import server
        # Same path as POST /api/disarm: local zeroing first, then the ROS call.
        server._stop_motion()
        s = self.state
        s.armed = False
        s.robot_state = "DISARMED"
        s.state_hold = ("DISARMED", time.monotonic() + 1.0)
        node = s.ros_node
        if node is not None and hasattr(node, "call_disarm"):
            fut = node.call_disarm()
            if fut is not None:
                _await_future(fut, timeout_s=2.0)
        return {"ok": True, "disarmed": True}

    async def _autonomy_tool(self, name: str, args: Dict[str, Any], from_halt: bool = False) -> Dict[str, Any]:
        from . import server
        # Policy #5 (review, 2026-11-23): while a mode is RUNNING only READ
        # tools, halt, pause_scan and disarm are allowed. halt itself is allowed
        # and reaches set_mode_manual/pause_scan here with from_halt=True.
        if not from_halt and name != "pause_scan":
            self._gate_running_stage(name)
        if name == "pause_scan":
            node = self.state.ros_node
            if node is None or not hasattr(node, "call_autonomy"):
                raise ToolError(bi("The brain is not attached; scan pause needs the brain service.",
                                   "الدماغ غير متصل؛ إيقاف المسح يحتاج خدمة الدماغ."),
                                bi("Use the STOP SCAN button or check the brain link.", "استخدم زر إيقاف المسح أو افحص اتصال الدماغ."), code="brain_absent")
            fut = node.call_autonomy("SCAN_STOP", 0, 0)
            if fut is None:
                raise ToolError(bi("Brain /autonomy/set is not ready.", "خدمة الدماغ غير جاهزة."),
                                bi("Try again shortly.", "أعد المحاولة بعد قليل."), code="brain_unreachable")
            res = _await_future(fut)
            if res is None or not res.success:
                raise ToolError(bi("No active scan to pause." if res is None else f"Pause refused: {res.message}",
                                   "لا يوجد مسح نشط لإيقافه." if res is None else f"رفض الإيقاف: {res.message}"),
                                bi("Start a scan first if you wanted one.", "ابدأ المسح أولاً إن أردته."), code="no_scan")
            self.state.autonomy_stage = "SCAN_STOPPING" if self.state.autonomy_stage == "SCANNING" else self.state.autonomy_stage
            return {"ok": True, "stage": self.state.autonomy_stage}
        # start_scan / start_escape / goto_cell / set_mode_manual -> same internal
        # path as POST /api/autonomy/start (guards, brain call, state fold, broadcast).
        req = server.AutonomyRequest(mode={"start_scan": "SCAN", "start_escape": "ESCAPE",
                                           "goto_cell": "A_TO_B", "set_mode_manual": "MANUAL"}[name])
        if name == "goto_cell":
            row, col = int(args.get("row", -1)), int(args.get("col", -1))
            if not (0 <= row < self.state.maze_rows and 0 <= col < self.state.maze_cols):
                raise ToolError(bi(f"Cell ({row},{col}) is outside the {self.state.maze_rows}x{self.state.maze_cols} maze (rows/cols start at 0).",
                                   f"الخلية ({row},{col}) خارج متاهة {self.state.maze_rows}×{self.state.maze_cols} (الترقيم يبدأ من ٠)."),
                                bi("Name a cell inside the maze.", "اختر خلية داخل المتاهة."), code="bad_args")
            req.goal_cell = server.GoalCell(row=row, col=col)
        try:
            response = await server.post_autonomy_start(req)
        except server.HTTPException as exc:
            detail = str(exc.detail)
            if "ARMED" in detail or "not armed" in detail.lower():
                raise ToolError(bi(detail, "السيارة ليست جاهزة بعد: تتسلّح تلقائيًا فور اتصالها."),
                                bi("Check that the car is switched on, then try again in a second.", "تأكد أن السيارة مشغّلة، ثم حاول مرة أخرى بعد ثانية."), code="not_armed") from exc
            if exc.status_code == 503:
                raise ToolError(bi(detail, f"الدماغ غير متاح: {detail}"),
                                bi("Check that the brain node is running.", "تأكد من عمل عقدة الدماغ."), code="brain_absent") from exc
            if exc.status_code == 504:
                raise ToolError(bi(detail, f"الدماغ لم يجب في الوقت المحدد."),
                                bi("Try again; if it repeats, check the robot link.", "أعد المحاولة؛ إذا تكرر فافحص الاتصال."), code="brain_timeout") from exc
            raise ToolError(bi(detail, detail), bi("Read the reason above; fix and try again.", "اقرأ السبب أعلاه وصحّح ثم أعد المحاولة."), code="autonomy_refused") from exc
        return {"ok": True, "mode": response.get("mode"), "stage": response.get("stage"),
                "message": response.get("message", "")}

    def _export_map(self) -> Dict[str, Any]:
        import tempfile
        import os
        s = self.state
        payload = s.map_payload or {"note": "no map yet"}
        out_dir = os.path.join(tempfile.gettempdir(), "echomaze_agent")
        os.makedirs(out_dir, exist_ok=True)
        path = os.path.join(out_dir, f"map_{int(time.time())}.json")
        with open(path, "w", encoding="utf-8") as fh:
            json.dump({"maze": {"rows": s.maze_rows, "cols": s.maze_cols}, "pose": {"row": s.pose_row, "col": s.pose_col},
                       "map": payload}, fh, ensure_ascii=False)
        return {"ok": True, "path": path}


def _compact(args: Dict[str, Any]) -> str:
    return json.dumps(args, ensure_ascii=False, default=str)[:200]
