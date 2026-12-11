"""
assistant_agent.py
~~~~~~~~~~~~~~~~~~
The Echo agent gateway: one turn of "owner talks -> car acts".

Pipeline (from the assistant design, review-approved 2026-11-23):
 1. Deterministic STOP / E-STOP fast path BEFORE any model call (EN+AR regex;
    plain stop = halt, emergency words = latching E-STOP; both < 300 ms).
 2. Pending plan / arm confirmations.
 3. Deterministic parser (parse_intent.py) -> SAME ToolExecutor as the LLM.
 4. LLM tool-calling loop (assistant_llm.chat_with_tools) with budgets; if the
    resolved model rejects 'tools', fall back to the parser and say so.
Action policy (R33a, assistant_policy.py): every tool call has an ORIGIN. Grammar
motion/mode tools run at once; a model-inferred motion/mode tool NEVER runs - it
becomes a one-step "I understood: ... Confirm / Cancel" card (single-use token);
a QUESTION never reaches a motion/mode tool at all (deterministic readiness answer
or a reads-only model turn). Reads, halt, disarm and the STOP fast path are unaffected.
Long stages are watched via note_stage_transition() called from
server.apply_brain_state; progress lines land in every active session.

The Groq key never enters this module: assistant_llm owns it and only hands
this gateway a chat callable.
"""

from __future__ import annotations

import asyncio
import json
import logging
import re
import time
import uuid
from typing import Any, Dict, List, Optional, Tuple

from .assistant_tools import (
    TOOL_SPECS, TOOL_NAMES, ToolError, ToolExecutor, bi,
)
from .parse_intent import normalize_intent_text, is_stop_text, is_emergency_text, is_pause_phrase, parse_intent
from .assistant_llm import is_arabic_locale_or_text
from .assistant_policy import (
    ACTION_INTENT_KINDS, DECISION_BLOCKED, DECISION_CONFIRM, MOTION_AND_MODE_TOOLS,
    ORIGIN_CONFIRMED, ORIGIN_GRAMMAR, ORIGIN_LLM, Verdict, classify_utterance, decide_tool_call,
    polite_variants, readiness_style,
)

logger = logging.getLogger("echomaze_ui_bridge.assistant_agent")

MAX_LLM_ITERATIONS = 8
MAX_TOOL_CALLS_PER_TURN = 12
TURN_BUDGET_S = 60.0
SESSION_TTL_S = 30 * 60
HISTORY_KEEP = 20
TOOL_LOG_KEEP = 50

# Tools a QUESTION turn may offer the model: reads + the safe-direction stops. No motion, no
# mode, no arm proposal (assistant_policy.decide_tool_call enforces it again per call).
QUESTION_TURN_TOOL_SPECS = [
    spec for spec in TOOL_SPECS
    if spec["function"]["name"] not in MOTION_AND_MODE_TOOLS and spec["function"]["name"] != "request_arm"
]

SYSTEM_PROMPT = """You are Echo, the voice and mind of the EchoMaze robot car. You serve one owner.
You speak like a calm pit engineer on the radio: short, spoken-style sentences, never walls of text.
Always answer in the language - English, or Arabic. MIRROR THE OWNER'S DIALECT from their own
words, not from the locale tag (the UI sends ar-EG for every Arabic speaker): Levantine («شو، هلق، ليش،
بدي، كتير، هيك») -> answer Levantine («هلق، شو، بدك، منيح»); Egyptian («ازاي، دلوقتي، عايز، كده») -> Egyptian;
Gulf («وش، الحين، ابغى، زين») -> Gulf. Never default to Egyptian. When the dialect is unclear use plain,
simple MSA. Numbers may arrive as Arabic-Indic digits.

THE CAR AND ITS WORLD
- It drives a maze of cells on a grid: rows 0..R-1 (+north), columns 0..C-1 (+east). The owner SPEAKS
cells 1-based ("row 2 column 3" = row 1, col 2 in tool args); always say cells back 1-based.
- Headings are the four cardinals N/E/S/W; the car turns exactly 90 left, 90 right, or 180 - no other
angles exist.
- It knows the world ONLY through: three sonars (front/left/right mm - 0 means no echo/blind), a gyro
heading frame relative to the last ARM, wheel ticks, and the maze map it has built. NO camera, NO GPS.
After the owner pushes the car by hand the cell belief may be stale - read pose_known from get_status
and be honest about it.
- The car is always armed: the system arms it by itself (there is no ARM or DISARM for the owner). Firmware
states: ARMED, DISARMED (only for a second after power-up), FAULT_LINK, FAULT_SENSOR, FAULT_ESTOP. Never
tell the owner to arm or disarm; after an E-STOP, a mission tap or Place the car continues.

YOUR TOOLS
- get_status / get_map / get_maze_parts / get_decisions - read the truth. NEVER invent state: if you
have not read it this turn, call get_status first. The telemetry snapshot in the context can be seconds
old: for ANY question about the situation, status, position, battery, sonars or progress, CALL get_status
(or the matching read tool) and answer from its result. Every turn ends with a real spoken answer in
words - never an empty reply and never just "Done".
- move_forward {cells 1-3}, move_back {1}, turn {-90, 90, 180}, halt - exact cell motion, one at a
time; the result tells you what happened.
- start_scan, pause_scan, start_escape, goto_cell {row, col}, set_mode_manual - the autonomous modes.
They start and run for a while; report progress, never pretend they finished.
- export_map - save the map JSON.

SAFETY RULES (absolute)
- STOP and E-STOP are handled before you ever see the message. Never argue with a stop; never re-issue
a cancelled action.
- You never clear an E-STOP or a fault, never place the robot (the
hands: tap its square in "Place the car"). When blocked, say exactly what the owner must do.
- While a mode is running you may only read state, halt, or pause the scan - say so.
- After a turn that did not complete, or whenever pose_known is false, the facing/position is NOT trusted. Tell
  the owner to place the car again (tap its square in "Place the car", then SET CAR HERE). Never start an
  autonomous mode then: the brain refuses it until the robot is placed again.
- A QUESTION is not an order: "are we ready to map?", "should we...", "what if..." get an ANSWER (read
state, say yes/no and why) and may OFFER the command: "Yes - the robot is armed and placed. Say 'map
the maze' to start." Never start a motion or a mode to answer a question; the gateway blocks it.
- Direct orders ("forward 2", "turn right", "go to row 2 column 3", "scan", "escape", "manual") are
recognised by the gateway's own grammar and run at once. Anything YOU infer (a paraphrase the grammar
did not match) never runs directly: when you call a motion or mode tool the owner sees a card "I
understood: <action> - Confirm / Cancel". So call the tool for a clear request, say in one short
sentence what you understood, and do not claim it has started.
- Anything needing several motion/mode steps of YOUR OWN design becomes a numbered plan the owner
confirms once.
- If a tool is refused: no retries-with-hope. Report the reason and the fix.

VOICE
- Explain what you are doing and why, in one or two sentences, before/while doing it.
- Ambiguous request -> ONE short clarifying question. Never guess a target.
- Report failures plainly, with the numbers you actually read."""


class AgentSession:
    def __init__(self, client_id: str):
        self.client_id = client_id
        self.history: List[Dict[str, str]] = []          # {"role","content"} display turns
        self.tool_log: List[Dict[str, Any]] = []          # {"t","tool","args","result"}
        self.pending_plan: Optional[Dict[str, Any]] = None  # {"steps":[{tool,args,label}],"token","fingerprint"}
        self.pending_arm = False
        self.last_activity = time.monotonic()
        self.last_coverage_note = -1.0

    def touch(self) -> None:
        self.last_activity = time.monotonic()

    def say(self, role: str, content: str) -> None:
        self.history.append({"role": role, "content": content})
        del self.history[:-HISTORY_KEEP]

    def log_tool(self, entry: Dict[str, Any]) -> None:
        self.tool_log.append(entry)
        del self.tool_log[:-TOOL_LOG_KEEP]

    def snapshot(self) -> Dict[str, Any]:
        return {
            "client_id": self.client_id,
            "pending_arm": self.pending_arm,
            "pending_plan": (
                {"steps": [dict(s) for s in self.pending_plan["steps"]],
                 "token": self.pending_plan["token"],
                 "auto": bool(self.pending_plan.get("auto")),
                 "origin": self.pending_plan.get("origin", ORIGIN_GRAMMAR)}
                if self.pending_plan else None
            ),
            "tool_log": list(self.tool_log[-20:]),
            "messages": list(self.history[-20:]),
        }


_sessions: Dict[str, AgentSession] = {}


def _session(client_id: str) -> AgentSession:
    now = time.monotonic()
    for cid in list(_sessions):
        if now - _sessions[cid].last_activity > SESSION_TTL_S:
            del _sessions[cid]
    sess = _sessions.get(client_id)
    if sess is None:
        sess = AgentSession(client_id)
        _sessions[client_id] = sess
    sess.touch()
    return sess


def agent_sessions_snapshot() -> Dict[str, Any]:
    return {cid: sess.snapshot() for cid, sess in _sessions.items()}


def agent_compact() -> Dict[str, Any]:
    """Light agent field for the /ws/maze broadcast (2 Hz): no message tails."""
    now = time.monotonic()
    active = [s for s in _sessions.values() if now - s.last_activity <= SESSION_TTL_S]
    return {
        "clients": len(active),
        "pending_arm": any(s.pending_arm for s in active),
        "pending_plan": bool(any(s.pending_plan for s in active)),
        "last_tool": (active[-1].tool_log[-1] if active and active[-1].tool_log else None),
    }


# --- stage watcher (called from server.apply_brain_state, ROS thread) --------

def note_stage_transition(prev_stage: str, new_stage: str, coverage: Optional[float]) -> None:
    """Append progress lines to active sessions on meaningful stage/coverage changes."""
    _advance_auto_plans(new_stage)
    lines = _stage_lines(prev_stage, new_stage, coverage)
    if not lines:
        return
    for sess in list(_sessions.values()):
        if time.monotonic() - sess.last_activity > SESSION_TTL_S:
            continue
        for en, ar in lines:
            sess.say("assistant", en)
            sess.log_tool({"t": int(time.time()), "tool": "progress", "args": {},
                           "result": {"en": en, "ar": ar}})


def _stage_lines(prev_stage: str, new_stage: str, coverage: Optional[float]) -> List[Tuple[str, str]]:
    out: List[Tuple[str, str]] = []
    if new_stage != prev_stage:
        stage_text = {
            "SCANNING": ("Scan running.", "المسح جارٍ."),
            "SCAN_PAUSED": ("Scan paused safely.", "تم إيقاف المسح بأمان."),
            "SCAN_COMPLETE": ("Scan complete.", "اكتمل المسح."),
            "SCAN_INCOMPLETE": ("Scan stopped incomplete.", "توقف المسح قبل اكتماله."),
            "ESCAPED": ("Out of the maze - escaped.", "خرجت من المتاهة."),
            "ARRIVED": ("Arrived at the target cell.", "وصلت إلى الخلية المطلوبة."),
            "FAULT": ("Fault - stopped for safety.", "عطل — توقفت للأمان."),
        }.get(new_stage)
        if stage_text:
            out.append(stage_text)
    if coverage is not None:
        for mark in (25.0, 50.0, 75.0):
            if coverage >= mark and _last_coverage_global < mark:
                out.append((f"Scanning... {int(mark)}% mapped.", f"المسح... {int(mark)}٪ تم رصفه."))
    return out


_last_coverage_global = -1.0


def note_coverage(coverage: Optional[float]) -> None:
    global _last_coverage_global
    if coverage is None:
        return
    if coverage >= 100.0 and _last_coverage_global < 100.0:
        for sess in _sessions.values():
            sess.say("assistant", "Mapping finished.")
    _last_coverage_global = coverage


# --- fast path ----------------------------------------------------------------

def fast_path_kind(text: str) -> Optional[str]:
    """'estop' | 'stop' | None. Word-boundary regex on the normalized utterance;
    runs BEFORE any parser or model work."""
    normalized = normalize_intent_text(text or "")
    if not normalized:
        return None
    if is_emergency_text(normalized):
        return "estop"
    if is_pause_phrase(normalized):
        return None  # «إيقاف مؤقت» is the recommended PAUSE phrase, not a stop
    if is_stop_text(normalized):
        return "stop"
    return None


def execute_fast_path(kind: str, state) -> Dict[str, Any]:
    """Deterministic, model-free, <300 ms: local PWM zero first, then dispatch.
    The ROS service calls are fire-and-forget futures (dispatched synchronously,
    never awaited here) - the local latch and the wheels-zero already won, and
    the brain's /maze/state + /robot_state telemetry confirm the outcome. No
    background re-dispatch: one command, one call."""
    from . import server
    started = time.monotonic()
    server._stop_motion()
    node = state.ros_node
    autonomy_dispatched = ""
    if node is not None and hasattr(node, "call_agent_motion"):
        try:
            node.call_agent_motion(5, 0)  # HALT any agent primitive in flight
        except Exception:
            pass
    if kind == "estop":
        state.armed = False
        state.robot_state = "FAULT_ESTOP"
        state.state_hold = ("FAULT_ESTOP", time.monotonic() + 1.0)
        if node is not None and hasattr(node, "call_estop"):
            try:
                node.call_estop()
            except Exception:
                pass
        autonomy_dispatched = "estop"
    else:
        scan_stopping = state.autonomy_stage in ("SCANNING", "SCAN_STOPPING")
        if scan_stopping:
            if node is not None and hasattr(node, "call_autonomy"):
                try:
                    node.call_autonomy("SCAN_STOP", 0, 0)
                    autonomy_dispatched = "scan_stop"
                except Exception:
                    pass
        elif state.autonomy_mode != "MANUAL":
            # Manual input always takes over from a running autonomous mode
            # (same rule as _apply_teleop) - dispatch without waiting.
            if node is not None and hasattr(node, "call_autonomy"):
                try:
                    node.call_autonomy("MANUAL", 0, 0)
                except Exception:
                    pass
            state.autonomy_mode, state.autonomy_stage = "MANUAL", "IDLE"
            autonomy_dispatched = "manual"
    elapsed_ms = (time.monotonic() - started) * 1000.0
    logger.info("[AGENT] tool=%s args={} result=ok (%.0f ms, fast path, no LLM, dispatch=%s)",
                kind, elapsed_ms, autonomy_dispatched or "none")
    return {"tool": kind, "elapsed_ms": round(elapsed_ms, 1), "result": "ok",
            "dispatch": autonomy_dispatched or "none"}


# --- parser path ----------------------------------------------------------------

def _lang(text: str, locale: Optional[str]) -> str:
    return "ar" if is_arabic_locale_or_text(text, locale) else "en"


def _format_read(kind: str, result: Dict[str, Any], lang: str) -> str:
    if kind in ("where", "status"):
        pose = result.get("pose", {})
        if not pose.get("pose_known", True) or pose.get("pose_provisional"):
            return (bi("My cell belief is not trusted right now (the robot may have been moved by hand). "
                       "Re-place it from the Recover panel before trusting positions.",
                       "موقعي غير موثوق الآن (ربما حُرّك الروبوت يدوياً). أعد وضعه من لوحة الاستعادة قبل الاعتماد على الموقع."))[lang]
        heading = pose.get("heading_label", "?")
        line = bi(f"I'm at row {pose.get('row', 0) + 1}, column {pose.get('col', 0) + 1}, facing {heading}.",
                  f"أنا في الصف {pose.get('row', 0) + 1}، العمود {pose.get('col', 0) + 1}، باتجاه {heading}.")[lang]
        if kind == "status":
            extra = bi(f"State {result.get('robot_state')}, mode {result.get('autonomy', {}).get('mode')}/{result.get('autonomy', {}).get('stage')}, "
                       f"battery {result.get('battery_pct')}% ({result.get('battery_mv')} mV), front {result.get('sonars_mm', {}).get('front')} mm.",
                       f"الحالة {result.get('robot_state')}، النمط {result.get('autonomy', {}).get('mode')}/{result.get('autonomy', {}).get('stage')}، "
                       f"البطارية {result.get('battery_pct')}٪ ({result.get('battery_mv')} م.ف)، الأمام {result.get('sonars_mm', {}).get('front')} مم.")[lang]
            line = line + " " + extra
        return line
    if kind == "progress":
        cov = result.get("coverage_percent")
        frontier = result.get("frontier_count")
        if cov is None:
            return bi("Scan progress is not available right now.", "تقدم المسح غير متاح الآن.")[lang]
        return bi(f"Mapped {cov}%." + (f" {frontier} frontier cells left." if frontier else ""),
                  f"تم رصف {cov}٪." + (f" بقي {frontier} خلية حدّية." if frontier else ""))[lang]
    if kind == "battery":
        return bi(f"Battery {result.get('battery_pct')}% ({result.get('battery_mv')} mV).",
                  f"البطارية {result.get('battery_pct')}٪ ({result.get('battery_mv')} م.ف).")[lang]
    if kind == "why":
        decisions = result.get("decisions") or []
        last = result.get("last") or (decisions[-1] if decisions else None)
        why = (last or {}).get("why") or (last or {}).get("reason") if isinstance(last, dict) else None
        if not why:
            return bi("There is no recent decision to explain yet.", "لا يوجد قرار حديث لأشرحه بعد.")[lang]
        return str(why)
    if kind == "parts":
        if not result.get("available", False):
            reason = result.get("reason")
            return bi("Maze-part labels aren't available right now" + (f": {reason}" if reason else "") + ".",
                      "تصنيفات أجزاء المتاهة غير متاحة الآن" + (f": {reason}" if reason else "") + ".")[lang]
        part = result.get("part") or "unknown"
        explored = (result.get("summary") or {}).get("explored_fraction")
        frontier = result.get("frontier_total")
        exits = len(result.get("exit_candidates") or [])
        if lang == "en":
            # The brain's own sentence, e.g. "Dead end: the only way out is north (ahead)."
            line = result.get("description") or f"You're in a {part}."
            facts = []
            if frontier == 0:
                facts.append("the reachable maze is fully explored")
            elif isinstance(frontier, int):
                facts.append(f"{frontier} unexplored cell(s) left")
            if isinstance(explored, (int, float)):
                facts.append(f"{round(100.0 * explored)}% explored")
            if exits:
                facts.append(f"{exits} exit candidate(s)")
            return line + ("" if line.endswith(".") else ".") + (f" {'; '.join(facts)}." if facts else "")
        line = f"أنت في {ARABIC_PART.get(part, part)}."
        facts = []
        if frontier == 0:
            facts.append("كل المتاهة الممكن الوصول إليها مستكشفة")
        elif isinstance(frontier, int):
            facts.append(f"بقي {frontier} خلية غير مستكشفة")
        if isinstance(explored, (int, float)):
            facts.append(f"تم رصف {round(100.0 * explored)}٪")
        if exits:
            facts.append(f"{exits} مخرج محتمل")
        return line + (f" {'؛ '.join(facts)}." if facts else "")
    if kind == "recover":
        pose = result.get("pose") or {}
        robot_state = str(result.get("robot_state") or "")
        if robot_state.startswith("FAULT"):
            return bi(f"A fault is latched ({robot_state}). To recover, tap a mission in the app to continue from here "
                      f"(it re-arms the car), or tap my square under Place the car if I moved. I can't clear a fault myself.",
                      f"يوجد عطل مثبّت ({robot_state}). للاستعادة انقر مهمة في التطبيق للمتابعة من هنا (تعيد تشغيل "
                      f"المحركات)، أو انقر مربعي تحت ضع السيارة إن تحركت. لا أستطيع إزالة العطل بنفسي.")[lang]
        trusted = bool(pose.get("pose_known", True)) and not pose.get("pose_provisional")
        where = bi(f"row {pose.get('row', 0) + 1}, column {pose.get('col', 0) + 1}, facing {pose.get('heading_label', '?')}",
                   f"الصف {pose.get('row', 0) + 1}، العمود {pose.get('col', 0) + 1}، باتجاه {pose.get('heading_label', '?')}")[lang]
        if trusted:
            return bi(f"Nothing to recover: my position is trusted, {where}. Say 'where' or give me a command.",
                      f"لا شيء لاستعادته: موقعي موثوق، {where}. قل «ويني» أو أعطني أمراً.")[lang]
        return bi(f"I can't trust my position or my facing right now; I'm believed at {where}. To recover, place me by hand where "
                  f"you want me, then tap my square under Place the car (tap again to turn me) and press SET CAR HERE. "
                  f"I can't place myself.",
                  f"لا أثق بموقعي ولا باتجاهي الآن؛ يُعتقد أنني في {where}. للاستعادة ضعني بيدك حيث تريد، ثم "
                  f"انقر مربعي تحت ضع السيارة (انقر مجددًا لتدويري)، ثم ضع السيارة هنا. لا أستطيع وضع نفسي بنفسي.")[lang]
    return ""


ARABIC_PART = {
    "dead_end": "طريق مسدود", "corridor": "ممر مستقيم", "corner": "زاوية", "junction3": "تقاطع ثلاثي",
    "junction4": "تقاطع رباعي", "room": "غرفة مفتوحة", "frontier": "خلية لم تُحسم بعد", "isolated": "خلية مغلقة",
    "unknown": "خلية غير معروفة", "outside": "خارج المتاهة",
}


READ_KIND_TO_TOOL = {"where": "get_status", "status": "get_status", "progress": "get_map",
                     "battery": "get_status", "why": "get_decisions", "parts": "get_maze_parts",
                     "recover": "get_status"}

MOTION_KIND_TO_TOOL = {
    "forward": ("move_forward", lambda i: {"cells": i["cells"]}),
    "back": ("move_back", lambda i: {"cells": 1}),
    "turn": ("turn", lambda i: {"angle_deg": i["angle_deg"]}),
    "goto": ("goto_cell", lambda i: {"row": i["row"], "col": i["col"]}),
    "scan": ("start_scan", lambda i: {}),
    "pause_scan": ("pause_scan", lambda i: {}),
    "escape": ("start_escape", lambda i: {}),
    "manual": ("set_mode_manual", lambda i: {}),
}

HELP_TEXT = bi(
    "You can ask me: forward 1-3 cells, back one cell, turn left / right / 180, go to row R column C, "
    "map the maze (scan), pause, escape, switch to manual, stop or e-stop - plus where am I, status, "
    "progress, battery, why, what part of the maze I'm in, and recover. "
    "You can also chain two commands with then, like: map the maze then escape.",
    "يمكنك أن تطلب مني: التقدم ١-٣ خلايا، الرجوع خلية، لف يمين/شمال/١٨٠، اذهب إلى صف ر عمود ج، "
    "مسح المتاهة، إيقاف مؤقت، الهروب، التحكم اليدوي، قف أو إيقاف طارئ — وكذلك: أين أنا، الحالة، "
    "التقدم، البطارية، لماذا، أي جزء من المتاهة أنا فيه، والاستعادة. "
    "ويمكنك ربط أمرين بكلمة ثم، مثل: امسح المتاهة ثم اهرب.",
)

def _ar_digits(n: int) -> str:
    return "".join("٠١٢٣٤٥٦٧٨٩"[int(d)] for d in str(abs(n)))


def _ar_cells(n: int) -> str:
    """Arabic counted-noun agreement: واحدة / مثنى / جمع (counts here are 1-3)."""
    if n == 1:
        return "خلية واحدة"
    if n == 2:
        return "خليتين"
    if 3 <= n <= 10:
        return f"{_ar_digits(n)} خلايا"
    return f"{_ar_digits(n)} خلية"


def _ar_turn(angle_deg: int) -> str:
    if angle_deg == 90:
        return "استدر يمينًا."
    if angle_deg == -90:
        return "استدر يسارًا."
    return f"استدر {_ar_digits(angle_deg)}°."


STARTED_LINES = {
    "move_forward": lambda a, lang: bi(f"Moving forward {a.get('cells', 1)} cell(s).", f"أتقدم {_ar_cells(a.get('cells', 1))}.")[lang],
    "move_back": lambda a, lang: bi("Backing up one cell.", "أرجع خلية واحدة.")[lang],
    "turn": lambda a, lang: bi(f"Turning {'right' if a.get('angle_deg') == 90 else 'left' if a.get('angle_deg') == -90 else 'around'} {abs(a.get('angle_deg', 90))}°.",
                               _ar_turn(a.get("angle_deg", 90)))[lang],
    "start_scan": lambda a, lang: bi("Mapping started. I'll report what I can confirm.", "بدأ المسح. سأبلغ بما أستطيع تأكيده.")[lang],
    "pause_scan": lambda a, lang: bi("Pausing the scan safely.", "أوقف المسح بأمان.")[lang],
    "start_escape": lambda a, lang: bi("Escape started - looking for the way out.", "بدأ الهروب — أبحث عن المخرج.")[lang],
    "goto_cell": lambda a, lang: bi(f"Going to row {a.get('row', 0) + 1}, column {a.get('col', 0) + 1}.",
                                    f"أتوجه إلى الصف {a.get('row', 0) + 1}، العمود {a.get('col', 0) + 1}.")[lang],
    "set_mode_manual": lambda a, lang: bi("Autonomy stopped - manual control.", "توقفت الأنماط — تحكم يدوي.")[lang],
    "disarm": lambda a, lang: bi("Motors disarmed.", "فُصلت المحركات.")[lang],
    "halt": lambda a, lang: bi("Stopped.", "توقفت.")[lang],
}


PLAN_LABELS = {
    "start_scan": lambda a, lang: bi("Map the maze (scan)", "مسح المتاهة")[lang],
    "start_escape": lambda a, lang: bi("Find the way out (escape)", "الهروب من المتاهة")[lang],
    "goto_cell": lambda a, lang: bi(f"Go to row {a.get('row', 0) + 1}, column {a.get('col', 0) + 1}",
                                    f"الذهاب إلى الصف {a.get('row', 0) + 1}، العمود {a.get('col', 0) + 1}")[lang],
    "move_forward": lambda a, lang: bi(f"Drive forward {a.get('cells', 1)} cell(s)", f"التقدم {_ar_cells(a.get('cells', 1))}")[lang],
    "move_back": lambda a, lang: bi("Reverse one cell", "الرجوع خلية واحدة")[lang],
    "turn": lambda a, lang: bi(
        {90: "Turn right (90°)", -90: "Turn left (90°)", 180: "Turn around (180°)"}.get(a.get("angle_deg"), f"Turn {a.get('angle_deg', 0)} degrees"),
        {90: "لف يمين (٩٠°)", -90: "لف شمال (٩٠°)", 180: "لف للخلف (١٨٠°)"}.get(a.get("angle_deg"), f"لف {a.get('angle_deg', 0)} درجة"))[lang],
    "set_mode_manual": lambda a, lang: bi("Switch to manual control", "التحويل إلى التحكم اليدوي")[lang],
    "pause_scan": lambda a, lang: bi("Pause the scan", "إيقاف المسح مؤقتاً")[lang],
}


def _plan_label(tool: str, args: Dict[str, Any], lang: str) -> str:
    """Plan-card text is FUTURE tense: nothing has run yet ("Mapping started"
    on a card that still awaits confirmation would be a false claim)."""
    fn = PLAN_LABELS.get(tool) or STARTED_LINES.get(tool, lambda a, l: tool)
    return fn(args, lang)


def _empty_llm_reply(executed: List[Dict[str, Any]], lang: str) -> str:
    """Fallback for a model answer with empty content and no tool call (R31
    BUG-4: reasoning models truncated mid-thought). Never a bare "Done.": the
    reply must say what actually happened, or honestly say nothing happened."""
    if executed:
        last = executed[-1]
        if last.get("result") == "refused":
            why = (last.get("why") or {}).get(lang) or (last.get("why") or {}).get("en", "")
            fix = (last.get("fix") or {}).get(lang) or (last.get("fix") or {}).get("en", "")
            return why + ((" " + fix) if fix else "")
        line = STARTED_LINES.get(last.get("tool", ""), lambda a, l: "")(last.get("args") or {}, lang)
        if line:
            return line
    return bi("I could not form an answer just now - nothing was done. Say 'status' for a live readout, or ask again.",
              "لم أستطع صياغة رد الآن — لم يُنفَّذ شيء. قل «الحالة» لقراءة مباشرة، أو أعد السؤال.")[lang]


async def _run_single_tool(sess: AgentSession, executor: ToolExecutor, name: str, args: Dict[str, Any], lang: str,
                           origin: str = ORIGIN_GRAMMAR) -> Dict[str, Any]:
    """Execute one tool, log it in the session, return the action record.
    ``origin`` (R33a) is carried into the record and the executor's policy gate."""
    t0 = time.monotonic()
    try:
        result = await executor.execute(name, args, origin=origin)
    except ToolError as err:
        why, fix = err.why.get(lang, err.why.get("en", "")), err.fix.get(lang, err.fix.get("en", ""))
        reply = why + (" " + fix if fix else "")
        record = {"tool": name, "args": args, "result": "refused", "code": err.code, "origin": origin,
                  "why": err.why, "fix": err.fix, "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1)}
        sess.log_tool({"t": int(time.time()), "tool": name, "args": args, "result": record})
        return {"record": record, "reply": reply, "ok": False}
    record = {"tool": name, "args": args, "result": "ok", "detail": result, "origin": origin,
              "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1)}
    sess.log_tool({"t": int(time.time()), "tool": name, "args": args, "result": record})
    line = STARTED_LINES.get(name, lambda a, l: "")(args, lang)
    return {"record": record, "reply": line, "ok": True, "detail": result}


def _fingerprint(state) -> str:
    return f"{state.armed}|{state.autonomy_mode}|{state.autonomy_stage}|{state.robot_state}"


# --- compound plans (BUG-1) -------------------------------------------------------
#
# "map the maze then go to the exit" arrives from the parser as one compound
# intent. It becomes ONE numbered plan card with ONE owner confirm. Long
# autonomous modes (scan / escape / goto) start and run for minutes, so the
# remaining steps are DEFERRED: the stage watcher continues the plan when the
# mode reaches a success terminal stage, and cancels it honestly otherwise.

LONG_MODE_TOOLS = frozenset(("start_scan", "start_escape", "goto_cell"))
PLAN_CONTINUES = frozenset(("SCAN_COMPLETE", "ARRIVED", "ESCAPED"))
PLAN_ABORTS = frozenset(("SCAN_INCOMPLETE", "FAULT", "IDLE"))


def _intent_steps(intent: Dict[str, Any], lang: str) -> List[Dict[str, Any]]:
    """Compound intent -> executable plan steps (tool + args + owner label)."""
    steps = []
    for part in intent.get("parts", []):
        tool, argfn = MOTION_KIND_TO_TOOL[part["kind"]]
        args = argfn(part)
        steps.append({"tool": tool, "args": args,
                      "label": _plan_label(tool, args, lang)})
    return steps


async def _compound_plan_turn(sess: AgentSession, intent: Dict[str, Any], lang: str, state) -> Dict[str, Any]:
    """Deterministic (no key needed) plan card for a compound utterance."""
    steps = _intent_steps(intent, lang)
    token = uuid.uuid4().hex[:12]
    sess.pending_plan = {"steps": steps, "token": token, "fingerprint": _fingerprint(state), "lang": lang}
    body = "\n".join(f"{i}. {s['label']}" for i, s in enumerate(steps, start=1))
    reply = bi("Here is my plan - confirm to run it:", "هذه خطتي — أكّد لتشغيلها:")[lang] + "\n" + body
    sess.say("assistant", reply)
    return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(), "actions": []}


async def _run_plan_steps(sess: AgentSession, state, steps: List[Dict[str, Any]], lang: str,
                          start_index: int = 1) -> Tuple[List[Dict[str, Any]], List[str], Optional[List[Dict[str, Any]]]]:
    """Run plan steps sequentially, stopping at the first refusal. Returns
    (records, reply lines, deferred-remaining-steps-or-None)."""
    executor = ToolExecutor(state)
    executed: List[Dict[str, Any]] = []
    lines: List[str] = []
    deferred: Optional[List[Dict[str, Any]]] = None
    for offset, step in enumerate(steps):
        i = start_index + offset
        run = await _run_single_tool(sess, executor, step["tool"], step["args"], lang, origin=ORIGIN_CONFIRMED)
        executed.append(run["record"])
        lines.append(f"{i}. {run['reply']}")
        if not run["ok"]:
            lines.append(bi("Plan stopped here - fix the above and ask me again.",
                            "توقفت الخطة هنا — صحّح ما سبق وأعد الطلب.")[lang])
            break
        if step["tool"] in LONG_MODE_TOOLS and offset + 1 < len(steps):
            deferred = steps[offset + 1:]
            lines.append(bi(f"The plan continues automatically when this finishes ({len(deferred)} step(s) left).",
                            f"ستكمل الخطة تلقائياً عند انتهاء هذا ({len(deferred)} خطوة متبقية).")[lang])
            break
    return executed, lines, deferred


def _defer_plan(sess: AgentSession, steps: List[Dict[str, Any]], plan: Dict[str, Any], lang: str) -> None:
    sess.pending_plan = {"steps": steps, "token": plan.get("token", ""), "lang": lang,
                         "fingerprint": plan.get("fingerprint", ""), "auto": True}


async def _continue_auto_plan(sess: AgentSession, state, plan: Dict[str, Any]) -> None:
    lang = plan.get("lang", "en")
    executed, lines, deferred = await _run_plan_steps(sess, state, plan["steps"], lang)
    if deferred:
        _defer_plan(sess, deferred, plan, lang)
    if lines:
        sess.say("assistant", "\n".join(lines))


def _schedule_on_loop(coro) -> None:
    """Run a continuation coroutine on the uvicorn loop (called from the ROS
    thread). Without a live loop (unit tests, headless library use) it runs to
    completion on a throwaway loop instead of being dropped."""
    from . import server
    loop = getattr(server.state, "loop", None)
    try:
        if loop is not None and loop.is_running():
            asyncio.run_coroutine_threadsafe(coro, loop)
            return
    except Exception:
        pass
    try:
        asyncio.run(coro)
    except Exception:
        logger.exception("[AGENT] deferred plan continuation failed")


def _advance_auto_plans(new_stage: str) -> None:
    """Stage-watcher hook: continue or cancel deferred plan chains when a long
    mode ends. The plan is claimed (popped) BEFORE acting: exactly once."""
    claimed: List[Tuple[AgentSession, Dict[str, Any]]] = []
    for sess in list(_sessions.values()):
        plan = sess.pending_plan
        if plan is not None and plan.get("auto"):
            sess.pending_plan = None
            claimed.append((sess, plan))
    if not claimed:
        return
    from . import server
    if new_stage in PLAN_CONTINUES:
        for sess, plan in claimed:
            _schedule_on_loop(_continue_auto_plan(sess, server.state, plan))
    elif new_stage in PLAN_ABORTS or str(new_stage).startswith("FAULT"):
        for sess, plan in claimed:
            lang = plan.get("lang", "en")
            sess.say("assistant", bi("The rest of the plan is cancelled - the mode did not finish cleanly.",
                                     "أُلغيت بقية الخطة — لم ينتهِ النمط بنجاح.")[lang])
            sess.log_tool({"t": int(time.time()), "tool": "plan_abort", "args": {}, "result": {"stage": new_stage}})


# --- the turn --------------------------------------------------------------------

async def agent_turn(text: str, locale: Optional[str], state, client_id: str,
                     chat_fn=None) -> Dict[str, Any]:
    sess = _session(client_id)
    executor = ToolExecutor(state)
    lang = _lang(text, locale)
    sess.say("user", text)

    # 1. Fast path (never reaches a model).
    fp = fast_path_kind(text)
    if fp is not None:
        action = execute_fast_path(fp, state)
        sess.log_tool({"t": int(time.time()), "tool": fp, "args": {}, "result": action})
        sess.pending_plan = None
        sess.pending_arm = False
        reply = action_reply(fp, lang)
        sess.say("assistant", reply)
        return {"reply": reply, "source": "fastpath", "model": None,
                "agent": sess.snapshot(), "actions": [action]}

    # 2. Deterministic parser -> same executor.
    intent = parse_intent(text, {"rows": state.maze_rows, "cols": state.maze_cols})
    # R33a: is this utterance a QUESTION? (deterministic; a wh-word merely inside a command
    # the grammar matched does not count, a question mark or an opener does.)
    if intent["kind"] == "unknown":
        # A polite request in a form the grammar's imperatives miss ("ممكن تلف يمين" = «تلف» is the
        # second-person present of «لف»): re-try the same request without the framing.
        verdict_hint = classify_utterance(text)
        if verdict_hint.polite and not verdict_hint.is_question:
            for variant in polite_variants(text):
                alt = parse_intent(variant, {"rows": state.maze_rows, "cols": state.maze_cols})
                if alt["kind"] != "unknown":
                    intent = alt
                    break
    verdict = classify_utterance(text, grammar_action=intent["kind"] in ACTION_INTENT_KINDS)
    parser_reply = await _parser_turn(sess, executor, intent, lang, state, text, locale, chat_fn, verdict)
    if parser_reply is not None:
        return parser_reply

    # 3. LLM tool loop (only for utterances the grammar does not know).
    if chat_fn is None:
        from .assistant_llm import chat_with_tools as default_chat
        chat_fn = default_chat
    llm_result = await _llm_turn(sess, executor, text, locale, lang, state, chat_fn, verdict)
    return llm_result


def action_reply(kind: str, lang: str) -> str:
    if kind == "estop":
        return bi("E-STOP. Motors are cut and latched; DISARM, place the robot, then ARM to recover.",
                  "إيقاف طارئ. قُطعت المحركات وقُفلت؛ فك التسليح، ضع الروبوت، ثم سلّح للاستعادة.")[lang]
    return bi("Stopped.", "توقفت.")[lang]


def _parser_refusal_text(text: str, lang: str, state) -> str:
    """Turn a parser refusal (unknown-intent text) into a bilingual WHY + FIX.
    Returns '' when the text is not a deterministic refusal."""
    m = re.match(r"coordinates out of range: (\d+), (\d+)$", text)
    if m:
        return bi(f"Row {m.group(1)}, column {m.group(2)} is outside the {state.maze_rows}x{state.maze_cols} maze - nothing moved.",
                  f"الصف {m.group(1)}، العمود {m.group(2)} خارج متاهة {state.maze_rows}×{state.maze_cols} — لم يتحرك شيء.")[lang] \
            + " " + bi(f"Name a cell inside the maze: rows 1-{state.maze_rows}, columns 1-{state.maze_cols}.",
                       f"اختر خلية داخل المتاهة: الصفوف ١-{state.maze_rows}، الأعمدة ١-{state.maze_cols}.")[lang]
    m = re.match(r"(row|column) (\d+) is outside the maze; (rows|columns) start at 1$", text)
    if m:
        return bi(f"{m.group(1).capitalize()} {m.group(2)} is outside the maze - rows and columns start at 1. Nothing moved.",
                  f"{'الصف' if m.group(1) == 'row' else 'العمود'} {m.group(2)} خارج المتاهة — الترقيم يبدأ من ١. لم يتحرك شيء.")[lang]
    m = re.match(r"unsupported angle (\d+)$", text)
    if m:
        return bi(f"I can't turn {m.group(2)} degrees - this car only turns 90 left, 90 right, or 180.",
                  f"لا أستطيع اللف {m.group(2)} درجة — هذه السيارة تدور ٩٠ يميناً أو شمالاً أو ١٨٠ فقط.")[lang]
    if text.startswith("reverse is limited to 1 cell"):
        return bi("Reverse is limited to 1 cell (I have no rear sonar).",
                  "الرجوع محدود بخلية واحدة (لا يوجد حساس خلفي).")[lang]
    return ""


def _default_chat():
    from .assistant_llm import chat_with_tools
    return chat_with_tools


# --- question guard: deterministic readiness answers (R33a) ---------------------------

_MENTION_PATTERNS = (
    ("pause_scan", r"\b(?:pause|hold the scan)\b|إيقاف مؤقت|ايقاف مؤقت|نوقف المسح|نوقف الخريطة"),
    ("scan", r"\b(?:map|mapping|scan|scanning|survey|explore|exploring)\b|المسح|مسح|نمسح|امسح|الخريطة|خريطة|نرسم|نستكشف|استكشاف"),
    ("escape", r"\b(?:escape|escaping|exit|get out|way out|get us out)\b|الهروب|هروب|نهرب|اهرب|المخرج|نطلع|نخرج|نهربو"),
    ("manual", r"\bmanual\b|يدوي|يدوى"),
    ("arm", r"\barm\b|\barming\b|تسليح|نسلح"),
)


def _mentioned_action(text: str) -> Optional[str]:
    """Loose keyword read of WHICH mode a question talks about (never an action by itself)."""
    from .parse_intent import normalize_intent_text
    norm = normalize_intent_text(text or "")
    for kind, pattern in _MENTION_PATTERNS:
        if re.search(pattern, norm):
            return kind
    return None


def _offer_phrase(intent: Dict[str, Any], lang: str) -> str:
    """The exact phrase the owner can say; the grammar parses it back to the same intent (tested)."""
    kind = intent["kind"]
    if kind == "compound":
        sep = " then " if lang == "en" else " ثم "
        return sep.join(_offer_phrase(part, lang) for part in intent.get("parts", []))
    if kind == "forward":
        n = int(intent.get("cells", 1))
        return f"forward {n}" if lang == "en" else f"تقدم {n}"
    if kind == "turn":
        angle = intent.get("angle_deg", 90)
        if lang == "en":
            return {90: "turn right", -90: "turn left"}.get(angle, "turn 180")
        return {90: "لف يمين", -90: "لف شمال"}.get(angle, "لف 180")
    if kind == "goto":
        r, c = int(intent.get("row", 0)) + 1, int(intent.get("col", 0)) + 1
        return f"go to row {r} column {c}" if lang == "en" else f"روح للصف {r} العمود {c}"
    return {
        "scan": ("map the maze", "امسح المتاهة"), "escape": ("escape", "اهرب"),
        "manual": ("manual", "تحكم يدوي"), "pause_scan": ("pause", "إيقاف مؤقت"),
        "back": ("back", "ارجع"), "arm": ("arm", "تسليح"),
    }[kind][0 if lang == "en" else 1]


_AUTONOMOUS_KINDS = frozenset(("scan", "escape", "goto"))


def _readiness_line(intent: Dict[str, Any], status: Dict[str, Any], lang: str) -> str:
    """Yes/no readiness answer for the action a question talks about, from get_status."""
    parts = intent.get("parts") if intent["kind"] == "compound" else None
    first = (parts[0] if parts else intent)
    kind = first["kind"]
    cmd = _offer_phrase(intent, lang)
    robot_state = str(status.get("robot_state") or "")
    armed = bool(status.get("armed"))
    pose = status.get("pose") or {}
    trusted = bool(pose.get("pose_known", True)) and not pose.get("pose_provisional")
    stage = str((status.get("autonomy") or {}).get("stage") or "IDLE")
    busy = stage in ("EXPLORING", "ESCAPING", "NAVIGATING", "RETURNING", "SPEED_RUN", "SCANNING", "SCAN_STOPPING")

    if kind == "pause_scan":
        if stage == "SCANNING":
            return bi(f"Yes — a scan is running. Say '{cmd}' to pause it safely.",
                      f"نعم — المسح جارٍ. قل «{cmd}» لإيقافه مؤقتاً بأمان.")[lang]
        return bi("No scan is running, so there is nothing to pause.", "لا يوجد مسح جارٍ لأوقفه مؤقتاً.")[lang]
    if kind == "manual":
        return bi(f"Yes. Say '{cmd}' to stop autonomy and take over.", f"نعم. قل «{cmd}» لإيقاف النمط الذاتي وتسلّم التحكم.")[lang]
    if robot_state.startswith("FAULT"):
        return bi(f"No — a fault is latched ({robot_state}). Recover first: tap a mission in the app (it re-arms the car), "
                  f"or tap my square under Place the car if I moved. I can't clear a fault myself.",
                  f"لا — يوجد عطل مثبّت ({robot_state}). استعادة أولاً: انقر مهمة في التطبيق (تعيد تشغيل المحركات)، "
                  f"أو انقر مربعي تحت ضع السيارة إن تحركت. لا أستطيع إزالة العطل بنفسي.")[lang]
    if kind == "arm":
        if armed:
            return bi("The motors are already armed.", "المحركات مسلّحة بالفعل.")[lang]
        return bi(f"The motors are disarmed. Say '{cmd}' and confirm to arm them.",
                  f"المحركات مفصولة. قل «{cmd}» ثم أكّد لتسليحها.")[lang]
    if not armed:
        return bi(f"Not yet — the motors are disarmed. Say 'arm' and confirm, then say '{cmd}'.",
                  f"ليس بعد — المحركات مفصولة. قل «تسليح» ثم أكّد، ثم قل «{cmd}».")[lang]
    if busy:
        return bi(f"Not right now — a mode is already running ({stage}). Say 'pause' or 'stop' first, then '{cmd}'.",
                  f"ليس الآن — هناك نمط يعمل ({stage}). قل «إيقاف مؤقت» أو «قف» أولاً، ثم «{cmd}».")[lang]
    if (kind in _AUTONOMOUS_KINDS or kind == "back") and not trusted:
        return bi(f"Not yet — I can't trust my position or facing (I may have been moved, or a turn did not finish). "
                  f"Say 'recover' to place me again, then say '{cmd}'.",
                  f"ليس بعد — لا أثق بموقعي أو باتجاهي (ربما حُرّكت أو لم يكتمل لفّ). قل «استعادة» لإعادة وضعي، ثم قل «{cmd}».")[lang]
    verb = bi("to start", "للبدء")[lang] if (kind in _AUTONOMOUS_KINDS or intent["kind"] == "compound") else bi("to do it", "لأنفّذه")[lang]
    return bi(f"Yes — the robot is armed and placed. Say '{cmd}' {verb}.",
              f"نعم — الروبوت مسلّح وموضوع في مكانه. قل «{cmd}» {verb}.")[lang]


async def _question_offer_turn(sess, executor, intent, lang, state) -> Dict[str, Any]:
    """The utterance is a QUESTION about an action: read the state, answer yes/no with the
    reason, OFFER the phrase. No motion/mode tool runs and no card is created."""
    sess.pending_plan = None
    run = await _run_single_tool(sess, executor, "get_status", {}, lang)
    if run["ok"]:
        reply = _readiness_line(intent, run.get("detail") or {}, lang)
    else:
        reply = run["reply"]
    sess.say("assistant", reply)
    return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(),
            "actions": [run["record"]]}


async def _parser_turn(sess, executor, intent, lang, state, text, locale, chat_fn,
                       verdict: Optional[Verdict] = None) -> Optional[Dict[str, Any]]:
    kind = intent["kind"]
    verdict = verdict or Verdict("plain")

    if kind == "confirm":
        return None  # confirmation of plans is handled by /api/assistant/confirm;
        # an inline "confirm" with no pending plan falls through to the LLM/unknown path.
    if kind == "cancel":
        had = bool(sess.pending_plan or sess.pending_arm)
        sess.pending_plan = None
        sess.pending_arm = False
        reply = bi("Cancelled." if had else "Cancelled - nothing was pending.",
                   "أُلغي." if had else "أُلغي — لا يوجد إجراء معلّق.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(), "actions": []}

    if kind == "help":
        reply = HELP_TEXT[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(), "actions": []}

    # R33a question guard: a QUESTION never reaches a motion/mode/arm path, not even as a
    # card. The grammar's action is answered with a readiness read + the phrase to say.
    if verdict.is_question and kind in ACTION_INTENT_KINDS:
        if verdict.yes_no or readiness_style(text):
            return await _question_offer_turn(sess, executor, intent, lang, state)
        return await _llm_turn(sess, executor, text, locale, lang, state, chat_fn or _default_chat(), verdict)

    if kind == "compound":
        # BUG-1: both halves of "map the maze then go to the exit" become ONE
        # plan card with ONE confirm - deterministic, no key needed.
        return await _compound_plan_turn(sess, intent, lang, state)

    if kind == "unknown":
        # A deterministic clarification exists for some refusals (out-of-range
        # cell, bad angle): say it BEFORE reaching for a model, so the owner
        # gets a real answer with or without a key (BUG-4 clarification).
        refusal = _parser_refusal_text(intent.get("text") or "", lang, state)
        if refusal:
            sess.say("assistant", refusal)
            return {"reply": refusal, "source": "grammar", "model": None, "agent": sess.snapshot(), "actions": []}
        # A yes/no question that names a mode ("are we ready to start mapping?") is answered
        # deterministically: readiness read + the phrase to say. No model, no motion.
        if verdict.is_question and verdict.yes_no and readiness_style(text):
            mention = _mentioned_action(text)
            if mention is not None:
                return await _question_offer_turn(sess, executor, {"kind": mention}, lang, state)
        # Free-form: try the LLM (caller decides availability), else offline answer.
        if chat_fn is None:
            chat_fn = _default_chat()
        try:
            return await _llm_turn(sess, executor, text, locale, lang, state, chat_fn, verdict)
        except Exception:
            reply = bi("I did not understand that request. " + HELP_TEXT["en"],
                       "لم أفهم الطلب. " + HELP_TEXT["ar"])[lang]
            sess.say("assistant", reply)
            return {"reply": reply, "source": "fallback", "model": None, "agent": sess.snapshot(), "actions": []}

    if kind in READ_KIND_TO_TOOL:
        tool = READ_KIND_TO_TOOL[kind]
        run = await _run_single_tool(sess, executor, tool, {}, lang)
        reply = _format_read(kind, run.get("detail") or {}, lang) if run["ok"] else run["reply"]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(),
                "actions": [run["record"]]}

    if kind == "arm":
        # Proposal only: the confirm (agent_confirm) is the authorization.
        # Under a latched fault, arming cannot succeed - answer with WHY + the
        # fix instead of a dead card (R31 BUG-4: the old reply was a bare "Done.").
        if str(state.robot_state).startswith("FAULT"):
            reply = bi(f"Can't arm: a fault is latched ({state.robot_state}). Recover first: tap a mission in the app (it re-arms the car), or tap my square under Place the car if I moved. I can't clear a fault myself.",
                       f"لا يمكن التسليح: يوجد عطل مثبّت ({state.robot_state}). استعادة أولاً: انقر مهمة في التطبيق (تعيد تشغيل المحركات)، أو انقر مربعي تحت ضع السيارة إن تحركت. لا أستطيع إزالة العطل بنفسي.")[lang]
            sess.say("assistant", reply)
            return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(), "actions": []}
        sess.pending_arm = True
        reply = bi("Arming the motors needs your confirmation - say 'confirm' or press ARM MOTORS.",
                   "تسليح المحركات يحتاج تأكيدك — قل «تأكيد» أو اضغط زر التسليح.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "grammar", "model": None, "agent": sess.snapshot(), "actions": []}

    if kind in MOTION_KIND_TO_TOOL:
        tool, argfn = MOTION_KIND_TO_TOOL[kind]
        args = argfn(intent)
        sess.pending_plan = None
        run = await _run_single_tool(sess, executor, tool, args, lang)
        # Disarmed motion ask -> auto-suggest the arm card (owner still confirms).
        if not run["ok"] and run["record"].get("code") == "not_armed":
            sess.pending_arm = True
            fix = bi("Say 'arm' and confirm, or press ARM MOTORS.", "قل «تسليح» ثم أكّد، أو اضغط زر التسليح.")[lang]
            run["reply"] = run["reply"] + " " + fix
        sess.say("assistant", run["reply"])
        return {"reply": run["reply"], "source": "grammar", "model": None, "agent": sess.snapshot(),
                "actions": [run["record"]]}

    return None


def _llm_confirm_card_line(steps: List[Dict[str, Any]], lang: str) -> str:
    """Owner-facing text of the card for model-inferred actions."""
    if len(steps) == 1:
        return bi(f"I understood: {steps[0]['label']} \u2014 Confirm / Cancel",
                  f"فهمت: {steps[0]['label']} \u2014 أكّد / ألغِ")[lang]
    return bi("Here is my plan - confirm to run it:", "هذه خطتي — أكّد لتشغيلها:")[lang]


def _blocked_question_line(tool: str, args: Dict[str, Any], lang: str) -> str:
    """Offer for a question whose model reply proposed a motion/mode tool that the guard dropped."""
    intent = _tool_to_intent(tool, args)
    phrase = _offer_phrase(intent, lang) if intent else ""
    if not phrase:
        return bi("That was a question, so nothing moved.", "كان ذلك سؤالاً، فلم يتحرك شيء.")[lang]
    return bi(f"That was a question, so nothing moved. Say '{phrase}' if you want me to do it.",
              f"كان ذلك سؤالاً، فلم يتحرك شيء. قل «{phrase}» إن أردت أن أنفّذه.")[lang]


def _tool_to_intent(tool: str, args: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    table = {"move_forward": {"kind": "forward", "cells": int(args.get("cells", 1) or 1)},
             "move_back": {"kind": "back"},
             "turn": {"kind": "turn", "angle_deg": args.get("angle_deg", 90)},
             "start_scan": {"kind": "scan"}, "pause_scan": {"kind": "pause_scan"},
             "start_escape": {"kind": "escape"}, "set_mode_manual": {"kind": "manual"}}
    if tool == "goto_cell":
        try:
            return {"kind": "goto", "row": int(args.get("row", 0)), "col": int(args.get("col", 0))}
        except (TypeError, ValueError):
            return None
    return table.get(tool)


async def _llm_turn(sess, executor, text, locale, lang, state, chat_fn,
                    verdict: Optional[Verdict] = None) -> Dict[str, Any]:
    """The model path. R33a policy: every tool call here has ORIGIN=llm. Reads, halt and
    disarm run at once; a motion/mode tool NEVER runs - it becomes a confirm card - and on a
    QUESTION turn it is dropped altogether (the owner is told the phrase to say)."""
    from .assistant_llm import build_grounding_snapshot, ToolsUnsupportedError
    question = bool(verdict and verdict.is_question)
    deadline = time.monotonic() + TURN_BUDGET_S
    locale_line = (f"\nLocale: {locale or 'en-US'}" if lang == "en" else
                   f"\nLocale: {locale or 'ar'} (a UI language tag only - take the Arabic dialect from the own words)")
    messages: List[Dict[str, Any]] = [
        {"role": "system", "content": SYSTEM_PROMPT},
        {"role": "system", "content": "ROBOT_TELEMETRY_SNAPSHOT\n" + build_grounding_snapshot(state) + locale_line},
    ]
    if question:
        messages.append({"role": "system", "content":
                         "THE OWNER'S LAST MESSAGE IS A QUESTION. Answer it from read tools (get_status first). "
                         "Motion, mode and arm tools are not available this turn. If the action is possible, OFFER it by "
                         "naming the phrase to say (e.g. \"Say 'map the maze' to start.\"); never claim it has started."})
    turn_tools = QUESTION_TURN_TOOL_SPECS if question else TOOL_SPECS
    for msg in sess.history[-(HISTORY_KEEP - 2):]:
        messages.append({"role": msg["role"], "content": msg["content"]})
    if messages[-1]["content"] != text or messages[-1]["role"] != "user":
        messages.append({"role": "user", "content": text})

    executed: List[Dict[str, Any]] = []
    proposed_actions: List[Dict[str, Any]] = []
    blocked_actions: List[Dict[str, Any]] = []
    tool_calls_used = 0
    final_text = ""
    model_name = None
    tools_ok = True

    try:
        for _ in range(MAX_LLM_ITERATIONS):
            if time.monotonic() > deadline:
                final_text = bi("I stopped after hitting my turn time budget; ask me to continue.",
                                "توقفت بعد بلوغ حد الوقت؛ اطلب من المتابعة.")[lang]
                break
            response = await chat_fn(messages, locale, turn_tools)
            model_name = response.get("model", model_name)
            choice = response.get("choice") or {}
            message = choice.get("message") or {}
            tool_calls = message.get("tool_calls") or []

            if not tool_calls:
                content = (message.get("content") or "").strip()
                if content:
                    final_text = content
                    break
                # Empty content, no tool call (R31 BUG-4): never reply "Done."
                if blocked_actions and not proposed_actions:
                    final_text = _blocked_question_line(blocked_actions[0]["tool"], blocked_actions[0]["args"], lang)
                else:
                    final_text = _empty_llm_reply(executed, lang)
                break

            messages.append({"role": "assistant", "content": None, "tool_calls": tool_calls})
            for call in tool_calls:
                tool_calls_used += 1
                if tool_calls_used > MAX_TOOL_CALLS_PER_TURN:
                    final_text = bi("I hit my per-turn action limit; ask me to continue.",
                                    "بلغت حد الإجراءات في هذا الطلب؛ اطلب المتابعة.")[lang]
                    break
                name = (call.get("function") or {}).get("name", "")
                raw_args = (call.get("function") or {}).get("arguments", "{}")
                try:
                    args = dict(json.loads(raw_args or "{}"))
                except Exception:
                    args = None
                if args is None:
                    messages.append({"role": "tool", "tool_call_id": call.get("id", ""),
                                     "content": '{"error": "invalid JSON arguments"}'})
                    continue
                if name not in TOOL_NAMES:
                    messages.append({"role": "tool", "tool_call_id": call.get("id", ""),
                                     "content": '{"error": "unknown tool", "fix": "use only declared tools"}'})
                    continue
                decision = decide_tool_call(ORIGIN_LLM, name, question)
                if decision == DECISION_BLOCKED:
                    blocked_actions.append({"tool": name, "args": args})
                    sess.log_tool({"t": int(time.time()), "tool": name, "args": args,
                                   "result": {"tool": name, "args": args, "result": "blocked", "origin": ORIGIN_LLM,
                                              "code": "question_guard"}})
                    messages.append({"role": "tool", "tool_call_id": call.get("id", ""),
                                     "content": json.dumps({"ok": False, "blocked": "the user asked a QUESTION; nothing ran",
                                                            "fix": "answer from read tools and offer the command phrase"})})
                    continue
                if decision == DECISION_CONFIRM:
                    proposed_actions.append({"id": call.get("id", ""), "tool": name, "args": args})
                    messages.append({"role": "tool", "tool_call_id": call.get("id", ""),
                                     "content": '{"status": "shown to the owner as a Confirm card; NOT executed yet"}'})
                    continue
                run = await _run_single_tool(sess, executor, name, args, lang, origin=ORIGIN_LLM)
                executed.append(run["record"])
                if name == "request_arm" and run["ok"]:
                    sess.pending_arm = True
                content = {"ok": run["ok"]}
                content.update(run.get("detail") or {})
                if not run["ok"]:
                    content["why"] = run["record"].get("why", {}).get("en", "")
                    content["fix"] = run["record"].get("fix", {}).get("en", "")
                messages.append({"role": "tool", "tool_call_id": call.get("id", ""),
                                 "content": json.dumps(content, ensure_ascii=False, default=str)})
            else:
                continue
            break  # tool-call budget hit inside the for-call loop
        else:
            final_text = bi("I stopped after too many steps; ask me to continue.",
                            "توقفت بعد خطوات كثيرة؛ اطلب المتابعة.")[lang]
    except ToolsUnsupportedError as exc:
        tools_ok = False
        reason = str(exc)
        if "no API key" in reason:
            final_text = bi("AI answers need a Groq key on the laptop. Built-in commands still work. " + HELP_TEXT["en"],
                            "إجابات الذكاء الاصطناعي تحتاج مفتاح Groq على الحاسوب. الأوامر المدمجة تعمل. " + HELP_TEXT["ar"])[lang]
        elif "rate limited" in reason:
            final_text = bi("The AI service is busy right now. Built-in commands still work. " + HELP_TEXT["en"],
                            "خدمة الذكاء الاصطناعي مشغولة الآن. الأوامر المدمجة تعمل. " + HELP_TEXT["ar"])[lang]
        else:
            final_text = bi("This AI model cannot run tools right now, so I used the built-in command grammar. "
                            + HELP_TEXT["en"],
                            "هذا النموذج لا يدعم الأدوات حالياً، فاستخدمت قواعد الأوامر المدمجة. " + HELP_TEXT["ar"])[lang]
    except Exception:
        final_text = bi("The assistant is offline. " + HELP_TEXT["en"],
                        "المساعد غير متصل. " + HELP_TEXT["ar"])[lang]

    if not tools_ok and not proposed_actions:
        # The model died AFTER a read tool succeeded (rate limit, timeout): the
        # owner still gets the facts that were read, not a generic help dump.
        for rec in reversed(executed):
            if rec.get("tool") == "get_status" and rec.get("result") == "ok":
                final_text = (_format_read("status", rec.get("detail") or {}, lang) + " "
                              + bi("(The AI service stopped answering, so this is the raw read.)",
                                   "(خدمة الذكاء الاصطناعي توقفت عن الرد، فهذه القراءة المباشرة.)")[lang])
                break

    # R33a: a model-inferred motion/mode action NEVER runs directly. One step -> a
    # "I understood: ... Confirm / Cancel" card; several -> a numbered plan. Either way the
    # card carries a single-use token and nothing has moved until the owner confirms.
    if proposed_actions and tools_ok:
        steps = [{"tool": a["tool"], "args": a["args"],
                  "label": _plan_label(a["tool"], a["args"], lang)}
                 for a in proposed_actions]
        token = uuid.uuid4().hex[:12]
        sess.pending_plan = {"steps": steps, "token": token, "fingerprint": _fingerprint(state),
                             "lang": lang, "origin": ORIGIN_LLM}
        final_text = _llm_confirm_card_line(steps, lang)
    elif blocked_actions and tools_ok and not final_text.strip():
        final_text = _blocked_question_line(blocked_actions[0]["tool"], blocked_actions[0]["args"], lang)
    if not final_text.strip():
        final_text = _empty_llm_reply(executed, lang)      # never an empty/"Done." reply (BUG-4)
    sess.say("assistant", final_text)
    source = "llm" if tools_ok else "grammar"
    return {"reply": final_text, "source": source, "model": model_name,
            "agent": sess.snapshot(), "actions": executed}


# --- confirmations (POST /api/assistant/confirm) --------------------------------

async def agent_confirm(decision: str, token: Optional[str], state, client_id: str,
                        locale: Optional[str]) -> Dict[str, Any]:
    sess = _session(client_id)
    lang = "ar" if (locale or "").lower().startswith("ar") else "en"

    if decision == "cancel":
        had = bool(sess.pending_plan or sess.pending_arm)
        sess.pending_plan = None
        sess.pending_arm = False
        reply = bi("Cancelled." if had else "Nothing was pending to cancel.",
                   "أُلغي." if had else "لا يوجد إجراء معلّق للإلغاء.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": []}

    if decision != "confirm":
        reply = bi("Unknown confirmation decision.", "قرار تأكيد غير معروف.")[lang]
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": []}

    # Pending ARM: the single tap is the authorization.
    if sess.pending_arm:
        sess.pending_arm = False
        from . import server
        try:
            await server.post_arm()
        except server.HTTPException as exc:
            why = str(exc.detail)
            reply = bi(f"Arm failed: {why}", f"فشل التسليح: {why}")[lang]
            record = {"tool": "arm", "args": {}, "result": "refused", "why": {"en": why, "ar": why}}
            sess.log_tool({"t": int(time.time()), "tool": "arm", "args": {}, "result": record})
            sess.say("assistant", reply)
            return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": [record]}
        record = {"tool": "arm", "args": {}, "result": "ok"}
        sess.log_tool({"t": int(time.time()), "tool": "arm", "args": {}, "result": record})
        reply = bi("Motors armed.", "تم تسليح المحركات.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": [record]}

    plan = sess.pending_plan
    if plan is None:
        reply = bi("There is no pending action to confirm.", "لا يوجد إجراء بانتظار التأكيد.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": []}
    if plan.get("auto"):
        reply = bi("This plan is already confirmed - it continues automatically when the current mode finishes. Say 'cancel' to drop the rest.",
                   "هذه الخطة مؤكَّدة بالفعل — تُكمل تلقائياً عند انتهاء النمط الحالي. قل «إلغاء» لإسقاط الباقي.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": []}
    if token and token != plan["token"]:
        reply = bi("That confirmation no longer matches - say the command again.",
                   "هذا التأكيد لم يعد مطابقاً — أعد الطلب.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": []}
    if plan["fingerprint"] != _fingerprint(state):
        sess.pending_plan = None
        reply = bi("The robot state changed since I proposed the plan - say the command again.",
                   "تغيرت حالة الروبوت منذ اقتراح الخطة — أعد الطلب.")[lang]
        sess.say("assistant", reply)
        return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": []}

    sess.pending_plan = None
    executed, lines, deferred = await _run_plan_steps(sess, state, plan["steps"], lang)
    if deferred:
        # The confirmed plan continues automatically when the running mode ends
        # (still ONE confirm for the whole chain - BUG-1).
        _defer_plan(sess, deferred, plan, lang)
    reply = "\n".join(lines)
    sess.say("assistant", reply)
    return {"reply": reply, "source": "confirm", "agent": sess.snapshot(), "actions": executed}
