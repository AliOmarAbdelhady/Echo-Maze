"""
assistant_llm.py
~~~~~~~~~~~~~~~~
Reply-only optional LLM layer for EchoMaze assistant.
Answers user questions strictly grounded in robot telemetry snapshot.
Never executes commands or actions.
"""

from __future__ import annotations

import json
import logging
import os
import re
import time
from typing import Any, Dict, List, Optional, Tuple

import httpx

logger = logging.getLogger("echomaze_ui_bridge.assistant_llm")

GROQ_CHAT_URL = "https://api.groq.com/openai/v1/chat/completions"
GROQ_MODELS_URL = "https://api.groq.com/openai/v1/models"
DEFAULT_TIMEOUT_S = 6.0
MAX_TOKENS = 220
TEMPERATURE = 0.3
MAX_REPLY_CHARS = 600
MAX_SNAPSHOT_BYTES = 4096

# Cached model resolution: (model_name, timestamp_monotonic)
_cached_model_info: Optional[Tuple[str, float]] = None
_MODEL_CACHE_TTL_S = 3600.0
_shared_client: Optional[httpx.AsyncClient] = None


async def get_http_client() -> httpx.AsyncClient:
    global _shared_client
    if _shared_client is None or _shared_client.is_closed:
        _shared_client = httpx.AsyncClient(
            timeout=DEFAULT_TIMEOUT_S,
            headers={"User-Agent": "EchoMaze/1.0"},
            limits=httpx.Limits(max_keepalive_connections=5, keepalive_expiry=30.0),
        )
    return _shared_client


def strip_control_chars(text: str) -> str:
    """Strip ASCII control characters except standard whitespace (newline, tab, CR)."""
    return "".join(
        ch for ch in text
        if ch in "\n\r\t" or (ord(ch) >= 32 and ord(ch) != 127)
    )


def is_arabic_locale_or_text(text: str, locale: Optional[str] = None) -> bool:
    """Return True if locale starts with 'ar' or text contains Arabic characters."""
    if locale and locale.strip().lower().startswith("ar"):
        return True
    return bool(re.search(r"[\u0600-\u06ff\u0750-\u077f\u08a0-\u08ff\ufb50-\ufdff\ufe70-\ufeff]", text))


def load_api_key() -> Tuple[Optional[str], str]:
    """
    Load Groq API key from environment variable GROQ_API_KEY or ~/.config/echomaze/assistant.env.
    NEVER logs, prints, or embeds the key.
    Returns (key, provider). If no key is found, returns (None, "").
    """
    env_key = os.environ.get("GROQ_API_KEY")
    if env_key and env_key.strip():
        return env_key.strip(), "groq"

    # Check ~/.config/echomaze/assistant.env
    env_file = os.path.expanduser("~/.config/echomaze/assistant.env")
    if os.path.isfile(env_file):
        try:
            with open(env_file, "r", encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith("#"):
                        continue
                    if "=" in line:
                        k, v = line.split("=", 1)
                        k = k.strip()
                        v = v.strip().strip("'\"")
                        if k == "GROQ_API_KEY" and v:
                            return v, "groq"
                        if k == "GEMINI_API_KEY" and v and not env_key:
                            # TODO: Implement full Gemini provider when requested
                            pass
        except Exception:
            pass

    gemini_key = os.environ.get("GEMINI_API_KEY")
    if gemini_key and gemini_key.strip():
        # TODO: Implement full Gemini provider when requested
        pass

    return None, ""


class AssistantRateLimiter:
    """
    Rate limiter enforcing:
    - 1 request per 2 seconds per client
    - 10 requests per minute global cap
    - Backoff after HTTP 429 (default 10s backoff)
    """
    def __init__(self):
        self.client_last_request: Dict[str, float] = {}
        self.global_requests: List[float] = []
        self.backoff_until: float = 0.0

    def check(self, client_id: str, per_client: bool = True) -> Optional[str]:
        now = time.monotonic()
        if now < self.backoff_until:
            rem = max(1, int(self.backoff_until - now))
            return f"Service backing off due to upstream rate limits ({rem}s remaining)."

        last_req = self.client_last_request.get(client_id, 0.0)
        if per_client and now - last_req < 2.0:
            return "Per-client rate limit exceeded: maximum 1 request per 2 seconds."

        # Prune older than 60s
        self.global_requests = [t for t in self.global_requests if now - t < 60.0]
        if len(self.global_requests) >= 10:
            return "Global rate limit exceeded: maximum 10 requests per minute."

        return None

    def record_success(self, client_id: str):
        now = time.monotonic()
        self.client_last_request[client_id] = now
        self.global_requests.append(now)

    def record_429(self, backoff_seconds: float = 10.0):
        self.backoff_until = time.monotonic() + backoff_seconds

    def reset(self):
        """Reset limits (for test isolation)."""
        self.client_last_request.clear()
        self.global_requests.clear()
        self.backoff_until = 0.0


rate_limiter = AssistantRateLimiter()


class ToolsUnsupportedError(Exception):
    """The provider/model rejected the 'tools' parameter (no function calling).
    The agent falls back to the deterministic parser when this is raised."""


# Models known (Groq docs, 2026-11) to support OpenAI-style tool calling, in
# preference order. resolve_model(needs_tools=True) picks the first available;
# models that answered 400 "tools not supported" are remembered and skipped.
TOOL_CAPABLE_MODELS = (
    "llama-3.3-70b-versatile",
    "llama-3.1-8b-instant",
    "qwen/qwen3-32b",
    "openai/gpt-oss-120b",
    "openai/gpt-oss-20b",
    "moonshotai/kimi-k2-instruct",
    "deepseek-r1-distill-llama-70b",
)
_tools_unsupported: set = set()


def build_grounding_snapshot(state: Any) -> str:
    """
    Build a compact whitelist JSON snapshot from in-memory state:
    - robot state;
    - battery (if present);
    - ranges;
    - autonomy mode/stage;
    - scan coverage/frontier;
    - pose;
    - last 8 decisions (the why);
    - map size and known-wall count.
    Strips control characters and caps at 4 KB.
    """
    # 1. Robot state
    robot_state_str = str(getattr(state, "robot_state", "DISARMED"))
    armed = bool(getattr(state, "armed", False))
    connected = bool(getattr(state, "connected", True))

    # 2. Battery (if present)
    battery = None
    battery_pct = getattr(state, "battery_pct", None)
    battery_mv = getattr(state, "battery_mv", None)
    if battery_pct is not None or battery_mv is not None:
        battery = {
            "percent": battery_pct,
            "millivolts": battery_mv,
        }

    # 3. Ranges
    ranges = {
        "front_mm": getattr(state, "front_range_mm", None),
        "left_mm": getattr(state, "left_range_mm", None),
        "right_mm": getattr(state, "right_range_mm", None),
    }

    # 4. Autonomy mode/stage
    autonomy = {
        "mode": getattr(state, "autonomy_mode", "MANUAL"),
        "stage": getattr(state, "autonomy_stage", "IDLE"),
        "fault_reason": getattr(state, "autonomy_fault_reason", ""),
    }

    # 5. Scan coverage / frontier
    autonomy_scan = getattr(state, "autonomy_scan", None)
    coverage = None
    frontier_cells = None
    if isinstance(autonomy_scan, dict):
        coverage = autonomy_scan.get("coverage")
        frontier_cells = autonomy_scan.get("frontier_count")
    if coverage is None:
        coverage = getattr(state, "explored_percent", None)

    scan_info = {
        "coverage_percent": coverage,
        "frontier_count": frontier_cells,
    }

    # 6. Pose
    pose_heading = getattr(state, "pose_heading", 0)
    heading_labels = ("N", "E", "S", "W")
    heading_str = heading_labels[pose_heading % 4] if isinstance(pose_heading, int) else str(pose_heading)
    pose = {
        "row": getattr(state, "pose_row", 0),
        "col": getattr(state, "pose_col", 0),
        "heading": heading_str,
        "inside_maze": getattr(state, "pose_inside_maze", True),
        "pose_known": getattr(state, "pose_known", True),
    }

    # 7. Last 8 decisions (the why)
    raw_decisions = list(getattr(state, "autonomy_decisions", []) or [])
    recent_decisions = []
    for d in raw_decisions[-8:]:
        if isinstance(d, dict):
            recent_decisions.append({
                "action": strip_control_chars(str(d.get("action", ""))),
                "why": strip_control_chars(str(d.get("why") or d.get("reason", ""))),
                "cell": d.get("cell"),
            })
        elif isinstance(d, str):
            recent_decisions.append({"why": strip_control_chars(d)})

    # 8. Map size & known wall count
    rows = getattr(state, "maze_rows", 8)
    cols = getattr(state, "maze_cols", 8)
    known_walls = 0
    map_payload = getattr(state, "map_payload", None)
    if isinstance(map_payload, dict):
        stats = map_payload.get("stats")
        if isinstance(stats, dict) and "occupied_cells" in stats:
            known_walls = stats["occupied_cells"]
        elif "data" in map_payload and isinstance(map_payload["data"], list):
            known_walls = sum(1 for c in map_payload["data"] if isinstance(c, (int, float)) and c > 50)

    map_info = {
        "rows": rows,
        "cols": cols,
        "known_wall_count": known_walls,
    }

    snapshot_data = {
        "robot_state": robot_state_str,
        "armed": armed,
        "connected": connected,
        "battery": battery,
        "ranges": ranges,
        "autonomy": autonomy,
        "scan": scan_info,
        "pose": pose,
        "recent_decisions": recent_decisions,
        "map": map_info,
    }

    raw_json = json.dumps(snapshot_data, ensure_ascii=False)
    cleaned_json = strip_control_chars(raw_json)

    # Cap size at 4 KB (4096 bytes)
    encoded = cleaned_json.encode("utf-8")
    if len(encoded) > MAX_SNAPSHOT_BYTES:
        cleaned_json = encoded[:MAX_SNAPSHOT_BYTES].decode("utf-8", errors="ignore")

    return cleaned_json


async def resolve_model(client: httpx.AsyncClient, api_key: str, needs_tools: bool = False) -> str:
    """
    Select model:
    - ECHOMAZE_LLM_MODEL env var if configured (the explicit override,
      always honoured even when it is not tool-capable).
    - Cached resolved model if valid (and tool-capable when needs_tools).
    - Otherwise query GET /openai/v1/models (never printing the key). With
      needs_tools, prefer models known to support tool calling; models that
      answered 400 on 'tools' are remembered and skipped.
    """
    global _cached_model_info

    configured = os.environ.get("ECHOMAZE_LLM_MODEL")
    if configured and configured.strip():
        return configured.strip()

    now = time.monotonic()
    if _cached_model_info:
        model, cached_at = _cached_model_info
        if now - cached_at < _MODEL_CACHE_TTL_S:
            if not needs_tools or model not in _tools_unsupported:
                return model

    # Query Groq models
    selected = "llama-3.3-70b-versatile"
    try:
        resp = await client.get(
            GROQ_MODELS_URL,
            headers={"Authorization": f"Bearer {api_key}"},
            timeout=5.0,
        )
        if resp.status_code == 200:
            data = resp.json().get("data", [])
            ids = [m.get("id", "") for m in data if isinstance(m, dict)]
            # Filter chat models (exclude whisper, guard, tts, speech, safeguard models)
            non_chat = ("whisper", "guard", "orpheus", "safeguard", "tts", "embedding")
            chat_ids = [m for m in ids if not any(nc in m.lower() for nc in non_chat)]

            if needs_tools:
                # Preference 1: known tool-capable models actually offered.
                for preferred in TOOL_CAPABLE_MODELS:
                    if preferred in chat_ids and preferred not in _tools_unsupported:
                        selected = preferred
                        break
                else:
                    # Preference 2: any chat model not yet known-bad with tools.
                    usable = [m for m in chat_ids if m not in _tools_unsupported]
                    if usable:
                        selected = usable[0]
            elif "llama-3.3-70b-versatile" in ids:
                selected = "llama-3.3-70b-versatile"
            elif "llama-3.1-8b-instant" in ids:
                selected = "llama-3.1-8b-instant"
            else:
                for candidate in chat_ids:
                    if "llama-3.3" in candidate:
                        selected = candidate
                        break
                else:
                    for candidate in chat_ids:
                        if "llama-3.1" in candidate:
                            selected = candidate
                            break
                    else:
                        for candidate in chat_ids:
                            if "llama" in candidate:
                                selected = candidate
                                break
                        else:
                            for candidate in chat_ids:
                                if "qwen" in candidate:
                                    selected = candidate
                                    break
                            else:
                                for candidate in chat_ids:
                                    if "allam" in candidate:
                                        selected = candidate
                                        break
                                else:
                                    if chat_ids:
                                        selected = chat_ids[0]
    except Exception:
        pass

    _cached_model_info = (selected, now)
    return selected


SYSTEM_PROMPT = (
    "You are Echo, the EchoMaze robot's voice.\n"
    "Answer ONLY from the snapshot provided in the prompt, briefly and accurately.\n"
    "Answer in the user's language (Arabic if the locale is ar or the question is Arabic; otherwise English).\n"
    "Say \"I don't have that information\" for anything else (or in Arabic: \"ليس لدي هذه المعلومات\").\n"
    "You cannot move or control the robot: tell the user to use the commands/buttons.\n"
    "Never execute commands, never produce tool calls or code blocks. Output plain text only."
)


async def ask_assistant(
    question: str,
    locale: Optional[str],
    state: Any,
    client_id: str = "default",
    http_client: Optional[httpx.AsyncClient] = None,
) -> Dict[str, Any]:
    """
    Process question against robot snapshot.
    Returns:
      {"reply": str, "source": "llm"|"unavailable"|"fallback", "model": Optional[str]}
    """
    api_key, _ = load_api_key()
    if not api_key:
        return {
            "reply": "AI answers need a Groq key on the laptop",
            "source": "unavailable",
            "model": None,
        }

    is_ar = is_arabic_locale_or_text(question, locale)

    # Rate limiting check
    limit_err = rate_limiter.check(client_id)
    if limit_err:
        fallback_msg = (
            "عذراً، تجاوزت حد الطلبات المسموح به. يرجى الانتظار قليلاً."
            if is_ar
            else "Rate limit exceeded. Please wait a moment before asking again."
        )
        return {
            "reply": fallback_msg,
            "source": "fallback",
            "model": None,
        }

    # Build snapshot
    snapshot_str = build_grounding_snapshot(state)

    user_message = (
        f"<ROBOT_TELEMETRY_SNAPSHOT>\n{snapshot_str}\n</ROBOT_TELEMETRY_SNAPSHOT>\n\n"
        f"User question: {strip_control_chars(question)}\n"
        f"Locale: {locale or 'en-US'}"
    )

    should_close_client = False
    client = http_client
    if client is None:
        client = await get_http_client()
        should_close_client = False

    try:
        model = await resolve_model(client, api_key)

        request_body = {
            "model": model,
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_message},
            ],
            "max_tokens": MAX_TOKENS,
            "temperature": TEMPERATURE,
        }

        resp = await client.post(
            GROQ_CHAT_URL,
            headers={
                "Authorization": f"Bearer {api_key}",
                "Content-Type": "application/json",
            },
            json=request_body,
            timeout=DEFAULT_TIMEOUT_S,
        )

        if resp.status_code == 429:
            rate_limiter.record_429(10.0)
            fallback_msg = (
                "عذراً، خدمة الذكاء الاصطناعي مشغولة حالياً. يرجى المحاولة لاحقاً."
                if is_ar
                else "AI service is currently busy. Please try again in a moment."
            )
            return {
                "reply": fallback_msg,
                "source": "fallback",
                "model": model,
            }

        if resp.status_code != 200:
            fallback_msg = (
                "عذراً، تعذر الحصول على رد من المساعد الذكي."
                if is_ar
                else "Could not get a response from the AI assistant."
            )
            return {
                "reply": fallback_msg,
                "source": "fallback",
                "model": model,
            }

        # Parse response
        data = resp.json()
        choices = data.get("choices")
        if not choices or not isinstance(choices, list):
            fallback_msg = (
                "عذراً، الرد المستلم غير صالح."
                if is_ar
                else "Invalid response received from AI assistant."
            )
            return {
                "reply": fallback_msg,
                "source": "fallback",
                "model": model,
            }

        message_obj = choices[0].get("message", {})
        reply_content = message_obj.get("content") or ""
        if not isinstance(reply_content, str):
            reply_content = str(reply_content)

        # Strip control characters and cap at 600 chars
        clean_reply = strip_control_chars(reply_content).strip()
        if len(clean_reply) > MAX_REPLY_CHARS:
            clean_reply = clean_reply[:MAX_REPLY_CHARS]

        # Reasoning models (gpt-oss) can spend the whole token budget thinking
        # and return empty content. Never hand the owner an empty reply.
        if not clean_reply:
            clean_reply = (
                "لم يصل رد من النموذج هذه المرة. أعد السؤال من فضلك."
                if is_ar
                else "The model returned no answer this time. Please ask again."
            )

        rate_limiter.record_success(client_id)

        return {
            "reply": clean_reply,
            "source": "llm",
            "model": model,
        }

    except httpx.TimeoutException:
        fallback_msg = (
            "استغرقت الإجابة وقتاً أطول من المعتاد. يرجى المحاولة مرة أخرى."
            if is_ar
            else "The assistant took too long to reply. Please try again."
        )
        return {
            "reply": fallback_msg,
            "source": "fallback",
            "model": None,
        }
    except Exception:
        fallback_msg = (
            "عذراً، تعذر الوصول إلى المساعد الذكي حالياً."
            if is_ar
            else "AI assistant is currently offline."
        )
        return {
            "reply": fallback_msg,
            "source": "fallback",
            "model": None,
        }
    finally:
        if should_close_client:
            await client.aclose()


async def chat_with_tools(
    messages: List[Dict[str, Any]],
    locale: Optional[str] = None,
    tools: Optional[List[Dict[str, Any]]] = None,
    client_id: str = "default",
    http_client: Optional[httpx.AsyncClient] = None,
) -> Dict[str, Any]:
    """One OpenAI tool-calling chat round for the agent loop.

    Returns {"choice": <the full choices[0] object: {"message": {...},
    "finish_reason": ...}>, "model": str}. Raises ToolsUnsupportedError when
    the provider rejects the 'tools' parameter for every candidate model (the
    agent then falls back to the deterministic parser). The API key is loaded
    here and NEVER leaves this module.
    """
    api_key, _ = load_api_key()
    if not api_key:
        raise ToolsUnsupportedError("no API key configured")

    # A round that carries tool results is the SAME owner turn continuing: the
    # per-client "1 request / 2 s" rule belongs to turns, not to rounds. Applying
    # it here blocked every tool round-trip (the follow-up call came <2 s after
    # the first), so the loop died after its first tool call (R31 BUG-4 family).
    continuation = bool(messages) and messages[-1].get("role") == "tool"
    limit_err = rate_limiter.check(client_id, per_client=not continuation)
    if limit_err:
        raise ToolsUnsupportedError("rate limited: " + limit_err)

    client = http_client if http_client is not None else await get_http_client()
    model = await resolve_model(client, api_key, needs_tools=tools is not None)
    # One fallback candidate for the tools-rejected case. No extra network call:
    # the free tier is rate limited, and every probe request counts.
    candidates: List[str] = [model]
    for preferred in TOOL_CAPABLE_MODELS:
        if preferred != model and preferred not in _tools_unsupported:
            candidates.append(preferred)
            break

    last_error = ""
    for candidate in dict.fromkeys(candidates):
        request_body: Dict[str, Any] = {
            "model": candidate,
            "messages": messages,
            # Reasoning models (gpt-oss) spend tokens on a "reasoning" field
            # BEFORE any content or tool call; 500 truncated them mid-thought
            # (R31 BUG-4 evidence: empty content, zero tool calls).
            "max_tokens": 1500,
            "temperature": 0.2,
        }
        if tools:
            request_body["tools"] = tools
            request_body["tool_choice"] = "auto"
        try:
            resp = await client.post(
                GROQ_CHAT_URL,
                headers={"Authorization": f"Bearer {api_key}", "Content-Type": "application/json"},
                json=request_body,
                timeout=8.0,
            )
        except httpx.TimeoutException:
            last_error = "timeout"
            continue
        if resp.status_code == 429:
            rate_limiter.record_429(10.0)
            raise ToolsUnsupportedError("rate limited")
        if resp.status_code == 400 and tools:
            body_text = resp.text[:500].lower()
            if "tool" in body_text or "function" in body_text:
                _tools_unsupported.add(candidate)
                last_error = f"{candidate} rejected tools"
                continue
        if resp.status_code != 200:
            last_error = f"HTTP {resp.status_code}"
            continue
        data = resp.json()
        choices = data.get("choices")
        if choices and isinstance(choices, list):
            rate_limiter.record_success(client_id)
            # The FULL choice object: the agent loop reads .message (and can
            # read finish_reason). Returning only the message here made the
            # agent double-unwrap it into {} -> every live reply was "Done."
            # (R31 BUG-4); the fakes in tests were choice-shaped, so tests passed.
            return {"choice": choices[0], "model": candidate}
        last_error = "no choices"
    raise ToolsUnsupportedError(last_error or "no model answered")
