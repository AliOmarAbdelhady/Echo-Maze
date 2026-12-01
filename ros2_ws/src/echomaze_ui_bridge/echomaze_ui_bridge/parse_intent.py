"""
parse_intent.py
~~~~~~~~~~~~~~~
Deterministic EN/AR utterance parser for the Echo agent (server side).
Mirrors packages/assistant-core/src/parseIntent.ts and extends it with the
motion grammar the agent executes: forward N cells, back (guarded), turns,
mode switches, scan pause. Never executes anything: it only returns intents;
the ToolExecutor in assistant_tools.py runs them through the same guards the
UI endpoints use.

Utterance phrasings are pinned by the shared fixture
packages/assistant-core/fixtures/utterances.json, which is consumed by BOTH the
TypeScript parser tests and the Python tests here (one source of truth).
"""

from __future__ import annotations

import re
from typing import Any, Dict, Optional

# --- number words (EN + AR dialects), mirrors parseIntent.ts -----------------

NUMBER_WORDS: Dict[str, int] = {
    "zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5,
    "six": 6, "seven": 7, "eight": 8, "nine": 9, "ten": 10, "eleven": 11,
    "twelve": 12, "thirteen": 13, "fourteen": 14, "fifteen": 15,
    "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19,
    "twenty": 20,
    "واحد": 1, "واحدة": 1, "اثنان": 2, "اثنين": 2, "اتنين": 2, "ثلاثة": 3,
    "ثلاث": 3, "أربعة": 4, "اربعة": 4, "أربع": 4, "اربعه": 4, "خمسة": 5,
    "خمس": 5, "ستة": 6, "سته": 6, "سبعة": 7, "سبعه": 7, "ثمانية": 8,
    "تمانية": 8, "تسعة": 9, "تسعه": 9, "عشرة": 10, "عشر": 10,
    # Arabic dual forms ("two cells") used as the count noun itself.
    "خليتين": 2, "خليتين": 2, "مربعين": 2, "خطوتين": 2,
}

ARABIC_DIGITS = "٠١٢٣٤٥٦٧٨٩"


def normalize_intent_text(text: str) -> str:
    """Lowercase, strip diacritics/tatweel, Arabic-Indic digits -> ASCII,
    keep letters/numbers/spaces/hyphen (mirror of parseIntent.ts)."""
    text = (text or "").lower()
    text = text.replace("’", "'")
    text = re.sub(r"['']", "", text)
    text = re.sub(r"[\u064B-\u065F\u0670\u0640]", "", text)
    text = "".join(str(ARABIC_DIGITS.index(ch)) if ch in ARABIC_DIGITS else ch for ch in text)
    text = re.sub(r"(?:سالب|ناقص)\s*(\d+)", r"-\1", text)
    text = re.sub(r"[^\w\s-]", " ", text, flags=re.UNICODE)
    text = re.sub(r"(?<!\S)-(?![\d\w])", " ", text, flags=re.UNICODE)
    return re.sub(r"\s+", " ", text).strip()


def _parse_number(token: str) -> Optional[int]:
    if re.fullmatch(r"-?\d+", token):
        return int(token)
    return NUMBER_WORDS.get(token)


# --- stop / emergency sets (shared with the fast path in assistant_agent) ----

STOP_WORDS = ("stop", "stopping", "stopp", "halt", "freeze", "wait", "abort",
              "قف", "وقف", "توقف", "اقف", "استوب", "استنى")
EMERGENCY_WORDS = ("e-stop", "estop", "e stop", "emergency", "emergency stop",
                   "طوارئ", "ايقاف طارئ", "إيقاف طارئ", "توقف طارئ")


def is_pause_phrase(normalized: str) -> bool:
    """The pause phrasing our own refusal/help texts recommend («إيقاف مؤقت»).
    Checked BEFORE the plain-stop set: without this, «وقف مؤقت» matches the
    stop word «وقف» and halts instead of pausing the scan (R31 BUG-5)."""
    return bool(re.search(r"إيقاف مؤقت|ايقاف مؤقت|وقف مؤقت", normalized))


def is_stop_text(normalized: str) -> bool:
    """Word-boundary match against the stop set (plain halt, not latching)."""
    return any(re.search(rf"(?:^| ){re.escape(w)}(?: |$)", normalized) for w in STOP_WORDS)


def is_emergency_text(normalized: str) -> bool:
    """Match against the emergency set (latching E-STOP). English phrases use
    word boundaries ("please stop" must NOT match "e stop"); Arabic substrings
    are unambiguous."""
    if re.search(r"(?:^| )(?:e-stop|estop|e stop|emergency(?: stop)?)(?: |$)", normalized):
        return True
    return any(w in normalized for w in EMERGENCY_WORDS if re.search(r"[\u0600-\u06ff]", w))


# --- the parser ---------------------------------------------------------------

# --- compound utterances (BUG-1) ------------------------------------------------
#
# "map the maze then go to the exit" must never lose its second half. The
# connector splits the utterance; every part must parse to a motion/mode
# intent for the whole thing to become a compound (a plan with ONE confirm).
# If a connector is present but a part does not parse, the utterance is
# unknown (the LLM / clarification path) - truncation is not an option.

COMPOUND_CONNECTOR_RE = re.compile(
    r" (?:and then|then|after that|"
    r"و بعد كذا|بعد كذا|و بعد كده|بعد كده|و بعدين|وبعدين|بعدين|و بعدها|وبعدها|بعدها|"
    r"و من ثم|من ثم|و عقبها|عقبها|ثم) "
)

# Kinds that may appear as steps of a compound plan (motion/modes only: reads
# stay single utterances; stop/estop/confirm/cancel/help never chain).
COMPOUND_KINDS = frozenset((
    "forward", "back", "turn", "goto", "scan", "pause_scan", "escape", "manual",
))


def _parse_compound(normalized: str, ctx: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Split on sequencing connectors; return a compound intent when EVERY part
    parses to a composable motion/mode intent, else None (caller decides)."""
    if not COMPOUND_CONNECTOR_RE.search(normalized):
        return None
    parts = [p.strip() for p in COMPOUND_CONNECTOR_RE.split(normalized)]
    parts = [p for p in parts if p]
    if len(parts) < 2:
        return None
    intents = [parse_intent(p, ctx) for p in parts]
    if all(i["kind"] in COMPOUND_KINDS for i in intents):
        return {"kind": "compound", "parts": intents}
    return None


def parse_intent(text: str, ctx: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """Return an intent dict: {"kind": ..., ...}. Kinds:
    stop, estop, forward{cells}, back, turn{angle_deg}, goto{row,col}, scan,
    pause_scan, escape, manual, arm, compound{parts}, where, why, progress,
    battery, parts, recover, help, confirm, cancel, status, unknown{text}.
    Coordinates are 0-based here (spoken 1-based is converted), exactly like
    parseIntent.ts."""
    ctx = ctx or {}
    normalized = normalize_intent_text(text)
    if not normalized:
        return {"kind": "unknown", "text": ""}

    # Emergency first (latching), then the recommended pause phrase (must
    # outrank the plain-stop word «وقف»), then plain stop.
    if is_emergency_text(normalized):
        return {"kind": "estop"}
    if is_pause_phrase(normalized):
        return {"kind": "pause_scan"}
    if is_stop_text(normalized):
        return {"kind": "stop"}

    # Compound utterances BEFORE any single-intent grammar: "map the maze then
    # go to the exit" would otherwise match the scan grammar and silently drop
    # the second half (R31 BUG-1).
    compound = _parse_compound(normalized, ctx)
    if compound is not None:
        return compound
    if COMPOUND_CONNECTOR_RE.search(normalized):
        # A connector is present but not every part is a known motion/mode:
        # fall through to the single-intent grammar ONLY when nothing splits
        # (defensive); otherwise be honest - unknown, never truncated.
        split_parts = [p for p in (s.strip() for s in COMPOUND_CONNECTOR_RE.split(normalized)) if p]
        if len(split_parts) >= 2:
            return {"kind": "unknown", "text": normalized}

    # Confirmations / cancellations (EN & AR), conservative whole-utterance match.
    if re.fullmatch(
        r"(?:yes(?: (?:confirm|please|go|ahead))?|confirm(?: yes)?|ok(?: (?:go|please|confirm|ahead))?|"
        r"okay(?: (?:go|please|confirm|ahead))?|sure|yep|yeah|proceed|go ahead|"
        r"نعم(?: (?:أكد|اكد|موافق))?|أكد(?: (?:الطلب|تمام))?|اكد(?: (?:الطلب|تمام))?|تأكيد|"
        r"موافق(?: كمل)?|تمام(?: (?:أكد|اكد|كمل|تمام))?|ايوه(?: تمام)?|أيوه(?: تمام)?|أكيد|اكيد|بالتأكيد|ماشي)",
        normalized,
    ):
        return {"kind": "confirm"}
    if re.fullmatch(
        r"(?:no(?: (?:cancel|dont|thanks))?|cancel(?: (?:no|it))?|dont|nevermind|never mind|reject|"
        r"لا(?: (?:الغي|إلغي|تلغي|شكرا))?|الغاء(?: الطلب)?|إلغاء(?: الطلب)?|الغي|إلغي|مش موافق|ارفض|إرفض)",
        normalized,
    ):
        return {"kind": "cancel"}

    # Reads.
    if re.search(r"(?:^| )(help|commands)(?: |$)", normalized) or "مساعدة" in normalized:
        return {"kind": "help"}
    if re.search(r"(?:^| )(battery|charge)(?: |$)", normalized) or "بطارية" in normalized:
        return {"kind": "battery"}
    if re.search(r"(?:^| )(status|state)(?: |$)", normalized) or "الحالة" in normalized and "تقدم" not in normalized:
        return {"kind": "status"}
    if re.search(r"(?:^| )(progress|how far)(?: |$)", normalized) or (
        # "تقدم" doubles as the verb "advance": only a progress read when NOT
        # followed by a count ("تقدم ٣ خلايا" = forward 3 cells).
        re.search(r"تقدم", normalized)
        and not re.search(r"تقدم\s*(?:\d|خلي|مرب|خطو|واحد|اثن|اتن|ثلاث|أرب|ارب|خمس|ست|سب|ثمان|تسع|عشر)", normalized)
    ) or re.search(r"نسبة المسح|كم المسح|وين واصل|وصلت وين|وين وصلنا|كم بقي", normalized):
        return {"kind": "progress"}
    if re.search(r"(?:^| )why(?: |$)", normalized) or re.search(r"لماذا|ليش|ليه|اماذا", normalized):
        return {"kind": "why"}
    if re.search(r"(?:^| )(where|location)(?: |$)", normalized) or re.search(
        r"مكانى|مكاني|مكانك|أين أنا|اين انا|أين أنت|اين انت|وين انت|وين انا|وين أنا|وينك|انت فين|إنت فين|فين انت|فيني|ويني|انا وين",
        normalized,
    ):
        return {"kind": "where"}
    if re.search(r"what part|which part|kind of (?:place|area)|maze part", normalized) or re.search(
        r"اي جزء|أي جزء|وش نوع|شو النوع|اي نوع|فين انا في المتاهة|مينطقة|منطقة",
        normalized,
    ):
        return {"kind": "parts"}
    # "Recover": the gateway names it as the fix whenever the pose or the heading is no longer trusted. A read
    # (what to do, and where the robot is believed to be): the agent never places the robot itself.
    if re.search(r"(?:^| )(recover|recovery)(?: |$)", normalized) or re.search(
        r"استعادة|استرجاع|(?:اعد|أعد) وضع(?:ي| الروبوت)?", normalized
    ):
        return {"kind": "recover"}

    # Scan pause BEFORE scan ("stop scanning" already matched stop; "pause scan" arrives here).
    # "resume" is NOT a pause: starting SCAN again resumes the existing scan brain-side.
    # «إيقاف مؤقت» is the phrase our own refusal/help texts recommend - it MUST parse (R31 BUG-5).
    if re.search(r"(?:^| )(pause|hold)(?: |$)", normalized) or re.search(
        r"وقف المسح|أوقف المسح|اوقف المسح|استراحة|بريك|إيقاف مؤقت|ايقاف مؤقت|وقف مؤقت|وقفة", normalized
    ):
        return {"kind": "pause_scan"}

    # Modes.
    if re.search(r"(?:^| )(scan|explore|survey|map the maze|map this place|map it)(?: |$)", normalized) or re.search(
        r"امسح|إمسح|استكشف|ارسم(?: لي)? الخريطة|خريطة المتاهة|امسح المتاهة|امسح المتاهه", normalized
    ):
        return {"kind": "scan"}
    if re.search(r"(?:^| )(escape|exit|solve|get out|get us out|take me out)(?: |$)", normalized) or re.search(
        r"اهرب|هرب|مخرج|الخروج|اطلع برا|البرا|اطلع من المتاهة|اخرج من المتاهة|اطلع من المتاهه|اخرج من المتاهه|"
        r"طلعني من المتاهة|طلعني من المتاهه|اخرجني|طلع برا|روح برا|وديني برا|ودني برا|فرجنا من هنا|النجاة",
        normalized,
    ):
        return {"kind": "escape"}
    if re.search(r"(?:^| )(manual)(?: |$)", normalized) or re.search(
        r"يدوي|تحكم يدوي|التحكم اليدوي|خذ التحكم|سلمه لي|يد بيد", normalized
    ):
        return {"kind": "manual"}

    # Arm proposal (never an execution: the agent only queues the
    # confirmation card - the refusal texts say "Say 'arm' and confirm", so the
    # phrase must parse). Word boundaries keep "disarm"/"alarm" out; «فك
    # التسليح» is a disarm, not an arm.
    if re.search(r"(?:^| )arm(?: (?:the )?motors)?(?: |$)", normalized) or (
        re.search(r"تسليح|سلح المحركات|سّلح", normalized)
        and not re.search(r"فك التسليح|إلغاء التسليح|الغاء التسليح", normalized)
    ):
        return {"kind": "arm"}

    # Turns: "turn left/right", "turn 90/180", "rotate", "لف يمين/شمال", "دور ١٨٠".
    turn_match = re.search(
        r"(?:^| )(?:turn|rotate|pivot|face|لف|دور|التف)(?: to the| ال)?( ?(?:left|right|around|back|يمين|شمال|يمينا|شمالا|حول))?"
        r"(?: ?(?:by )?(-?\d+|one hundred eighty|ninety|مئة وثمانين|مية وثمانين|ثمانين|تسعين))?",
        normalized,
    )
    if turn_match and (turn_match.group(1) or turn_match.group(2)):
        direction, degrees = (turn_match.group(1) or "").strip(), turn_match.group(2)
        if direction in ("left", "شمال", "شمالا"):
            return {"kind": "turn", "angle_deg": -90}
        if direction in ("right", "يمين", "يمينا"):
            return {"kind": "turn", "angle_deg": 90}
        if direction in ("around", "back", "حول"):
            return {"kind": "turn", "angle_deg": 180}
        if degrees is not None:
            n = _parse_number(degrees)
            if n in (90, -90, 180):
                return {"kind": "turn", "angle_deg": n}
            return {"kind": "unknown", "text": f"unsupported angle {degrees}"}
    angle_only = re.search(r"(?:^| )(?:turn to |angle )?(\d+) degrees?(?: |$)", normalized)
    if angle_only:
        n = int(angle_only.group(1))
        if n in (90, -90, 180):
            return {"kind": "turn", "angle_deg": n}
        return {"kind": "unknown", "text": f"unsupported angle {n}"}

    # Coordinates (1-based spoken -> 0-based), mirrors parseIntent.ts patterns.
    # Gulf/Levantine/Egyptian verbs and clitics: روح/رح/امشي/امش/وديني/ودني/خدني/خذني/روّح
    # with لل/ل/عال/على attaching directly to الصف ("روح للصف ٢" - R31 BUG-6).
    coordinate_patterns = [
        r"(?:^| )go to row (\S+) (?:column|col) (\S+)(?: |$)",
        r"(?:^| )row (\S+) (?:column|col) (\S+)(?: |$)",
        r"(?:^| )(?:اذهب|إذهب|روح|رح|روّح|انتقل|توجه|امشي|امش|وديني|ودني|خدني|خذني) ?(?:(?:إلى|الى|الي|لل|ل|عال|على|بال) ?)?(?:ال)?صف (\S+) (?:و ?)?(?:ال)?عمود (\S+)(?: |$)",
        r"(?:^| )(?:ال)?صف (\S+) (?:و ?)?(?:ال)?عمود (\S+)(?: |$)",
        r"(?:^| )cell (\S+) (\S+)(?: |$)",
        r"(?:^| )go to (\S+) (\S+)(?: |$)",
    ]
    for pattern in coordinate_patterns:
        pair = re.search(pattern, normalized)
        if not pair:
            continue
        row, col = _parse_number(pair.group(1)), _parse_number(pair.group(2))
        if row is None or col is None:
            return {"kind": "unknown", "text": f"invalid coordinates {pair.group(1)}, {pair.group(2)}"}
        if row <= 0:
            return {"kind": "unknown", "text": f"row {row} is outside the maze; rows start at 1"}
        if col <= 0:
            return {"kind": "unknown", "text": f"column {col} is outside the maze; columns start at 1"}
        rows, cols = ctx.get("rows"), ctx.get("cols")
        if (rows is not None and row > rows) or (cols is not None and col > cols):
            return {"kind": "unknown", "text": f"coordinates out of range: {row}, {col}"}
        return {"kind": "goto", "row": row - 1, "col": col - 1}

    # Forward N / back: "go forward 2", "forward two cells", "روح قدام خليتين", "تقدم خليتين".
    _num_alt = "-?\\d+|" + "|".join(re.escape(w) for w in NUMBER_WORDS)
    fwd_match = re.search(
        r"(?:^| )(?:go |move |drive |walk |روح |امش |مشى |مش )?"
        r"(?:forward|ahead|forwards|straight|تقدم|امش|قدام|مشي)(?: (" + _num_alt + r"))?"
        r"(?: (?:cells?|cell|خلايا|خلية|خليتين|مربعات?|مربعين|خطوات?|خطوتين))?(?: |$)",
        normalized,
    )
    if fwd_match:
        n = _parse_number(fwd_match.group(1)) if fwd_match.group(1) else 1
        if n is None or n <= 0:
            return {"kind": "unknown", "text": f"invalid cell count {fwd_match.group(1)}"}
        return {"kind": "forward", "cells": min(n, 3)}
    if re.search(r"(?:^| )(?:go |move |drive )?forward(?: |$)", normalized) or re.search(
        r"(?:^| )(?:روح|امش|مشي) قدام(?: |$)", normalized
    ):
        return {"kind": "forward", "cells": 1}

    back_match = re.search(
        r"(?:^| )(?:go |move |drive |back it)? ?(?:back|backward|backwards|reverse|retreat)(?: up)?"
        r"(?: (-?\d+|{}))?(?: (?:cells?|cell|خلايا|خلية))?(?: |$)".format("|".join(NUMBER_WORDS.keys())),
        normalized,
    )
    if back_match or re.search(r"(?:^| )(?:ارجع|تراجع|لورا|للورا|للخلف|ورا)(?: |$)", normalized):
        n = 1
        if back_match and back_match.group(1):
            parsed = _parse_number(back_match.group(1))
            if parsed is not None and parsed > 1:
                return {"kind": "unknown", "text": "reverse is limited to 1 cell"}
        return {"kind": "back"}


    center = re.search(r"(?:^| )(?:the )?(?:center|centre|middle)(?: |$)", normalized) or re.fullmatch(
        r"(?:ال)?(?:وسط|منتصف)", normalized
    )
    if center:
        goals = ctx.get("goals") or ctx.get("goalCells")
        if goals:
            return {"kind": "goto", "row": goals[0]["row"], "col": goals[0]["col"]}
        rows, cols = ctx.get("rows"), ctx.get("cols")
        if not rows or not cols:
            return {"kind": "unknown", "text": "center requires maze dimensions or goal cells"}
        return {"kind": "goto", "row": (rows - 1) // 2, "col": (cols - 1) // 2}

    return {"kind": "unknown", "text": normalized}
