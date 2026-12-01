"""
assistant_policy.py
~~~~~~~~~~~~~~~~~~~
The action policy of the Echo agent (R33a): WHO may move the car, and when.

A prompt rule is not a safety guarantee (R32 probe: the model called start_scan
for "are we ready to start mapping?"), so the rules live here, in code, and the
gateway and the tool executor both enforce them.

1. Every tool call has an ORIGIN:
     GRAMMAR    the deterministic parser matched the utterance to this exact intent
     LLM        the model proposed it
     CONFIRMED  a step of a plan/card the owner explicitly confirmed
2. GRAMMAR (and CONFIRMED) motion/mode tools execute at once.
   LLM motion/mode tools NEVER execute: they become a one-step confirm card.
   READ tools, halt, disarm and export_map are unaffected (safe direction).
3. Question guard: when the utterance is a question, no motion/mode tool runs at
   all, not even through a card. The agent answers (read tools) and may offer the
   command phrase. "can you / could you / would you / will you / please + verb"
   is a polite COMMAND, not a question: the grammar decides.

classify_utterance() is a pure function of the text (plus one hint from the
grammar) so it is unit-testable over a large EN + AR matrix.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Optional

from .parse_intent import normalize_intent_text

ORIGIN_GRAMMAR = "grammar"
ORIGIN_LLM = "llm"
ORIGIN_CONFIRMED = "confirmed"

MOTION_AND_MODE_TOOLS = frozenset({
    "move_forward", "move_back", "turn", "start_scan", "pause_scan",
    "start_escape", "goto_cell", "set_mode_manual",
})
# Tools that are always safe to run immediately, from any origin, even while
# the utterance is a question (reads, and the two safe-direction stops).
SAFE_IMMEDIATE_TOOLS = frozenset({
    "get_status", "get_map", "get_decisions", "get_maze_parts",
    "halt", "disarm", "export_map",
})

# Intent kinds (parse_intent) that mean "drive / start a mode / propose arming".
ACTION_INTENT_KINDS = frozenset({
    "forward", "back", "turn", "goto", "scan", "pause_scan", "escape", "manual",
    "arm", "compound",
})

DECISION_RUN = "run"
DECISION_CONFIRM = "confirm"
DECISION_BLOCKED = "blocked"


def decide_tool_call(origin: str, tool: str, question: bool = False) -> str:
    """What may happen to ONE tool call: 'run' now, 'confirm' (owner card) or 'blocked'."""
    if tool in SAFE_IMMEDIATE_TOOLS:
        return DECISION_RUN
    if tool == "request_arm":
        # Only proposes a card; a question must not produce even that.
        return DECISION_BLOCKED if question else DECISION_RUN
    if tool in MOTION_AND_MODE_TOOLS:
        if origin == ORIGIN_CONFIRMED:
            return DECISION_RUN
        if question:
            return DECISION_BLOCKED
        return DECISION_RUN if origin == ORIGIN_GRAMMAR else DECISION_CONFIRM
    return DECISION_BLOCKED          # unknown tool


# --- utterance classification -------------------------------------------------------------

@dataclass(frozen=True)
class Verdict:
    kind: str                 # "question" | "command" | "plain"
    polite: bool = False      # "can you / please ..." framing
    yes_no: bool = False      # a yes/no (readiness / permission) question, not "what/why/how"
    reason: str = ""

    @property
    def is_question(self) -> bool:
        return self.kind == "question"


_QMARKS = ("?", "؟", "？", "¿")

_FILLER_RE = re.compile(
    r"^(?:(?:hey|hi|hello|ok|okay|so|well|um|uh|and|but|then|now|alright|echo|robot|car|"
    r"ايكو|إيكو|اكو|يا|ريس|ياريس|طيب|طب|يلا|اوك|اها|آها|اه)\s+)+"
)

_EN_WH = frozenset((
    "what", "whats", "where", "wheres", "why", "how", "hows", "when", "whens",
    "which", "whether", "who", "whos", "whom", "whose",
))
_EN_AUX = frozenset((
    "are", "is", "am", "was", "were", "can", "could", "will", "would", "should", "shall",
    "may", "might", "must", "did", "does", "do", "has", "have", "had",
    "isnt", "arent", "cant", "couldnt", "wont", "wouldnt", "shouldnt", "dont", "doesnt",
    "didnt", "hasnt", "havent", "wasnt", "werent",
))
# "do/does/have/has/had" open a question only before a subject ("do you", "have we"):
# "do a 180" and "have a look" are imperatives.
_EN_NEEDS_SUBJECT = frozenset(("do", "have", "has", "had"))
_EN_SUBJECTS = frozenset((
    "you", "u", "we", "i", "they", "it", "he", "she", "the", "this", "that", "these",
    "those", "echo", "robot", "car", "there", "everything", "anything", "all",
))
_EN_INDIRECT = re.compile(
    r"^(?:tell me (?:if|whether|when|what|how|why|where|which|about)|let me know (?:if|whether)|"
    r"i wonder|i was wondering|im wondering|i want to know|i need to know|any idea|do you know|"
    r"is it possible|is it ok|is it safe|check (?:if|whether)|see if|find out|figure out (?:if|whether)|"
    r"im curious|explain|what if|how about)\b"
)

_AR_WH = frozenset((
    "وش", "شو", "ايش", "إيش", "ايه", "إيه", "كيف", "ازاي", "إزاي", "ليش", "ليه", "لماذا", "متى",
    "امتى", "إمتى", "فين", "وين", "أين", "اين", "كم", "ماذا", "شنو", "شلون", "مين",
))
# Yes/no openers (Arabic): هل, "does it work" ينفع/بينفع, "can we / can I" نقدر/اقدر.
_AR_YESNO = frozenset((
    "هل", "ينفع", "بينفع", "ينفعش", "يصير", "بيصير", "نقدر", "اقدر", "أقدر", "نقدرش", "اقدرش",
    "جاهز", "جاهزين", "جاهزه", "جاهزة", "يمكن", "يمكننا", "يمكنني",
))
# Second-person ability openers = a polite request, exactly like "can you".
_AR_POLITE_OPENERS = frozenset((
    "ممكن", "تقدر", "بتقدر", "بتقدري", "تقدري", "تقدرين", "تقدرو", "تكدر", "فيك", "فيكي", "بتكدر",
))
_AR_POLITE_MARKERS = re.compile(
    r"(?:^|\s)(?:لو سمحت|لوسمحت|من فضلك|منفضلك|الرجاء|رجاء|يرجى|ياريت|يا ريت|بليز|لو تكرمت|لو سمحتي)(?:\s|$)"
)
_EN_POLITE_PREFIX = re.compile(
    r"^(?:please |kindly |pls |plz )*(?:can|could|would|will) (?:you|u|ya)(?: please| kindly| mind)?(?: |$)(.*)$"
)
_EN_PLEASE_PREFIX = re.compile(r"^(?:please|kindly|pls|plz)(?: |$)(.*)$")
_EN_PLEASE_SUFFIX = re.compile(r"^(.*\S)\s+(?:please|kindly|pls|plz)$")

# Readiness hints that make a question about an action a yes/no readiness question.
_READINESS = re.compile(
    r"\b(?:ready|start|begin|okay to|ok to|safe to|allowed|possible|able|good to go|set to|"
    r"can (?:we|i)|could (?:we|i)|should (?:we|i)|shall we|may (?:we|i))\b|"
    r"جاهز|نبدأ|نبدا|ابدأ|ابدا|نقدر|اقدر|أقدر|ينفع|يمكن|ممكن|هل"
)


def _tokens(norm: str):
    return norm.split()


def _strip_fillers(norm: str) -> str:
    return _FILLER_RE.sub("", norm).strip()


def _starts_interrogative(norm: str) -> Optional[str]:
    """First-word interrogative test on a filler-stripped normalized text.
    Returns 'wh' | 'yesno' | None."""
    toks = _tokens(norm)
    if not toks:
        return None
    first = toks[0]
    second = toks[1] if len(toks) > 1 else ""
    if _EN_INDIRECT.match(norm):
        return "wh" if re.match(r"^(?:tell me (?:what|how|why|where|which|when)|what if|how about|explain)", norm) else "yesno"
    if first in _EN_WH:
        return "wh"
    if first in _EN_AUX:
        if first in _EN_NEEDS_SUBJECT and second not in _EN_SUBJECTS:
            return None
        return "yesno"
    if first in _AR_WH:
        return "wh"
    if first in _AR_YESNO:
        return "yesno"
    return None


def _contains_wh(norm: str) -> bool:
    toks = set(_tokens(norm))
    return bool(toks & _EN_WH) or bool(toks & _AR_WH)


def _ends_with_qmark(raw: str) -> bool:
    return (raw or "").rstrip().rstrip("!.\"'” ").endswith(_QMARKS)


def _polite_remainder(norm: str) -> Optional[str]:
    """If the filler-stripped text is a polite request ('can you …', 'please …',
    '… please', «ممكن/تقدر …», «… لو سمحت») return the part after the framing."""
    m = _EN_POLITE_PREFIX.match(norm)
    if m:
        return m.group(1).strip() or None
    m = _EN_PLEASE_PREFIX.match(norm)
    if m:
        return m.group(1).strip() or None
    m = _EN_PLEASE_SUFFIX.match(norm)
    if m and m.group(1).strip():
        return m.group(1).strip()
    toks = _tokens(norm)
    if toks and toks[0] in _AR_POLITE_OPENERS and len(toks) > 1:
        rest = toks[1:]
        # «ممكن نبدأ …» = "can WE start" (first-person plural): a question, not a request.
        if rest[0].startswith("ن") and len(rest[0]) > 2:
            return None
        return " ".join(rest)
    if _AR_POLITE_MARKERS.search(norm):
        rest = _AR_POLITE_MARKERS.sub(" ", norm).strip()
        return re.sub(r"\s+", " ", rest) or None
    return None


def classify_utterance(text: str, grammar_action: bool = False) -> Verdict:
    """Question / polite command / plain, from the text alone.

    grammar_action: the deterministic parser matched a motion/mode intent on this
    text. A wh-word merely CONTAINED in a grammar command ("go forward 2 when
    ready") does not turn it into a question; one that OPENS the sentence, an
    auxiliary opener ("are we ready ...") or a question mark does.
    """
    raw = text or ""
    norm = _strip_fillers(normalize_intent_text(raw))
    if not norm:
        return Verdict("plain")

    remainder = _polite_remainder(norm)
    if remainder is not None:
        # Polite command, unless what follows is itself a question
        # ("can you tell me if we are ready", «ممكن تقولي هل نقدر نمسح»).
        inner = _strip_fillers(remainder)
        opener = _starts_interrogative(inner)
        if opener is not None:
            return Verdict("question", polite=True, yes_no=(opener == "yesno"), reason="polite_wrapper_question")
        if re.search(r"(?:^| )(?:هل|if we|whether)(?: |$)", inner):
            return Verdict("question", polite=True, yes_no=True, reason="polite_wrapper_question")
        return Verdict("command", polite=True, reason="polite_command")

    toks = _tokens(norm)
    if len(toks) > 1 and toks[0] in _AR_POLITE_OPENERS and toks[1].startswith("ن") and len(toks[1]) > 2:
        return Verdict("question", yes_no=True, reason="ar_can_we")      # «ممكن نبدأ …» = can WE start
    opener = _starts_interrogative(norm)
    if opener is not None:
        return Verdict("question", yes_no=(opener == "yesno"), reason="interrogative_opener")
    if _ends_with_qmark(raw):
        return Verdict("question", yes_no=not _contains_wh(norm), reason="question_mark")
    if not grammar_action and _contains_wh(norm):
        return Verdict("question", yes_no=False, reason="interrogative_inside")
    return Verdict("plain")


def readiness_style(text: str) -> bool:
    """True when the question asks 'may/can we/are we ready to <do the thing>'
    (a yes/no readiness or permission question) rather than 'what would happen if'."""
    norm = _strip_fillers(normalize_intent_text(text or ""))
    return bool(_READINESS.search(norm))


def polite_variants(text: str):
    """Grammar-ready rewrites of a polite request: the text after the framing, then the same with
    the Arabic second-person present prefix «ت» turned back into the imperative the grammar knows
    («تلف» -> «لف», «تمسح» -> «امسح», «تهرب» -> «اهرب»). Empty when the text is not polite."""
    norm = _strip_fillers(normalize_intent_text(text or ""))
    rest = _polite_remainder(norm)
    if not rest:
        return []
    out = [rest]
    toks = rest.split()
    first = toks[0] if toks else ""
    if len(first) > 2 and first.startswith("ت"):
        tail = " ".join(toks[1:])
        for head in (first[1:], "ا" + first[1:]):
            out.append((head + " " + tail).strip())
    return out
