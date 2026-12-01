"""Deterministic EN/AR parser for the agent: fixture-driven (shared with the TS
suite) + boundary unit checks. The fixture is the single source of truth."""
import json
import os

import pytest

from echomaze_ui_bridge.parse_intent import (
    normalize_intent_text, parse_intent, is_stop_text, is_emergency_text,
)
from echomaze_ui_bridge.assistant_agent import fast_path_kind

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
FIXTURE = os.path.join(REPO_ROOT, "packages", "assistant-core", "fixtures", "utterances.json")


def _load():
    with open(FIXTURE, encoding="utf-8") as fh:
        return json.load(fh)


FIX = _load()


def test_fixture_exists_and_is_large():
    assert len(FIX["utterances"]) >= 80, "the shared utterance fixture must stay >= 80 phrasings"


@pytest.mark.parametrize("entry", FIX["utterances"], ids=lambda e: e["text"][:40])
def test_shared_fixture(entry):
    want = entry["intent"]
    got = parse_intent(entry["text"], FIX["ctx"])
    if want.get("kind") == "unknown":
        assert got.get("kind") == "unknown", f"{entry['text']!r} should be unknown, got {got}"
    else:
        for key, value in want.items():
            assert got.get(key) == value, f"{entry['text']!r}: {key}={got.get(key)!r} want {value!r}"


def test_arabic_indic_digits_normalized():
    assert normalize_intent_text("لف ١٨٠") == "لف 180"


def test_emergency_word_boundaries_do_not_eat_please_stop():
    normalized = normalize_intent_text("please stop the car immediately")
    assert not is_emergency_text(normalized), "'e stop' substring inside 'please stop' must NOT latch E-STOP"
    assert is_stop_text(normalized)
    assert fast_path_kind("please stop") == "stop"
    assert fast_path_kind("emergency") == "estop"


def test_fast_path_kind_matches_parser():
    for entry in FIX["utterances"]:
        if entry["intent"]["kind"] in ("stop", "estop"):
            assert fast_path_kind(entry["text"]) == entry["intent"]["kind"], entry["text"]


def test_forward_clamped_to_three():
    got = parse_intent("go forward 20")
    assert got == {"kind": "forward", "cells": 3}


def test_back_limited_to_one_cell():
    assert parse_intent("reverse 2")["kind"] == "unknown"
    assert parse_intent("go back") == {"kind": "back"}


def test_unsupported_angle_is_unknown_not_guessed():
    assert parse_intent("turn 45 degrees")["kind"] == "unknown"


# --- R31 BUG-5: every phrase our own texts recommend must parse ----------------------

def _bilingual_strings():
    """Collect every string literal passed to bi() (and ToolError why/fix bi
    calls) in the product sources - the refusal/fix/help texts the owner sees.
    f-string placeholder chunks are skipped."""
    import ast
    src_dir = os.path.join(REPO_ROOT, "ros2_ws", "src", "echomaze_ui_bridge", "echomaze_ui_bridge")
    texts = []
    for fname in ("assistant_tools.py", "assistant_agent.py"):
        tree = ast.parse(open(os.path.join(src_dir, fname), encoding="utf-8").read())
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            fn = node.func
            name = fn.id if isinstance(fn, ast.Name) else getattr(fn, "attr", "")
            if name != "bi":
                continue
            for arg in node.args:
                if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
                    texts.append(arg.value)
                elif isinstance(arg, ast.JoinedStr):  # f-string: keep literal chunks
                    for part in arg.values:
                        if isinstance(part, ast.Constant) and isinstance(part.value, str):
                            texts.append(part.value)
    return texts


def _quoted_suggestions(text):
    """Phrases our texts tell the owner to SAY: single-quoted EN commands and
    «-quoted AR commands. Skips format placeholders."""
    import re as _re
    phrases = set(_re.findall(r"«([^»«\n]{1,60})»", text))
    phrases.update(p for p in _re.findall(r"(?<![A-Za-z])'([^'\n]{1,60})'(?![A-Za-z])", text)
                   if not any(ch in p for ch in "{}"))
    return phrases


def test_every_recommended_phrase_parses():
    """BUG-5 guard: extract the suggested phrases from every refusal/fix/help
    string (EN + AR) and assert each one parses to a real intent. If a new
    recommendation is added, its phrase must parse - or the text must change."""
    seen = set()
    failures = []
    for text in _bilingual_strings():
        for phrase in _quoted_suggestions(text):
            phrase = phrase.strip()
            if not phrase or phrase in seen or phrase.isdigit():
                continue
            seen.add(phrase)
            intent = parse_intent(phrase, {"rows": 4, "cols": 4})
            if intent["kind"] in ("unknown",):
                failures.append(f"{phrase!r} (from {text[:60]!r}) -> unknown")
    assert not failures, "recommended phrases that do not parse:\n" + "\n".join(failures)


def test_recommended_pause_phrase_parses_and_outranks_stop():
    """«إيقاف مؤقت» must be a pause, not a plain stop (it contains «وقف»)."""
    from echomaze_ui_bridge.parse_intent import normalize_intent_text, is_stop_text
    assert parse_intent("إيقاف مؤقت", {"rows": 4, "cols": 4}) == {"kind": "pause_scan"}
    # the agent fast path must not swallow it either
    from echomaze_ui_bridge.assistant_agent import fast_path_kind
    assert fast_path_kind("إيقاف مؤقت") is None
    assert is_stop_text(normalize_intent_text("قف")) is True  # plain stop still stops
