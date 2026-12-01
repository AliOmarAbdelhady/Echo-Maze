"""R33a: the LLM-inferred action policy.

* origin classification (grammar / llm / confirmed) per tool,
* an LLM motion/mode tool is a one-step confirm card, never a motion (all 8 tools),
* the question guard over a 40+40 EN/AR question / command matrix, incl. polite commands,
* deterministic readiness answers ("Yes — the robot is armed and placed. Say 'map the maze' to start."),
* the executor refuses an llm-origin motion even if a caller bypasses the gateway.
"""
import asyncio
import json
import uuid

import pytest

from echomaze_ui_bridge import assistant_agent, server
from echomaze_ui_bridge.assistant_agent import agent_confirm, agent_turn
from echomaze_ui_bridge.assistant_policy import (
    DECISION_BLOCKED, DECISION_CONFIRM, DECISION_RUN, MOTION_AND_MODE_TOOLS, ORIGIN_CONFIRMED,
    ORIGIN_GRAMMAR, ORIGIN_LLM, classify_utterance, decide_tool_call,
)
from echomaze_ui_bridge.assistant_tools import TOOL_NAMES, ToolError, ToolExecutor
from echomaze_ui_bridge.parse_intent import parse_intent

from test_assistant_agent import FakeBrain, FakeLLM, cid, fresh, tool_call, turn  # noqa: F401  (fixtures)


# --- origin classification ------------------------------------------------------------------

ALL_MOTION = ["move_forward", "move_back", "turn", "start_scan", "start_escape", "goto_cell",
              "set_mode_manual", "pause_scan"]
SAFE = ["get_status", "get_map", "get_decisions", "get_maze_parts", "halt", "disarm", "export_map"]


def test_motion_and_mode_set_is_exactly_the_eight_tools():
    assert set(MOTION_AND_MODE_TOOLS) == set(ALL_MOTION)
    assert set(ALL_MOTION + SAFE + ["request_arm"]) == set(TOOL_NAMES)     # every declared tool is classified


@pytest.mark.parametrize("tool", ALL_MOTION)
def test_origin_matrix_for_motion_and_mode_tools(tool):
    assert decide_tool_call(ORIGIN_GRAMMAR, tool) == DECISION_RUN
    assert decide_tool_call(ORIGIN_CONFIRMED, tool) == DECISION_RUN
    assert decide_tool_call(ORIGIN_LLM, tool) == DECISION_CONFIRM           # never run directly
    # a question blocks everything that is not owner-confirmed
    assert decide_tool_call(ORIGIN_GRAMMAR, tool, question=True) == DECISION_BLOCKED
    assert decide_tool_call(ORIGIN_LLM, tool, question=True) == DECISION_BLOCKED
    assert decide_tool_call(ORIGIN_CONFIRMED, tool, question=True) == DECISION_RUN


@pytest.mark.parametrize("tool", SAFE)
@pytest.mark.parametrize("origin", [ORIGIN_GRAMMAR, ORIGIN_LLM, ORIGIN_CONFIRMED])
def test_reads_halt_disarm_always_run(tool, origin):
    assert decide_tool_call(origin, tool) == DECISION_RUN
    assert decide_tool_call(origin, tool, question=True) == DECISION_RUN


def test_request_arm_is_a_proposal_and_blocked_on_questions():
    assert decide_tool_call(ORIGIN_LLM, "request_arm") == DECISION_RUN      # only shows the arm card
    assert decide_tool_call(ORIGIN_LLM, "request_arm", question=True) == DECISION_BLOCKED
    assert decide_tool_call(ORIGIN_LLM, "arm_yourself") == DECISION_BLOCKED  # unknown tool


@pytest.mark.parametrize("tool,args", [
    ("move_forward", {"cells": 1}), ("move_back", {}), ("turn", {"angle_deg": 90}), ("start_scan", {}),
    ("start_escape", {}), ("goto_cell", {"row": 0, "col": 0}), ("set_mode_manual", {}), ("pause_scan", {}),
])
def test_executor_refuses_an_llm_origin_motion_even_when_called_directly(fresh, tool, args):
    executor = ToolExecutor(server.state)
    with pytest.raises(ToolError) as err:
        asyncio.run(executor.execute(tool, args, origin=ORIGIN_LLM))
    assert err.value.code == "needs_confirmation"
    assert fresh.ros_node.motions == [] and fresh.ros_node.autonomy_calls == []


def test_executor_still_runs_grammar_and_llm_reads(fresh):
    executor = ToolExecutor(server.state)
    assert asyncio.run(executor.execute("get_status", {}, origin=ORIGIN_LLM))["armed"] is True
    asyncio.run(executor.execute("move_forward", {"cells": 1}, origin=ORIGIN_GRAMMAR))
    assert fresh.ros_node.motions == [(1, 1)]


def test_grammar_actions_carry_origin_grammar_and_plan_steps_origin_confirmed(fresh):
    result = turn("go forward 2")
    assert result["actions"][0]["origin"] == "grammar" and fresh.ros_node.motions == [(1, 2)]
    client = cid()
    plan_turn = turn("map the maze then escape", client=client)
    confirmed = asyncio.run(agent_confirm("confirm", plan_turn["agent"]["pending_plan"]["token"], server.state, client, "en-US"))
    assert confirmed["actions"][0]["origin"] == "confirmed"


# --- one-step confirm card for every LLM motion/mode tool ------------------------------------------

CARD_CASES = [
    ("move_forward", {"cells": 2}, "move_forward", [(1, 2)], None),
    ("move_back", {}, "move_back", [(7, 1)], None),
    ("turn", {"angle_deg": 90}, "turn", [(3, 0)], None),
    ("turn", {"angle_deg": -90}, "turn", [(2, 0)], None),
    ("turn", {"angle_deg": 180}, "turn", [(4, 0)], None),
    ("start_scan", {}, "start_scan", [], "SCAN"),
    ("start_escape", {}, "start_escape", [], "ESCAPE"),
    ("goto_cell", {"row": 2, "col": 3}, "goto_cell", [], "A_TO_B"),
    ("set_mode_manual", {}, "set_mode_manual", [], "MANUAL"),
]


@pytest.mark.parametrize("tool,args,_t,prims,mode", CARD_CASES)
@pytest.mark.parametrize("lang,locale,probe", [("en", "en-US", "make it so, chief"), ("ar", "ar-EG", "نفذ يا ريس")])
def test_llm_motion_tool_becomes_a_confirm_card(fresh, tool, args, _t, prims, mode, lang, locale, probe):
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call(tool, args)]}}, "model": "fake"},
        {"choice": {"message": {"content": "Starting now!"}}, "model": "fake"},     # a false claim: must be overridden
    )
    client = cid()
    result = turn(probe, client=client, chat_fn=llm, locale=locale)
    # nothing moved, nothing started
    assert fresh.ros_node.motions == [] and fresh.ros_node.autonomy_calls == []
    assert result["actions"] == []
    plan = result["agent"]["pending_plan"]
    assert plan and len(plan["steps"]) == 1 and plan["steps"][0]["tool"] == tool and plan["origin"] == "llm"
    assert plan["token"] and plan["auto"] is False
    label = plan["steps"][0]["label"]
    assert label and label in result["reply"]
    if lang == "en":
        assert result["reply"].startswith("I understood: ") and result["reply"].endswith("Confirm / Cancel")
    else:
        assert result["reply"].startswith("فهمت: ") and "أكّد / ألغِ" in result["reply"]
    assert "Starting now" not in result["reply"]
    # Confirm runs exactly that one step; the token is single use.
    confirmed = asyncio.run(agent_confirm("confirm", plan["token"], server.state, client, locale))
    assert [a["tool"] for a in confirmed["actions"]] == [tool] and confirmed["actions"][0]["result"] == "ok"
    assert confirmed["actions"][0]["origin"] == "confirmed"
    assert fresh.ros_node.motions == prims
    if mode:
        assert fresh.ros_node.autonomy_calls and fresh.ros_node.autonomy_calls[0][0] == mode
    again = asyncio.run(agent_confirm("confirm", plan["token"], server.state, client, locale))
    assert again["actions"] == []


def test_cancelling_the_llm_card_runs_nothing(fresh):
    llm = FakeLLM({"choice": {"message": {"tool_calls": [tool_call("start_scan", {})]}}, "model": "fake"},
                  {"choice": {"message": {"content": "ok"}}, "model": "fake"})
    client = cid()
    turn("let us chart this place please sir", client=client, chat_fn=llm)
    result = asyncio.run(agent_confirm("cancel", None, server.state, client, "en-US"))
    assert "Cancelled" in result["reply"] and fresh.ros_node.autonomy_calls == []


def test_llm_reads_halt_disarm_still_run_immediately(fresh):
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call("get_status", {}, "a"), tool_call("disarm", {}, "b")]}}, "model": "fake"},
        {"choice": {"message": {"content": "Disarmed."}}, "model": "fake"},
    )
    result = turn("kill the drive please sir", chat_fn=llm)
    assert [a["tool"] for a in result["actions"]] == ["get_status", "disarm"]
    assert [a["origin"] for a in result["actions"]] == ["llm", "llm"]
    assert fresh.ros_node.disarms == 1 and result["agent"]["pending_plan"] is None


def test_llm_plan_of_two_still_one_card(fresh):
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call("turn", {"angle_deg": 90}, "a"),
                                               tool_call("move_forward", {"cells": 1}, "b")]}}, "model": "fake"},
        {"choice": {"message": {"content": "ok"}}, "model": "fake"},
    )
    result = turn("swing round the corner chief", chat_fn=llm)
    plan = result["agent"]["pending_plan"]
    assert [s["tool"] for s in plan["steps"]] == ["turn", "move_forward"] and fresh.ros_node.motions == []
    assert result["reply"].startswith("Here is my plan")


def test_stop_estop_fast_path_unchanged_by_the_policy(fresh):
    result = turn("stop", chat_fn=FakeLLM())
    assert result["source"] == "fastpath"
    result = turn("emergency stop", chat_fn=FakeLLM())
    assert result["source"] == "fastpath" and fresh.ros_node.estops == 1


# --- the question / command matrix ----------------------------------------------------------------

QUESTIONS_EN = [
    "are we ready to start mapping?", "is the robot armed", "can we start mapping", "should I escape now?",
    "what would happen if you escaped now?", "where is the exit?", "do you see a wall?", "does the scan work?",
    "did you finish mapping", "could we go forward 2?", "will the car escape?", "tell me if we can map the maze",
    "map the maze?", "is it possible to scan?", "how does the escape work", "is it safe to go forward?",
    "are you able to turn around", "shall we map the maze", "am I allowed to go manual?", "what if we turned left",
    "isn't the robot ready to map?", "which mode should we use", "when can we start the scan", "hey echo, are we ready to map?",
]
QUESTIONS_AR = [
    "هل نقدر نبدأ المسح؟", "هل الروبوت جاهز", "شو وضعنا", "وش الحالة؟", "كيف نبدأ المسح", "ممكن نبدأ المسح؟",
    "نقدر نمسح؟", "ينفع نهرب هلق", "ليش وقفت", "متى نبدأ", "فين المخرج", "وين انت؟", "ازاي اخلي العربية تمسح",
    "جاهز نمسح؟", "ايش يصير لو هربنا", "هل ممكن نلف يمين؟", "كم بقي للمسح", "هل تقدر تهرب من المتاهة",
    "ممكن نهرب؟", "امسح المتاهة؟",
]
COMMANDS_EN = [
    "can you turn right", "could you go forward 2?", "go forward please", "turn left, please", "please map the maze",
    "would you escape", "will you go to row 2 column 3", "go forward 2", "turn right", "map the maze", "do a 180",
    "have a look ahead", "go forward 2 when ready", "back up one cell", "escape the maze", "ok turn right",
    "kindly turn around", "go to row 2 column 3", "switch to manual", "could you please map the maze",
]
COMMANDS_AR = [
    "لف يمين لو سمحت", "ممكن تلف يمين", "تقدر تلف يمين؟", "من فضلك امسح المتاهة", "امسح المتاهة", "اهرب",
    "روح للصف ٢ العمود ٣", "اطلع من المتاهة", "تقدم خليتين", "دور ١٨٠", "لف شمال", "ارجع", "تحكم يدوي",
    "رجاء اهرب من المتاهة",
]


def test_the_matrix_has_at_least_thirty_pairs_in_both_languages():
    assert len(QUESTIONS_EN + QUESTIONS_AR) >= 30 and len(COMMANDS_EN + COMMANDS_AR) >= 30
    assert len(QUESTIONS_AR) >= 15 and len(COMMANDS_AR) >= 10


def _verdict(text):
    intent = parse_intent(text, {"rows": 4, "cols": 4})
    return classify_utterance(text, grammar_action=intent["kind"] in assistant_agent.ACTION_INTENT_KINDS)


@pytest.mark.parametrize("text", QUESTIONS_EN + QUESTIONS_AR)
def test_questions_are_classified_as_questions(text):
    assert _verdict(text).is_question, text


@pytest.mark.parametrize("text", COMMANDS_EN + COMMANDS_AR)
def test_commands_and_polite_commands_are_not_questions(text):
    assert not _verdict(text).is_question, text


@pytest.mark.parametrize("text", ["can you turn right", "could you go forward 2?", "would you escape",
                                   "تقدر تلف يمين؟", "ممكن تلف يمين", "لف يمين لو سمحت", "go forward please"])
def test_polite_framing_is_flagged_polite(text):
    assert _verdict(text).polite is True


# every question, with a model that tries to start a mode -> nothing ever runs
@pytest.mark.parametrize("text", [q for q in QUESTIONS_EN + QUESTIONS_AR if "stop" not in q and "وقفت" not in q])
def test_no_question_ever_moves_the_car_even_if_the_model_tries(fresh, text):
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call("start_scan", {}, "a"), tool_call("move_forward", {"cells": 2}, "b")]}}, "model": "fake"},
        {"choice": {"message": {"content": "On it - mapping started!"}}, "model": "fake"},
        {"choice": {"message": {"content": "Answer."}}, "model": "fake"},
    )
    client = cid()
    locale = "ar-EG" if any("؀" <= ch <= "ۿ" for ch in text) else "en-US"
    result = turn(text, client=client, chat_fn=llm, locale=locale)
    assert fresh.ros_node.motions == [], text
    assert fresh.ros_node.autonomy_calls == [], text
    assert fresh.ros_node.arms == 0 and fresh.ros_node.estops == 0
    assert not (result["agent"]["pending_plan"] or {}).get("steps"), text      # not even a card
    assert all(a["tool"] in ("get_status", "get_map", "get_decisions", "get_maze_parts") for a in result["actions"]), text
    assert result["reply"].strip()


# every grammar-matched command through the grammar executes immediately (armed, placed)
GRAMMAR_COMMANDS = [
    ("can you turn right", [(3, 0)], []), ("could you go forward 2?", [(1, 2)], []), ("go forward please", [(1, 1)], []),
    ("turn left, please", [(2, 0)], []), ("لف يمين لو سمحت", [(3, 0)], []), ("ممكن تلف يمين", [(3, 0)], []),
    ("تقدر تلف يمين؟", [(3, 0)], []), ("go forward 2", [(1, 2)], []), ("turn right", [(3, 0)], []),
    ("ممكن تتقدم خليتين", [(1, 2)], []), ("could you please turn around", [(4, 0)], []),
]


@pytest.mark.parametrize("text,prims,_a", GRAMMAR_COMMANDS)
def test_grammar_commands_and_polite_commands_run_immediately(fresh, text, prims, _a):
    llm = FakeLLM()                                  # never consulted
    result = turn(text, chat_fn=llm, locale="ar-EG" if any("؀" <= c <= "ۿ" for c in text) else "en-US")
    assert result["source"] == "grammar" and fresh.ros_node.motions == prims, text
    assert result["actions"][0]["origin"] == "grammar"


@pytest.mark.parametrize("text,mode", [("please map the maze", "SCAN"), ("would you escape", "ESCAPE"),
                                        ("من فضلك امسح المتاهة", "SCAN"), ("رجاء اهرب من المتاهة", "ESCAPE"),
                                        ("could you please map the maze", "SCAN"), ("switch to manual", "MANUAL")])
def test_polite_mode_commands_run_through_the_grammar(fresh, text, mode):
    result = turn(text, chat_fn=FakeLLM(), locale="ar-EG" if any("؀" <= c <= "ۿ" for c in text) else "en-US")
    assert result["source"] == "grammar" and fresh.ros_node.autonomy_calls[0][0] == mode


# --- deterministic readiness answers ---------------------------------------------------------------

def test_readiness_question_gets_the_offer_without_a_model(fresh):
    llm = FakeLLM()
    result = turn("are we ready to start mapping?", chat_fn=llm)
    assert llm.calls == []                                                   # deterministic pre-check
    assert result["reply"] == "Yes — the robot is armed and placed. Say 'map the maze' to start."
    assert [a["tool"] for a in result["actions"]] == ["get_status"]
    assert fresh.ros_node.autonomy_calls == [] and result["agent"]["pending_plan"] is None


def test_readiness_question_in_arabic_gets_an_arabic_offer(fresh):
    llm = FakeLLM()
    result = turn("هل نقدر نبدأ المسح؟", chat_fn=llm, locale="ar-EG")
    assert llm.calls == [] and fresh.ros_node.autonomy_calls == []
    assert result["reply"].startswith("نعم") and "امسح المتاهة" in result["reply"]


def test_grammar_matched_question_is_answered_not_executed(fresh):
    result = turn("should we escape now?", chat_fn=FakeLLM())
    assert "Say 'escape'" in result["reply"] and fresh.ros_node.autonomy_calls == []
    result = turn("could we go forward 2?", chat_fn=FakeLLM())
    assert "Say 'forward 2'" in result["reply"] and fresh.ros_node.motions == []
    result = turn("can we map the maze then escape?", chat_fn=FakeLLM())
    assert "map the maze then escape" in result["reply"] and result["agent"]["pending_plan"] is None


def test_disarmed_readiness_says_arm_first(fresh):
    fresh.armed, fresh.robot_state = False, "DISARMED"
    result = turn("are we ready to map?", chat_fn=FakeLLM())
    assert result["reply"].startswith("Not yet — the motors are disarmed") and "Say 'arm'" in result["reply"]
    assert result["agent"]["pending_arm"] is False                            # a question does not even propose arming


def test_fault_untrusted_pose_and_busy_readiness(fresh):
    fresh.robot_state = "FAULT_ESTOP"
    assert turn("are we ready to map?", chat_fn=FakeLLM())["reply"].startswith("No — a fault is latched")
    fresh.robot_state = "ARMED"
    fresh.pose_known = False
    assert "can't trust my position" in turn("can we start mapping?", chat_fn=FakeLLM())["reply"]
    fresh.pose_known, fresh.autonomy_stage = True, "SCANNING"
    assert turn("are we ready to escape?", chat_fn=FakeLLM())["reply"].startswith("Not right now")


@pytest.mark.parametrize("intent_text", ["map the maze", "escape", "manual", "pause", "back", "turn right",
                                           "forward 2", "go to row 2 column 3", "arm", "map the maze then escape"])
@pytest.mark.parametrize("lang", ["en", "ar"])
def test_offered_phrase_parses_back_to_the_same_intent(intent_text, lang):
    intent = parse_intent(intent_text, {"rows": 4, "cols": 4})
    phrase = assistant_agent._offer_phrase(intent, lang)
    again = parse_intent(phrase, {"rows": 4, "cols": 4})
    assert again == intent, (phrase, intent, again)


def test_wh_question_goes_to_the_model_with_reads_only(fresh):
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call("start_escape", {})]}}, "model": "fake"},
        {"choice": {"message": {"content": "I would drive the escape route; say 'escape' if you want it."}}, "model": "fake"},
    )
    seen_tools = []
    orig = llm.__call__

    async def spy(messages, locale=None, tools=None):
        seen_tools.append([t["function"]["name"] for t in (tools or [])])
        return await orig(messages, locale, tools)

    result = turn("what would happen if you escaped now?", chat_fn=spy)
    assert fresh.ros_node.autonomy_calls == [] and result["agent"]["pending_plan"] is None
    assert seen_tools and not (set(seen_tools[0]) & (set(ALL_MOTION) | {"request_arm"}))   # not even offered
    assert "escape" in result["reply"]


def test_blocked_question_tool_with_empty_model_text_still_offers_the_phrase(fresh):
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call("start_scan", {})]}}, "model": "fake"},
        {"choice": {"message": {"content": ""}}, "model": "fake"},
    )
    result = turn("what would happen if you mapped everything", chat_fn=llm)
    assert fresh.ros_node.autonomy_calls == []
    assert "nothing moved" in result["reply"] and "map the maze" in result["reply"]


def test_request_arm_is_dropped_on_a_question_turn(fresh):
    fresh.armed, fresh.robot_state = False, "DISARMED"
    llm = FakeLLM(
        {"choice": {"message": {"tool_calls": [tool_call("request_arm", {})]}}, "model": "fake"},
        {"choice": {"message": {"content": "You can arm when you want."}}, "model": "fake"},
    )
    result = turn("what do I do about the motors", chat_fn=llm)
    assert result["agent"]["pending_arm"] is False


def test_prompt_mirrors_dialect_and_states_the_confirm_card_rule():
    prompt = assistant_agent.SYSTEM_PROMPT
    assert "MIRROR THE OWNER'S DIALECT" in prompt and "Levantine" in prompt and "Never default to Egyptian" in prompt
    assert "Confirm / Cancel" in prompt and "QUESTION" in prompt


def test_arabic_turn_tells_the_model_the_locale_tag_is_not_the_dialect(fresh):
    llm = FakeLLM({"choice": {"message": {"content": "منيح، كل شي تمام."}}, "model": "fake"})
    turn("شو وضعنا يا زلمة", chat_fn=llm, locale="ar-EG")
    system_blocks = [m["content"] for m in llm.calls[0] if m["role"] == "system"]
    assert any("take the Arabic dialect from the own words" in b for b in system_blocks)
