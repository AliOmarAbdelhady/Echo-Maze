"""Smart Core V2 on the gateway side, and the AI-agent step-(b) follow-ups that live in the ui_bridge:

* the wait for one /agent/motion request scales with the primitive (step (b), open risk 2) and a HALT is
  dispatched first, confirmed last (step (b): "HALT must never wait on a long timeout");
* what the brain reports about a move that ran and left the pose or the heading untrusted becomes
  WHY + HOW TO FIX ("say 'recover' / place the robot"), and 'recover' answers with what to do;
* get_maze_parts returns the labels the brain publishes on /maze/state, else labels the map the bridge holds,
  else an honest 'unavailable' (L2b); get_decisions carries the structured evidence beside the text (L4).
"""
import asyncio
import time
import uuid

import pytest

from echomaze_ui_bridge import assistant_tools, server
from echomaze_ui_bridge.assistant_agent import agent_turn, fast_path_kind
from echomaze_ui_bridge.assistant_tools import (
    HALT_CONFIRM_S, PRIM_BACK_CELL, PRIM_FWD_CELL, PRIM_HALT, PRIM_TURN_180, ToolError, ToolExecutor, motion_timeout_s,
)
from echomaze_ui_bridge.parse_intent import parse_intent
from test_assistant_tools import FakeBrain

TURN_FAILED = ("turn did not complete (timed out); the heading is now uncertain and no autonomous run will start "
               "until the robot is placed again (Recover)")
AROUND_FAILED = ("could not turn around (stalled); the heading is now uncertain and no autonomous run will start "
                 "until the robot is placed again (Recover)")
UNVERIFIED = ("moved forward 1 cell(s); front-range correction withheld (unknown): travelled 0 mm = 0 cell(s). "
              "The position estimate is now unverified: place the robot with Recover before trusting the position "
              "(believed at (1,0) facing N)")
FIX = "Say 'recover', or tap the car's square under Place the car (tap again to turn it), then SET CAR HERE"


@pytest.fixture
def fresh():
    """The whole bridge state is restored afterwards: the fields added here must not leak into other test files."""
    saved = dict(vars(server.state))
    server.state.ros_node = FakeBrain()
    server.state.armed = True
    server.state.robot_state = "ARMED"
    server.state.autonomy_mode, server.state.autonomy_stage = "MANUAL", "IDLE"
    server.state.autonomy_goal = None
    server.state.autonomy_scan = None
    server.state.current_lease = None
    server.state.maze_rows = server.state.maze_cols = 4
    server.state.pose_row, server.state.pose_col, server.state.pose_heading = 1, 1, 0
    server.state.pose_known, server.state.pose_provisional = True, False
    server.state.front_range_mm = 350
    server.state.pwm_l = server.state.pwm_r = 0
    yield server.state
    server.state.__dict__.clear()
    server.state.__dict__.update(saved)


def run(coro):
    return asyncio.run(coro)


def say(text, locale="en-US"):
    return asyncio.run(agent_turn(text, locale, server.state, f"test_{uuid.uuid4().hex[:8]}"))


def execute(name, args=None):
    return run(ToolExecutor(server.state).execute(name, args or {}))


# --- the wait for one motion request scales with the primitive -----------------------------------

def test_the_motion_wait_scales_with_the_primitive_and_halts_is_short():
    fwd1, fwd2, fwd3 = (motion_timeout_s(PRIM_FWD_CELL, n) for n in (1, 2, 3))
    turn, back = motion_timeout_s(PRIM_TURN_180), motion_timeout_s(PRIM_BACK_CELL, 1)
    assert fwd3 > fwd2 > fwd1 > 20.0                           # a 2- or 3-cell FWD outgrew the old flat 20 s
    assert turn > 20.0 > motion_timeout_s(PRIM_HALT) == HALT_CONFIRM_S
    assert back > fwd1 + turn                                  # the composite: two turns and a FWD
    brain = pytest.importorskip("echomaze_brain.core.motion_budget")       # one source of truth with the brain
    primitive = pytest.importorskip("echomaze_brain.core.types").Primitive
    # Every FWD waits its cells x one cell budget plus the firmware's fixed align phase: at the real car's
    # 180 mm/s even one cell outgrows the turns' flat 15 s.
    assert fwd3 - fwd2 == pytest.approx(brain.cell_s())
    assert fwd2 - fwd1 == pytest.approx(brain.cell_s())
    assert fwd1 - turn == pytest.approx(brain.AGENT_FWD_MEASURE_S                # a FWD carries its ruler around it
                                        + brain.result_wait_s(primitive.FWD_CELL, 1) - brain.RESULT_WAIT_S)
    assert (fwd1, fwd3, turn, back) == (brain.gateway_timeout_s(PRIM_FWD_CELL, 1), brain.gateway_timeout_s(PRIM_FWD_CELL, 3),
                                        brain.gateway_timeout_s(PRIM_TURN_180), brain.gateway_timeout_s(PRIM_BACK_CELL, 1))


def test_each_call_waits_exactly_what_its_primitive_needs(fresh, monkeypatch):
    seen = []
    real = assistant_tools._await_future
    monkeypatch.setattr(assistant_tools, "_await_future",
                        lambda fut, timeout_s=6.0: seen.append(timeout_s) or real(fut, timeout_s))
    assert execute("move_forward", {"cells": 2})["ok"]           # (1,1) -> (3,1): the farthest legal 2-cell move here
    assert execute("turn", {"angle_deg": 180})["ok"]
    assert execute("move_back", {"cells": 1})["ok"]
    assert execute("halt")["ok"]
    assert seen == [motion_timeout_s(PRIM_FWD_CELL, 2), motion_timeout_s(PRIM_TURN_180),
                    motion_timeout_s(PRIM_BACK_CELL, 1), HALT_CONFIRM_S]


def test_a_brain_without_the_budget_module_still_gets_a_conservative_wait(monkeypatch):
    import builtins
    real_import = builtins.__import__

    def no_budget(name, *args, **kwargs):
        if name.startswith("echomaze_brain.core.motion_budget"):
            raise ImportError("older brain")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_budget)
    assert motion_timeout_s(PRIM_FWD_CELL, 1) == assistant_tools.FALLBACK_MOTION_TIMEOUT_S >= 90.0
    assert motion_timeout_s(PRIM_BACK_CELL, 1) >= motion_timeout_s(PRIM_FWD_CELL, 1)
    assert motion_timeout_s(PRIM_HALT) == HALT_CONFIRM_S


def test_an_unanswered_move_says_the_car_may_still_be_moving(fresh, monkeypatch):
    class Never:
        def done(self):
            return False

    fresh.ros_node.call_agent_motion = lambda prim, param: Never()
    monkeypatch.setattr(assistant_tools, "motion_timeout_s", lambda prim, param=0: 0.2)   # do not wait 37 s here
    with pytest.raises(ToolError) as err:
        execute("move_forward", {"cells": 1})
    assert err.value.code == "brain_timeout"
    assert "may still be moving" in err.value.why["en"] and "stop" in err.value.fix["en"].lower()


# --- HALT: fired first, confirmed last -----------------------------------------------------------

class OrderedBrain(FakeBrain):
    """The gateway's calls, in the order it makes them."""

    def __init__(self, halt_fut=None):
        super().__init__()
        self.order, self._halt_fut = [], halt_fut

    def call_cmd_wheels(self, l, r, ttl):
        self.order.append("wheels")
        return super().call_cmd_wheels(l, r, ttl)

    def call_agent_motion(self, prim, param):
        self.order.append(f"motion:{prim}")
        return self._halt_fut if prim == PRIM_HALT and self._halt_fut is not None else super().call_agent_motion(prim, param)

    def call_autonomy(self, mode, row, col):
        self.order.append(f"autonomy:{mode}")
        return super().call_autonomy(mode, row, col)


def test_halt_is_fired_before_the_autonomy_calls_and_confirmed_afterwards(fresh):
    fresh.ros_node = OrderedBrain()
    fresh.autonomy_mode, fresh.autonomy_stage = "ESCAPE", "ESCAPING"
    out = execute("halt")
    # Local zero first; the HALT request goes out before anything that could take time; the answer is read at the end.
    assert fresh.ros_node.order == ["wheels", f"motion:{PRIM_HALT}", "autonomy:MANUAL"]
    assert out == {"ok": True, "motion_stopped": True, "autonomy": "manual", "halt_confirmed": True}


def test_halt_never_waits_like_a_motion(fresh):
    class Never:
        def done(self):
            return False

        def result(self):
            raise AssertionError("an unfinished future has no result")

    fresh.ros_node = OrderedBrain(halt_fut=Never())
    fresh.autonomy_mode, fresh.autonomy_stage = "SCAN", "SCANNING"
    started = time.monotonic()
    out = execute("halt")
    elapsed = time.monotonic() - started
    assert out["ok"] and out["motion_stopped"] and out["halt_confirmed"] is False
    assert HALT_CONFIRM_S - 0.3 <= elapsed < HALT_CONFIRM_S + 2.0     # its own short wait, never a motion wait
    assert fresh.ros_node.order[1] == f"motion:{PRIM_HALT}"


def test_a_failed_halt_confirmation_changes_nothing(fresh):
    class Broken:
        def done(self):
            return True

        def result(self):
            raise RuntimeError("service went away")

    fresh.ros_node = OrderedBrain(halt_fut=Broken())
    out = execute("halt")
    assert out["ok"] and out["motion_stopped"] and out["halt_confirmed"] is False


# --- what the brain says about a move that ran ---------------------------------------------------

@pytest.mark.parametrize("message,cause", [(TURN_FAILED, "timed out"), (AROUND_FAILED, "stalled")])
def test_a_failed_turn_becomes_why_plus_how_to_fix(message, cause):
    err = ToolExecutor._map_brain_refusal(message)
    assert err.code == "heading_uncertain"
    assert f"A turn did not complete ({cause})" in err.why["en"]
    assert "which way I'm facing" in err.why["en"] and "autonomous run" in err.why["en"]
    assert err.fix["en"].rstrip(".") == FIX
    assert "استعادة" in err.fix["ar"] and err.why["ar"] and "اتجاهي" in err.why["ar"]


def test_an_unverified_position_becomes_recover_too():
    cut_off = ("forward 1 cell(s): was cut off (link lost or the robot is no longer ARMED); the position is now "
               "uncertain: place the robot with Recover before an autonomous run (believed at (0,0) facing N)")
    for message in (UNVERIFIED, cut_off):
        err = ToolExecutor._map_brain_refusal(message)
        assert err.code == "pose_unverified", message
        assert "trust my position" in err.why["en"] and err.fix["en"].startswith("Say 'recover'")
        assert "استعادة" in err.fix["ar"]


@pytest.mark.parametrize("message,code", [
    ("not ARMED: robot state is DISARMED; ARM the motors first", "not_armed"),
    ("cannot move back: the cell behind is not known open on the map (the car has no rear sonar)", "rear_unknown"),
    ("scan stop in progress: wait until the robot is parked", "scan_stopping"),
    ("heading frame invalid: place the robot again (DISARM -> PLACE ROBOT -> ARM)", "brain_refused"),
    ("cannot move back: the position estimate is not certain (turn 180 and go forward instead)", "rear_unknown"),
    ("forward 1 would leave the maze from (3,0) facing N", None),
    ("forward 1 cell(s): stopped early (blocked by an obstacle); travelled 0 of 1 cell(s); believed at (0,0) facing N", None),
    ("an agent motion is already executing; wait for it to finish or say stop", None),
    ("unknown primitive type 6", None),
])
def test_every_other_brain_message_keeps_its_class(message, code):
    err = ToolExecutor._map_brain_refusal(message)
    assert (err.code if err else None) == code


def test_the_owner_hears_why_and_how_to_fix_after_a_failed_turn(fresh):
    fresh.ros_node = FakeBrain(motion_reject=TURN_FAILED)
    result = say("turn left")
    assert result["source"] == "grammar" and fresh.ros_node.motions == [(2, 0)]
    assert "A turn did not complete (timed out)" in result["reply"] and "which way I'm facing" in result["reply"]
    assert "Say 'recover', or tap the car's square under Place the car" in result["reply"]
    action = result["actions"][0]
    assert action["result"] == "refused" and action["code"] == "heading_uncertain"
    assert "استعادة" in action["fix"]["ar"] and "لم يكتمل اللف" in action["why"]["ar"]
    arabic = say("لف شمال", locale="ar-EG")
    assert "استعادة" in arabic["reply"] and "لم يكتمل اللف" in arabic["reply"]


def test_a_move_that_left_the_position_unverified_is_told_as_such(fresh):
    fresh.ros_node = FakeBrain(motion_reject=UNVERIFIED)
    result = say("go forward 1")
    assert "I can no longer trust my position estimate: front-range correction withheld" in result["reply"]
    assert "Say 'recover'" in result["reply"]
    assert result["actions"][0]["code"] == "pose_unverified"


# --- 'recover' ----------------------------------------------------------------------------------

@pytest.mark.parametrize("text", ["recover", "say recovery please", "استعادة", "أعد وضعي"])
def test_recover_is_a_read_that_never_moves_anything(fresh, text):
    assert parse_intent(text) == {"kind": "recover"}
    assert fast_path_kind(text) is None                              # it is not a stop
    fresh.pose_known = False
    result = say(text, locale="ar-EG" if "ا" in text else "en-US")
    assert "recover" in result["reply"].lower() or "استعادة" in result["reply"]
    assert fresh.ros_node.motions == [] and fresh.ros_node.autonomy_calls == [] and fresh.ros_node.wheels == []


def test_recover_explains_how_to_place_the_robot_when_the_pose_is_not_trusted(fresh):
    fresh.pose_known = False
    result = say("recover")
    assert "I can't trust my position or my facing" in result["reply"]
    assert "row 2, column 2" in result["reply"]                        # the stale cell, 1-based, labelled a belief
    assert "place me by hand" in result["reply"] and "SET CAR HERE" in result["reply"] and "I can't place myself" in result["reply"]
    fresh.pose_known = True
    assert "Nothing to recover" in say("recover")["reply"]
    fresh.robot_state = "FAULT_ESTOP"
    fault = say("recover")["reply"]
    assert "A fault is latched (FAULT_ESTOP)" in fault and "tap a mission" in fault and "can't clear a fault myself" in fault


def test_recover_does_not_steal_other_utterances():
    for text, kind in (("where am i", "where"), ("status", "status"), ("stop", "stop"), ("what part of the maze am i in", "parts"),
                       ("go forward 2", "forward"), ("turn 45 degrees", "unknown"), ("battery", "battery")):
        assert parse_intent(text)["kind"] == kind, text


# --- maze parts (L2b) ---------------------------------------------------------------------------

def _fake_map():
    """4x4, unscanned except a T-junction at (1,1) and the three cells it opens to (one of them still a frontier)."""
    maze_map = pytest.importorskip("echomaze_brain.core.maze_map", reason="the brain package is not importable here")
    exporters = pytest.importorskip("echomaze_brain.core.exporters")
    parts = pytest.importorskip("echomaze_brain.core.maze_parts")
    from echomaze_brain.core.types import Direction, WallState
    m = maze_map.MazeMap(4, 4, known_border=False)
    for d, st in ((Direction.NORTH, WallState.OPEN), (Direction.EAST, WallState.OPEN),
                  (Direction.WEST, WallState.OPEN), (Direction.SOUTH, WallState.WALL)):
        m.set_wall(1, 1, d, st)
    # An edge belongs to both of its cells: never overwrite the junction's own openings from a neighbour.
    for cell, opening in (((2, 1), Direction.SOUTH), ((1, 2), Direction.WEST), ((1, 0), Direction.EAST)):
        for d in Direction:
            if d != opening and not (cell == (2, 1) and d == Direction.NORTH):   # (2,1) north stays UNKNOWN
                m.set_wall(cell[0], cell[1], d, WallState.WALL)
    pose = {"row": 1, "col": 1, "heading": 0, "pose_known": True, "inside_maze": True}
    published = parts.describe(m, pose)
    grid = exporters.export_occupancy_grid(m, resolution=0.365 / 7.0, cell_size_m=0.365)
    return published, grid


def test_get_maze_parts_returns_the_labels_the_brain_publishes(fresh):
    published, _ = _fake_map()
    assert published["part"] == "junction3"                           # the fixture is what it claims to be
    server.apply_brain_state({"maze_parts": published, "maze": {"rows": 4, "cols": 4}})
    out = execute("get_maze_parts")
    assert out["available"] is True and out["part"] == "junction3" and out["source"] == "brain"
    assert out["description"].startswith("T-junction") and out["summary"]["reachable_cells"] == 4
    assert server.autonomy_snapshot()["maze_parts"]["part"] == "junction3"


def test_without_a_brain_block_the_bridge_labels_the_map_it_holds(fresh):
    published, grid = _fake_map()
    fresh.map_payload = {"width": grid["width"], "height": grid["height"], "resolution": grid["resolution"],
                         "origin": grid["origin"], "data": grid["data"], "stats": {}}
    out = execute("get_maze_parts")
    assert out["available"] is True and out["part"] == "junction3" and out["source"] == "bridge"
    for key in ("description", "open_directions", "frontier_total", "exit_candidates"):
        assert out[key] == published[key], key                         # the same labels, computed from the /map grid


def test_parts_are_honest_without_a_map_or_a_trusted_pose(fresh):
    out = execute("get_maze_parts")
    assert out["available"] is False and out["reason"] == "no map data yet"
    published, _ = _fake_map()
    server.apply_brain_state({"maze_parts": dict(published, part="unknown", pose=dict(published["pose"], known=False),
                                                 description="The robot's own cell is not known, so the part it is in cannot be named.")})
    out = execute("get_maze_parts")
    assert out["part"] == "unknown" and out["available"] is True and "cannot be named" in out["description"]


def test_a_brain_that_stops_sending_maze_parts_keeps_the_last_ones(fresh):
    published, _ = _fake_map()
    server.apply_brain_state({"maze_parts": published})
    server.apply_brain_state({"stage": "IDLE"})                         # an older brain: the field is simply absent
    assert execute("get_maze_parts")["part"] == "junction3"
    server.apply_brain_state({"maze_parts": {"available": False, "part": "unknown", "reason": "maze parts not computable (X)"}})
    assert execute("get_maze_parts")["reason"].startswith("maze parts not computable")


def test_the_parts_answer_uses_the_brains_sentence_and_the_progress(fresh):
    published, _ = _fake_map()
    server.apply_brain_state({"maze_parts": published})
    result = say("what part of the maze am i in")
    assert result["reply"].startswith("T-junction with three openings")
    assert "unexplored cell(s) left" in result["reply"] and "% explored" in result["reply"]
    arabic = say("اي جزء من المتاهة انا فيه", locale="ar-EG")
    assert arabic["reply"].startswith("أنت في تقاطع ثلاثي") and "خلية غير مستكشفة" in arabic["reply"]
    server.apply_brain_state({"maze_parts": dict(published, frontier_total=0)})
    assert "fully explored" in say("what part of the maze am i in")["reply"]


# --- decisions (L4): the structured evidence rides beside the text --------------------------------

def _entry(seq, action, why, decided_by, action_edge):
    return {"seq": seq, "t_ms": seq, "outcome": "MOVE", "action": action, "reason": "", "why": why,
            "pose": {"r": 1, "c": 1, "h": 0},
            "evidence": {"schema": "why_record.v1", "seq": seq, "chosen_action": action, "decided_by": decided_by,
                         "pose": {"r": 1, "c": 1, "h": "NORTH", "certain": True},
                         "map": {"edges": {"N": "OPEN", "E": "WALL", "S": "WALL", "W": "WALL"}, "action_edge": action_edge}}}


def test_decisions_keep_their_structured_evidence_through_the_bridge(fresh):
    first = _entry(6, "FWD_CELL", "moving forward; north edge is open; nearest unexplored cell 2 cell(s) away",
                   "rule:scan_explorer.nearest_frontier", "OPEN")
    last = _entry(7, "TURN_R90", "turning right; look east", "rule:scan_explorer.look_tour", "WALL")
    server.apply_brain_state({"decisions": [first, last], "last_decision": last})
    out = execute("get_decisions", {"limit": 2})
    assert [d["action"] for d in out["decisions"]] == ["FWD_CELL", "TURN_R90"] and out["last"] is last
    assert out["decisions"][0]["evidence"]["decided_by"] == "rule:scan_explorer.nearest_frontier"
    assert out["decisions"][1]["evidence"]["map"]["action_edge"] == "WALL"          # the edge the turn is about
    assert server.autonomy_snapshot()["decisions"][1]["evidence"]["pose"]["certain"] is True
    assert execute("get_decisions", {"limit": 1})["decisions"] == [last]           # newest last, as before
    assert "turning right; look east" in say("why")["reply"]                         # the text answer is unchanged


def test_a_legacy_decisions_payload_without_evidence_still_works(fresh):
    entry = {"seq": 1, "t_ms": 1, "outcome": "MOVE", "action": "TURN_LEFT", "reason": "", "why": "dead end", "pose": {"r": 1, "c": 2, "h": 0}}
    server.apply_brain_state({"decisions": [entry], "last_decision": entry})
    out = execute("get_decisions")
    assert out["decisions"] == [entry] and "evidence" not in out["decisions"][0]
