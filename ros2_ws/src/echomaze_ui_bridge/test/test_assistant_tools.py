"""ToolExecutor: every tool against a fake brain, the move_back no-rear-sonar
rules, the running-stage policy (#5), lease/armed/brain-absent gates."""
import asyncio

import pytest

from echomaze_ui_bridge import server
from echomaze_ui_bridge.assistant_tools import (
    TOOL_NAMES, ToolError, ToolExecutor, AGENT_CLIENT_ID,
    PRIM_FWD_CELL, PRIM_TURN_L90, PRIM_TURN_R90, PRIM_TURN_180, PRIM_BACK_CELL,
)


class _Fut:
    def __init__(self, success=True, message="ok", ticks=120):
        self._r = type("R", (), {"success": success, "message": message, "ticks_traveled": ticks})()

    def done(self):
        return True

    def result(self):
        return self._r


class FakeBrain:
    def __init__(self, motion_reject=None):
        self.motions = []
        self.autonomy_calls = []
        self.wheels = []
        self.estops = 0
        self.disarms = 0
        self.arms = 0
        self._motion_reject = motion_reject

    def call_agent_motion(self, prim, param):
        self.motions.append((prim, param))
        if self._motion_reject is not None:
            return _Fut(False, self._motion_reject, 0)
        return _Fut(True, "ok", 184)

    def call_autonomy(self, mode, row, col):
        self.autonomy_calls.append((mode, row, col))
        return _Fut(True, f"{mode} started")

    def call_cmd_wheels(self, l, r, ttl):
        self.wheels.append((l, r, ttl))
        return True

    def call_estop(self):
        self.estops += 1
        return _Fut()

    def call_disarm(self):
        self.disarms += 1
        return _Fut()

    def call_arm(self):
        self.arms += 1
        return _Fut(True, "ARMED")

    def get_logger(self):
        import logging
        return logging.getLogger("fake")


@pytest.fixture
def fresh():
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
    server.state.pose_inside_maze = True
    server.state.front_range_mm = 350
    server.state.map_payload = None
    server.state.pwm_l = server.state.pwm_r = 0
    yield server.state
    server.state.ros_node = None


def run(coro):
    return asyncio.run(coro)


# --- every tool, happy path ------------------------------------------------------

def test_tool_registry_shape():
    assert len(TOOL_NAMES) == 16
    assert "get_maze_parts" in TOOL_NAMES
    for forbidden in ("arm", "estop", "clear_fault", "realign", "teleop"):
        assert forbidden not in TOOL_NAMES, f"{forbidden} must never be an agent tool"


def test_every_read_tool(fresh):
    ex = ToolExecutor(fresh)
    status = run(ex.execute("get_status", {}))
    assert status["robot_state"] == "ARMED" and status["pose"]["row"] == 1
    assert run(ex.execute("get_map", {}))["maze"] == {"rows": 4, "cols": 4}
    fresh.autonomy_decisions = [{"action": "TURN_LEFT", "why": "dead end"}]
    assert run(ex.execute("get_decisions", {}))["decisions"][-1]["why"] == "dead end"


def test_motion_tools_happy_path(fresh):
    ex = ToolExecutor(fresh)
    assert run(ex.execute("move_forward", {"cells": 2}))["cells"] == 2
    assert run(ex.execute("turn", {"angle_deg": 90}))
    assert run(ex.execute("turn", {"angle_deg": -90}))
    assert run(ex.execute("turn", {"angle_deg": 180}))
    assert run(ex.execute("move_back", {}))
    assert fresh.ros_node.motions == [(PRIM_FWD_CELL, 2), (PRIM_TURN_R90, 0), (PRIM_TURN_L90, 0),
                                      (PRIM_TURN_180, 0), (PRIM_BACK_CELL, 1)]


def test_mode_tools_use_the_same_autonomy_path(fresh):
    ex = ToolExecutor(fresh)
    assert run(ex.execute("start_scan", {}))["stage"] == "SCANNING"
    # While scanning, other modes are refused (policy #5)...
    with pytest.raises(ToolError):
        run(ex.execute("start_escape", {}))
    # ...and a pause parks the scan safely (SCAN_STOP to the brain).
    assert run(ex.execute("pause_scan", {}))["ok"]
    assert ("SCAN", 0, 0) in fresh.ros_node.autonomy_calls
    assert ("SCAN_STOP", 0, 0) in fresh.ros_node.autonomy_calls
    # After the scan fully settles (stage leaves STOPPING), the other modes run.
    fresh.autonomy_mode, fresh.autonomy_stage = "MANUAL", "IDLE"
    assert run(ex.execute("start_escape", {}))["stage"] == "ESCAPING"
    fresh.autonomy_mode, fresh.autonomy_stage = "MANUAL", "IDLE"
    assert run(ex.execute("goto_cell", {"row": 3, "col": 2}))["stage"] == "NAVIGATING"
    assert ("ESCAPE", 0, 0) in fresh.ros_node.autonomy_calls
    assert ("A_TO_B", 3, 2) in fresh.ros_node.autonomy_calls


def test_halt_stops_everything(fresh):
    fresh.autonomy_mode, fresh.autonomy_stage = "ESCAPE", "ESCAPING"
    ex = ToolExecutor(fresh)
    out = run(ex.execute("halt", {}))
    assert out["motion_stopped"]
    assert (0, 0, 0) in fresh.ros_node.wheels            # PWM zeroed via _stop_motion
    assert fresh.ros_node.motions[-1][0] == 5            # HALT primitive
    assert ("MANUAL", 0, 0) in fresh.ros_node.autonomy_calls


def test_request_arm_proposes_only(fresh):
    out = run(ToolExecutor(fresh).execute("request_arm", {}))
    assert out["requires_owner_confirm"] is True
    assert fresh.ros_node.arms == 0                       # nothing armed by the agent


def test_disarm_zeroes_and_calls(fresh):
    run(ToolExecutor(fresh).execute("disarm", {}))
    assert fresh.ros_node.disarms == 1
    assert not fresh.armed


def test_export_map_writes_file(fresh, tmp_path, monkeypatch):
    monkeypatch.setenv("TMPDIR", str(tmp_path))
    import tempfile
    tempfile.tempdir = str(tmp_path)  # export uses gettempdir
    out = run(ToolExecutor(fresh).execute("export_map", {}))
    import os
    assert os.path.isfile(out["path"]) and out["path"].endswith(".json")


# --- argument validation ----------------------------------------------------------

def test_invalid_args_rejected(fresh):
    ex = ToolExecutor(fresh)
    for name, args in [("move_forward", {"cells": 99}), ("move_forward", {"cells": 0}),
                       ("turn", {"angle_deg": 45}), ("turn", {"angle_deg": 0}),
                       ("goto_cell", {"row": 9, "col": 1})]:
        with pytest.raises(ToolError) as err:
            run(ex.execute(name, args))
        assert err.value.code == "bad_args", (name, args)


def test_unknown_tool_name_rejected(fresh):
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("teleport", {}))
    assert err.value.code == "unknown_tool"


def test_forward_out_of_maze_refused(fresh):
    fresh.pose_row, fresh.pose_heading = 3, 0   # facing N on the top row
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_forward", {"cells": 2}))
    assert err.value.code == "out_of_maze"
    assert "fix" in err.value.why or err.value.fix          # bilingual why + fix present


# --- move_back: the no-rear-sonar rules (review change #1) --------------------

def test_back_over_one_cell_refused(fresh):
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_back", {"cells": 2}))
    assert err.value.code == "back_limit"


def test_back_refused_when_pose_unknown(fresh):
    fresh.pose_known = False
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_back", {}))
    assert err.value.code == "rear_unknown"
    assert "turn 180" in err.value.fix["en"].lower()


def test_back_refused_when_border_behind(fresh):
    fresh.pose_row, fresh.pose_heading = 0, 0   # facing N: behind is row -1 (outside)
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_back", {}))
    assert err.value.code == "rear_unknown"


def test_back_refused_when_brain_says_rear_unknown(fresh):
    server.state.ros_node = FakeBrain(motion_reject="refused: rear edge behind is unknown")
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_back", {}))
    assert err.value.code == "rear_unknown"
    assert "turn 180" in err.value.fix["en"].lower()


def test_back_ok_when_safe(fresh):
    fresh.pose_row, fresh.pose_heading = 2, 0   # row 1 behind, inside
    out = run(ToolExecutor(fresh).execute("move_back", {"cells": 1}))
    assert out["ok"] and fresh.ros_node.motions == [(PRIM_BACK_CELL, 1)]


# --- policy #5: running stage gates -------------------------------------------------

@pytest.mark.parametrize("tool,args", [
    ("move_forward", {"cells": 1}), ("move_back", {}), ("turn", {"angle_deg": 90}),
    ("start_scan", {}), ("start_escape", {}), ("goto_cell", {"row": 0, "col": 0}),
    ("set_mode_manual", {}),
])
def test_motion_and_mode_refused_while_scanning(fresh, tool, args):
    fresh.autonomy_mode, fresh.autonomy_stage = "SCAN", "SCANNING"
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute(tool, args))
    assert err.value.code == "mode_running"
    assert "SCANNING" in err.value.why["en"]


@pytest.mark.parametrize("stage", ["ESCAPING", "NAVIGATING"])
def test_motion_refused_while_escaping_navigating(fresh, stage):
    fresh.autonomy_stage = stage
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_forward", {"cells": 1}))
    assert err.value.code == "mode_running"


@pytest.mark.parametrize("tool", ["get_status", "get_map", "get_decisions", "get_maze_parts",
                                  "halt", "pause_scan", "disarm"])
def test_allowed_tools_while_running(fresh, tool):
    fresh.autonomy_mode, fresh.autonomy_stage = "SCAN", "SCANNING"
    out = run(ToolExecutor(fresh).execute(tool, {}))
    assert out.get("ok", True)


# --- armed / lease / brain gates -----------------------------------------------------

def test_motion_refused_when_not_yet_armed_never_asks_the_owner_to_arm(fresh):
    fresh.armed = False
    fresh.robot_state = "DISARMED"
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_forward", {"cells": 1}))
    assert err.value.code == "not_armed"
    fix = err.value.fix["en"].lower()
    assert "switched on" in fix and "arm" not in fix.replace("armed", "")    # always armed: no ARM step for the owner


def test_motion_refused_when_human_holds_lease(fresh):
    fresh.current_lease = {"client_id": "web_cockpit_x", "expires_at_ms": 9e15}
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_forward", {"cells": 1}))
    assert err.value.code == "lease_held"


def test_motion_ok_when_agent_holds_lease(fresh):
    fresh.current_lease = {"client_id": AGENT_CLIENT_ID, "expires_at_ms": 9e15}
    assert run(ToolExecutor(fresh).execute("move_forward", {"cells": 1}))["ok"]


def test_motion_refused_without_brain(fresh):
    fresh.ros_node = None
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_forward", {"cells": 1}))
    assert err.value.code == "brain_absent"


def test_brain_refusal_maps_to_bilingual_error(fresh):
    server.state.ros_node = FakeBrain(motion_reject="refused: heading frame invalid")
    with pytest.raises(ToolError) as err:
        run(ToolExecutor(fresh).execute("move_forward", {"cells": 1}))
    assert err.value.code == "brain_refused"
    assert err.value.why["ar"]


# --- get_maze_parts graceful degradation ----------------------------------------------

def test_maze_parts_unavailable_without_module(fresh):
    out = run(ToolExecutor(fresh).execute("get_maze_parts", {}))
    assert out["available"] is False and "reason" in out


def test_maze_parts_uses_module_when_present(fresh, monkeypatch):
    import sys, types
    fake = types.ModuleType("echomaze_brain.core.maze_parts")
    fake.describe = lambda payload: {"part": "junction", "exit_candidates": [[3, 3]], "frontier": [[0, 1]]}
    monkeypatch.setitem(sys.modules, "echomaze_brain.core.maze_parts", fake)
    monkeypatch.setitem(sys.modules, "echomaze_brain.core", types.ModuleType("echomaze_brain.core"))
    out = run(ToolExecutor(fresh).execute("get_maze_parts", {}))
    assert out["available"] is True and out["part"] == "junction"
