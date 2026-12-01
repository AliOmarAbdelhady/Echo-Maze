"""Smart Core V2 L2a: the maze-completion prior as a SHADOW (echomaze_brain.core.completion_shadow, brain_node
parameter ml_completion_shadow).

Off by default, and off means off: nothing is loaded, computed, logged or published. On, the model is scored
once per scan decision outside the brain lock, logged as "[ML] completion shadow: ..." and published as an
advisory block, and nothing the robot does changes. A missing or broken model is reported once and the brain
goes on. Unit level: a real node without an executor. ROS level: the shared Harness on a 3x3 maze.
"""
import json
import os
import shutil
from pathlib import Path

import pytest
import rclpy
from std_msgs.msg import String

from echomaze_brain import brain_node
from echomaze_brain.brain_node import EchoMazeBrainNode, _edge_fingerprint
from echomaze_brain.core import completion_shadow
from echomaze_brain.core.completion_shadow import CompletionShadow
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import Direction, PlannedAction, Pose, Primitive, WallState

from test_brain_node_modes import Harness, make  # noqa: F401  (fixture)
from test_scan_ros import _small_maze

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST
SHADOW_ON = "ECHOMAZE_ML_COMPLETION_SHADOW"
TAG = "[ML] completion shadow:"
REPO = str(Path(__file__).resolve().parents[4])
REAL_MODEL = f"{REPO}/ml/completion/models/completion_v1.json"
REAL_EVALUATOR = f"{REPO}/ml/completion/completion_eval.py"
need_model = pytest.mark.skipif(not os.path.isfile(REAL_MODEL), reason="the completion model is not on this machine")


class LogSpy:
    """The node's logger, kept in a list (the ROS image replaces the logging class: caplog sees nothing)."""

    def __init__(self):
        self.lines = []

    def info(self, msg, *a, **k):
        self.lines.append(f"INFO {msg}")

    def warn(self, msg, *a, **k):
        self.lines.append(f"WARN {msg}")

    def error(self, msg, *a, **k):
        self.lines.append(f"ERROR {msg}")

    def debug(self, msg, *a, **k):
        pass

    def get_child(self, suffix, *a, **k):
        """rclpy's timers, clients and subscriptions take a child logger while the node is being built."""
        return self

    def set_level(self, *a, **k):
        pass

    def ml(self):
        return [line for line in self.lines if TAG in line]


@pytest.fixture
def log():
    """Installed on the CLASS before the node is built: the load status is logged inside __init__."""
    spy = LogSpy()
    EchoMazeBrainNode.get_logger = lambda self: spy
    yield spy
    del EchoMazeBrainNode.get_logger          # back to the ROS logger the class defines


def _node():
    node = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    for state in ("DISARMED", "ARMED"):
        node._on_robot_state(String(data=state))
    return node


@pytest.fixture
def brain(log):
    rclpy.init()
    node = _node()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _published(node):
    """The /maze/state JSON the node publishes, captured instead of sent."""
    out = []
    node.pub_state.publish = lambda msg: out.append(json.loads(msg.data))
    node._publish_telemetry_state()
    node.pub_state.publish = lambda msg: None
    return out[-1]


def _scan_nav(node):
    """A scan in progress: column 0 surveyed (openings and walls alternating), the rest of the 4x4 unknown."""
    maze = MazeMap(4, 4, known_border=False)
    for r in range(4):
        maze.set_wall(r, 0, E, WallState.WALL)
        if r + 1 < 4:
            maze.set_wall(r, 0, N, WallState.OPEN if r % 2 == 0 else WallState.WALL)
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 0, N), scan=ScanExplorer(maze, (1, 0)))
    node.navigator, node.maze_map, node._running = nav, maze, True
    return nav


def _nav_state(nav):
    return nav.pose.as_tuple(), nav.pose_certain, nav.pose_provisional, nav.status, _edge_fingerprint(nav.map)


def _decision_texts(states):
    """Every decision a run wrote, without the clock stamps that differ between two runs."""
    seen = {}
    for state in states:
        for d in state["decisions"]:
            evidence = {k: v for k, v in (d.get("evidence") or {}).items() if k != "timestamp"}
            seen[d["seq"]] = (d["seq"], d["action"], d["outcome"], d["why"], json.dumps(evidence, sort_keys=True))
    return [seen[k] for k in sorted(seen)]


# ---------------------------------------------------------------- the parameter and its default

def test_off_by_default_nothing_is_loaded_computed_logged_or_published(brain, log):
    assert brain.ml_completion_shadow is False and brain._ml_completion is None
    assert brain.get_parameter("ml_completion_shadow").get_parameter_value().bool_value is False
    nav = _scan_nav(brain)
    before = _nav_state(nav)
    brain._ml_shadow_after_decision(nav, PlannedAction(Primitive.TURN_R90))    # a no-op, on any navigator ...
    brain._ml_shadow_after_decision(None, None)                                  # ... even on a nonsense one
    assert _nav_state(nav) == before
    assert log.ml() == []                                                       # not one [ML] line
    assert "ml_completion_shadow" not in _published(brain)


# ---------------------------------------------------------------- missing or broken model: say it once, go on

def test_a_missing_model_is_logged_once_and_the_brain_goes_on(monkeypatch, log):
    monkeypatch.setenv(SHADOW_ON, "1")
    monkeypatch.setattr(completion_shadow, "DEFAULT_MODEL", "/nonexistent/models/completion_v1*.json")
    rclpy.init()
    try:
        brain = _node()
        assert brain.ml_completion_shadow is True and brain._ml_completion is None
        assert log.ml() == ["INFO [ML] completion shadow: no model found for /nonexistent/models/"
                            "completion_v1*.json; shadow off"]                    # said once, at load time
        nav = _scan_nav(brain)
        before = _nav_state(nav)
        for _ in range(5):
            brain._ml_shadow_after_decision(nav, PlannedAction(Primitive.FWD_CELL))
        brain._publish_telemetry_state()
        assert _nav_state(nav) == before and len(log.ml()) == 1
        assert _published(brain)["ml_completion_shadow"] == {"enabled": True, "loaded": False, "advisory": True}
        brain.destroy_node()
    finally:
        rclpy.shutdown()


def test_a_scan_still_completes_when_the_shadow_model_is_missing(make, monkeypatch):
    monkeypatch.setenv(SHADOW_ON, "1")
    monkeypatch.setattr(completion_shadow, "DEFAULT_MODEL", "/nonexistent/models/completion_v1*.json")
    h = make(_small_maze(), 3, 3)
    assert h.call("SCAN").success
    state = h.wait_stage({"SCAN_COMPLETE", "SCAN_INCOMPLETE", "FAULT"}, timeout=40)
    assert state["stage"] == "SCAN_COMPLETE", state
    assert state["ml_completion_shadow"] == {"enabled": True, "loaded": False, "advisory": True}


@need_model
@pytest.mark.parametrize("what", ["garbage_json", "wrong_schema", "no_evaluator"])
def test_a_broken_model_or_evaluator_is_a_status_line_never_an_exception(tmp_path, what):
    root = tmp_path / "ml" / "completion"
    (root / "models").mkdir(parents=True)
    model = root / "models" / "completion_v1.json"
    if what == "garbage_json":
        model.write_text("{not json")
    elif what == "wrong_schema":
        data = json.load(open(REAL_MODEL))
        data["metadata"]["schema"] = "something.else"
        model.write_text(json.dumps(data))
    else:
        shutil.copy(REAL_MODEL, model)
    evaluator = None                                   # derived beside the model: absent in the temporary tree
    shadow, status = CompletionShadow.load(str(model), evaluator)
    assert shadow is None and "shadow off" in status, status
    if what == "no_evaluator":                         # ... unless the real one is named
        shadow, status = CompletionShadow.load(str(model), REAL_EVALUATOR)
        assert shadow is not None and "loaded completion_v1.json" in status


# ---------------------------------------------------------------- on: scored on a copy, logged, published, never read back

@need_model
def test_on_the_shadow_is_logged_and_published_and_changes_nothing(monkeypatch, log):
    monkeypatch.setenv(SHADOW_ON, "1")
    rclpy.init()
    try:
        brain = _node()
        assert brain._ml_completion is not None and brain._ml_completion.num_trees == 172
        assert log.ml() == ["INFO [ML] completion shadow: loaded completion_v1.json (172 trees, isotonic; "
                            "advisory only, weight 0: nothing reads it)"]
        nav = _scan_nav(brain)
        before = _nav_state(nav)
        actions = (PlannedAction(Primitive.TURN_R90), PlannedAction(Primitive.FWD_CELL), PlannedAction(Primitive.HALT))
        for action in actions:
            brain._ml_shadow_after_decision(nav, action)
        assert _nav_state(nav) == before                              # pose, trust, status and every edge: untouched
        lines = [line for line in log.ml() if "unknown internal edges" in line]
        assert len(lines) == 3 and all("advisory, weight 0: nothing reads it" in line for line in lines)
        assert "model expects" in lines[0] and "tree maze leaves" in lines[0]
        result = brain._ml_completion_last
        assert result["advisory"] is True and result["cells"] == 16 and result["elapsed_ms"] >= 0.0
        assert 0.0 <= result["expected_open"] <= result["unknown_internal_edges"]
        assert result["edge"] is None or set(result["edge"]) == {"cell", "side", "p_open"}
        block = _published(brain)["ml_completion_shadow"]
        assert block["enabled"] is True and block["loaded"] is True and block["advisory"] is True
        assert block["unknown_internal_edges"] == result["unknown_internal_edges"]
        brain.destroy_node()
    finally:
        rclpy.shutdown()


@need_model
def test_an_ill_shadow_switches_itself_off_and_never_escapes(monkeypatch, log):
    monkeypatch.setenv(SHADOW_ON, "1")
    rclpy.init()
    try:
        brain = _node()
        nav = _scan_nav(brain)
        brain._ml_completion = object()                                # no evaluate(): a broken shadow
        before = _nav_state(nav)
        brain._ml_shadow_after_decision(nav, PlannedAction(Primitive.FWD_CELL))     # must not raise
        brain._ml_shadow_after_decision(nav, PlannedAction(Primitive.FWD_CELL))
        brain._ml_shadow_after_decision("not a navigator", None)                   # nothing in here may escape either
        assert brain._ml_completion is None and _nav_state(nav) == before
        switched_off = [line for line in log.lines if "switched off after AttributeError" in line]
        assert len(switched_off) == 1                                 # once, then silence
        brain.destroy_node()
    finally:
        rclpy.shutdown()


@need_model
def _scan_once():
    """One complete scan in a ROS context of its own: two Harnesses cannot live side by side (one rclpy.init each)."""
    h = Harness(_small_maze(), 3, 3)
    try:
        assert h.call("SCAN").success
        state = h.wait_stage({"SCAN_COMPLETE", "SCAN_INCOMPLETE", "FAULT"}, timeout=40)
        assert state["stage"] == "SCAN_COMPLETE", state
        return {"primitives": list(h.fake.executed), "map": _edge_fingerprint(h.brain.maze_map),
                "decisions": _decision_texts(h.states), "shadow": state.get("ml_completion_shadow")}
    finally:
        h.close()


def test_identity_the_same_scan_decides_the_same_with_the_shadow_off_and_on(monkeypatch):
    """Bit-identical behaviour with it off: two scans of the same maze, shadow off then on, execute the same
    primitives, end on the same map and write the same decisions. The shadow adds one advisory block, nothing else."""
    monkeypatch.delenv(SHADOW_ON, raising=False)
    off = _scan_once()
    monkeypatch.setenv(SHADOW_ON, "1")
    on = _scan_once()
    assert off["primitives"] == on["primitives"]
    assert off["map"] == on["map"]
    assert off["decisions"] == on["decisions"]
    assert off["shadow"] is None                                       # off: the block is not even published
    assert on["shadow"]["enabled"] is True and on["shadow"]["loaded"] is True and on["shadow"]["advisory"] is True
    assert on["shadow"]["cells"] == 9                                     # scored for one of this run's decisions
    assert on["shadow"]["decision_seq"] in [d[0] for d in on["decisions"]]


# ---------------------------------------------------------------- the loader itself (pure Python)

@need_model
def test_the_wildcard_loads_the_newest_model_version(tmp_path):
    root = tmp_path / "ml" / "completion"
    (root / "models").mkdir(parents=True)
    shutil.copy(REAL_EVALUATOR, root / "completion_eval.py")
    for version in (1, 2, 10):
        shutil.copy(REAL_MODEL, root / "models" / f"completion_v{version}.json")
    shadow, status = CompletionShadow.load(str(root / "models" / "completion_v*.json"))
    assert shadow is not None and shadow.model_name == "completion_v10.json"     # not "v2" (text order)
    assert "loaded completion_v10.json" in status and "advisory only" in status
    assert CompletionShadow.load(str(root / "models" / "completion_v3*.json"))[1].endswith("shadow off")


def test_a_plain_path_that_is_not_there_and_an_empty_pattern_are_reported():
    assert CompletionShadow.load("/nowhere/model.json") == (None, "no model found for /nowhere/model.json; shadow off")
    assert CompletionShadow.load("") == (None, "no model found for ; shadow off")
    assert brain_node.completion_shadow is completion_shadow              # the node reads this module's constants
