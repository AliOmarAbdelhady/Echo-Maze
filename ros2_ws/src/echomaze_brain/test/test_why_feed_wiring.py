"""Smart Core V2 integration (L4 why-feed, L2b maze parts): every decision site leaves one record, the record is
published on the decisions path the UI and the agent already read, and recording changes nothing the robot does.

Unit level: a real brain node (no executor) with its primitive path replaced by a spy, so each site is driven on
its own. ROS level: the shared Harness of test_brain_node_modes, a 3x3 maze whose scan is a handful of steps.
"""
import json
import threading

import pytest
import rclpy
from std_msgs.msg import String

from echomaze_brain.brain_node import EchoMazeBrainNode, _edge_fingerprint
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import Direction, PlannedAction, Pose, Primitive, WallState
from echomaze_brain.core.why_feed import SCHEMA

from test_agent_motion import (  # noqa: F401  (fixtures and helpers)
    AGENT_FWD_CELL, AGENT_TURN_L90, ask, open_grid,
)
from test_brain_node_modes import make  # noqa: F401  (fixture)
from test_scan_ros import _small_maze

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST
LEGACY_KEYS = {"seq", "t_ms", "outcome", "action", "reason", "why", "pose"}    # what WhyFeed.tsx and get_decisions read
LABELS = {"dead_end", "corridor", "corner", "junction3", "junction4", "room", "frontier", "isolated", "unknown"}


class LogSpy:
    """The node's logger, kept in a list (the ROS image replaces the logging class: caplog sees nothing)."""

    def __init__(self):
        self.lines = []

    def info(self, msg, *args, **kwargs):
        self.lines.append(f"INFO {msg}")

    def warn(self, msg, *args, **kwargs):
        self.lines.append(f"WARN {msg}")

    def error(self, msg, *args, **kwargs):
        self.lines.append(f"ERROR {msg}")

    def debug(self, msg, *args, **kwargs):
        pass

    def get_child(self, suffix, *args, **kwargs):
        """rclpy's entities take a child logger of the node's logger: it must exist."""
        return self


class PrimitiveSpy:
    """Stands in for _execute_primitive_detail / _execute_primitive_action: records, moves nothing."""

    def __init__(self, node):
        self.calls, self.node = [], node

    def detail(self, prim, param, **kw):
        self.calls.append((prim, param))
        assert not self.node._lock.locked(), "a primitive ran under the brain lock"
        return True, "", 0

    def action(self, prim, param):
        return self.detail(prim, param)[0]


def _observation(walls, front_state=None, side_mm=None):
    return type("Obs", (), {"walls": walls, "pose": None, "confidence": 1.0, "heading": None, "side_echo": None,
                            "side_states": None, "side_mm": side_mm, "front_state": front_state})()


@pytest.fixture
def brain():
    rclpy.init()
    node = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    for state in ("DISARMED", "ARMED"):
        node._on_robot_state(String(data=state))
    node.log = LogSpy()
    node.get_logger = lambda: node.log
    node.spy = PrimitiveSpy(node)
    node._execute_primitive_detail = node.spy.detail
    node._execute_primitive_action = node.spy.action
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _fresh(brain):
    """The ring and the counters a previous scenario in the same test left behind."""
    brain._decision_log.clear()
    brain._why_feed.clear()
    brain.spy.calls.clear()
    brain.log.lines.clear()


def records(brain, action=None, outcome=None):
    """(action, outcome, entry) of the ring, oldest first."""
    return [(e["action"], e["outcome"], e) for e in brain._decision_log
            if (action is None or e["action"] == action) and (outcome is None or e["outcome"] == outcome)]


def one(brain, action, outcome=None):
    rows = records(brain, action, outcome)
    assert len(rows) == 1, f"expected exactly one {action}/{outcome} record, got {[(a, o) for a, o, _ in records(brain)]}"
    return rows[0][2]


def _nav(brain, pose=(0, 0, N), mode=NavMode.SCAN):
    """A live Navigator on an unscanned 4x4 map, installed as the brain's (the node is 'running')."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (pose[0], pose[1])) if mode == NavMode.SCAN else None
    goals = {"goal_cells": {(3, 3)}} if mode == NavMode.A_TO_B else {}
    nav = Navigator(maze, mode, Pose(*pose), scan=scan, **goals)
    brain.navigator, brain.maze_map, brain._running = nav, maze, True
    return nav


def _nav_state(nav):
    """Everything a record must not touch: pose, trust flags, status, the map, the explorer's evidence."""
    scan = nav.scan
    return (nav.pose.as_tuple(), nav.pose_certain, nav.pose_provisional, nav.status, nav.fault_reason,
            nav.unverified_fwd, _edge_fingerprint(nav.map), nav.scan._blocked_edges if scan else None,
            scan.reason if scan else None)


# ---------------------------------------------------------------- the record itself

def test_every_entry_keeps_the_text_contract_and_carries_a_structured_record(brain):
    nav = _nav(brain)
    brain._record_decision("MOVE", Primitive.FWD_CELL, "nearest unexplored cell 2 cell(s) away", nav.pose,
                           mode="SCAN", decided_by="rule:scan_explorer.nearest_frontier", maze_map=nav.map,
                           pose_certain=True, goal={"r": 3, "c": 0, "reason": "why"})
    entry = brain._decision_log[-1]
    assert LEGACY_KEYS <= set(entry)
    assert entry["pose"] == {"r": 0, "c": 0, "h": 0} and entry["why"].startswith("moving forward")
    evidence = entry["evidence"]
    assert evidence["schema"] == SCHEMA and evidence["seq"] == entry["seq"]
    assert evidence["chosen_action"] == "FWD_CELL" and evidence["mode"] == "SCAN"
    assert evidence["decided_by"] == "rule:scan_explorer.nearest_frontier"
    assert evidence["pose"] == {"r": 0, "c": 0, "h": "NORTH", "certain": True}
    assert set(evidence["map"]["edges"]) == {"N", "E", "S", "W"}           # the four edges around the robot
    assert evidence["map"]["action_edge"] == "UNKNOWN" and evidence["map"]["semantic_part"] == "unknown"
    assert evidence["chosen_goal"] == {"r": 3, "c": 0, "reason": "why"}
    assert "alternatives" not in evidence                                # L3 is NO-GO: nothing else was considered
    assert json.dumps(entry)                                             # JSON types only


def test_sonar_readings_and_pose_trust_are_part_of_the_evidence(brain):
    nav = _nav(brain)
    nav.pose_certain, nav.pose_provisional = False, True
    obs = _observation({"L": True}, front_state=("echo", 412.0), side_mm=(100.0, 98.0))
    brain._why("TRAVEL_CORRECTION", "WITHHELD", "ruler disagrees", nav, obs=obs, belief=(0.71, 0.22))
    evidence = one(brain, "TRAVEL_CORRECTION", "WITHHELD")["evidence"]
    assert evidence["pose"] == {"r": 0, "c": 0, "h": "NORTH", "certain": False, "provisional": True,
                                "p_top": 0.71, "p_second": 0.22}
    assert evidence["acoustic_evidence"] == {"front_mm": 412.0, "left_mm": 100.0, "right_mm": 98.0, "front_state": "echo"}


def test_ring_is_bounded_and_published_as_the_ui_reads_it(brain):
    nav = _nav(brain)
    for i in range(100):
        brain._record_decision("MOVE", Primitive.FWD_CELL, f"step {i}", nav.pose, maze_map=nav.map)
    assert len(brain._decision_log) == 8 and len(brain._why_feed) == 64
    assert [e["seq"] for e in brain._decision_log] == list(range(93, 101))
    assert [e["seq"] for e in brain._why_feed.snapshot()] == list(range(37, 101))
    assert brain._why_feed.at(0, 0)[-1]["seq"] == 100                    # at(r, c) reads the same ring
    brain._publish_telemetry_state()                                     # publishes without raising
    published = json.loads(json.dumps(brain._decision_log))
    assert [e["seq"] for e in published] == list(range(93, 101))


def test_recorders_outside_the_brain_lock_keep_the_sequence_unique(brain):
    """The autonomy thread records between primitives without self._lock."""
    nav = _nav(brain)

    def hammer():
        for _ in range(300):
            brain._record_decision("MOVE", Primitive.FWD_CELL, "x", nav.pose, maze_map=nav.map)

    threads = [threading.Thread(target=hammer) for _ in range(6)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert len(brain._why_feed) == 64
    assert [e["seq"] for e in brain._why_feed.snapshot()] == list(range(1737, 1801))   # none lost, none twice


# ---------------------------------------------------------------- logging can never change what the robot does

def test_recording_executes_no_primitive_and_leaves_the_navigator_alone(brain):
    nav = _nav(brain)
    nav.map.set_wall(0, 0, W, WallState.WALL)
    before = _nav_state(nav)
    brain._why("TRAVEL_CORRECTION", "WITHHELD", "ruler disagrees", nav)
    brain._note_graze("L", 182.0)
    brain._record_step_decision(nav, PlannedAction(Primitive.TURN_R90), _observation({"L": True}),
                                ["edge (0,0,W) := WALL looks=1 certain_looks=1"])
    nav._note_why({"event": "MARKOV_STEP", "step": 2, "of": 6, "action": "TURN_R90", "count": 1,
                   "best": (1, 0, "N"), "belief": (0.6, 0.3), "ratio": 2.0})
    brain._record_markov_events(nav)
    assert brain.spy.calls == [] and _nav_state(nav) == before
    assert nav.why_events == []
    assert [a for a, o, e in records(brain)] == ["TRAVEL_CORRECTION", "SIDE_GRAZE_GATE", "TURN_R90", "TURN_R90"]


def test_an_ill_feed_degrades_to_text_only_and_never_stops_the_loop(brain):
    nav = _nav(brain)

    def boom(*args, **kwargs):
        raise RuntimeError("boom")

    brain._why_feed.record = boom
    brain._parts_locked = boom
    brain._mark_travel_unanchored(nav, "front-range correction withheld (unknown)")
    brain._mark_travel_unanchored(nav, "again")
    assert nav.pose_provisional is True and nav.pose_certain is False    # the decision itself was taken
    assert [o for a, o, e in records(brain, "TRAVEL_CORRECTION")] == ["WITHHELD", "WITHHELD"]
    assert all("evidence" not in e for a, o, e in records(brain))
    warned = [line for line in brain.log.lines if "why-feed" in line]
    assert len(warned) == 1 and "RuntimeError" in warned[0]              # one warning per error type


@pytest.mark.parametrize("pre,post,action,outcome,provisional,pose_r", [
    ([61.0] * 3, [61.0] * 3, "TRAVEL_REVERT", "DID_NOT_ADVANCE", False, 0),     # a wall right there: no advance
    ([426.0] * 3, [226.0] * 3, "TRAVEL_CORRECTION", "WITHHELD", True, 1),       # the ruler disagrees, no wall corroborates
    ([426.0] * 3, [None] * 3, "TRAVEL_UNVERIFIED", "COUNTED", False, 1),        # Task 8: a silent ruler is counted, not provisional
    ([900.0] * 3, [880.0] * 3, "TRAVEL_UNVERIFIED", "ACCEPTED_FAR_ECHO", False, 1),
])
def test_each_travel_verdict_leaves_one_record_and_decides_the_same_with_or_without_the_feed(
        brain, monkeypatch, pre, post, action, outcome, provisional, pose_r):
    """One record per verdict, and identity: the same readings give the same navigator state whether or not a
    record is written."""
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: list(post))
    real = brain._record_decision

    def once(write_records):
        brain._record_decision = real if write_records else (lambda *a, **k: None)
        brain._scan_k0_stalls.clear()
        brain.spy.calls.clear()
        nav = _nav(brain)
        nav.tracker.set_pose(Pose(1, 0, N))
        brain._verify_after_fwd(nav, pre, 1)
        return _nav_state(nav), list(brain.spy.calls)

    with_feed, spy_with_feed = once(True)
    without_feed, spy_without = once(False)
    brain._record_decision = real
    assert (with_feed, spy_with_feed) == (without_feed, spy_without)

    _fresh(brain)
    nav = _nav(brain)
    nav.tracker.set_pose(Pose(1, 0, N))
    brain._verify_after_fwd(nav, pre, 1)
    entry = one(brain, action, outcome)
    assert nav.pose_provisional is provisional and nav.pose.r == pose_r
    assert entry["pose"]["r"] == pose_r and entry["evidence"]["decided_by"] == "rule:travel_ruler"
    assert entry["evidence"]["pose"]["provisional"] is provisional
    if outcome == "COUNTED":
        assert "counts as the firmware reported it" in entry["why"] and "not provisional" in entry["why"]
    if outcome == "DID_NOT_ADVANCE" and nav.map.get_wall_state(0, 0, N) == WallState.WALL:
        assert "the edge is now a WALL on the map" in entry["why"]


def test_the_recentre_decides_the_same_with_or_without_the_feed(brain, monkeypatch):
    monkeypatch.setattr(brain, "_wait_fresh_front_sample", lambda t: True)
    monkeypatch.setattr(brain, "_recent_side_mm", lambda rel, **k: None)
    real = brain._record_decision

    def once(write_records, front_mm):
        brain._record_decision = real if write_records else (lambda *a, **k: None)
        brain._recentre_attempts.clear()
        brain._clamp_counts.clear()
        brain.spy.calls.clear()
        nav = _nav(brain)
        answer = brain._request_fore_aft_recentre(nav, front_mm)
        return answer, _nav_state(nav), list(brain.spy.calls)

    for front_mm in (250.0, 90.0):                                       # a clamp, and a re-centre that runs
        assert once(True, front_mm) == once(False, front_mm)
    brain._record_decision = real


# ---------------------------------------------------------------- one record per decision type

def test_a_scan_look_records_the_rule_the_edges_and_the_sonar(brain):
    nav = _nav(brain)
    nav.map.set_wall(0, 0, W, WallState.WALL)
    nav.map.set_wall(0, 0, N, WallState.WALL)
    nav.last_scan_decision = type("Decision", (), {"outcome": "MOVE", "reason": "look east"})()
    brain._record_step_decision(nav, PlannedAction(Primitive.TURN_R90), _observation({"L": True}, side_mm=(None, 101.0)),
                                ["edge (0,0,W) := WALL looks=1 certain_looks=1"])
    entry = one(brain, "TURN_R90")
    assert entry["outcome"] == "MOVE" and "look east" in entry["why"]
    assert "look set edge (0,0,W) := WALL" in entry["why"]                # the look's result is the decision's evidence
    evidence = entry["evidence"]
    assert evidence["decided_by"] == "rule:scan_explorer.look_tour"       # a turn toward an UNKNOWN edge is a look
    assert evidence["map"]["action_edge"] == "UNKNOWN" and evidence["map"]["semantic_part"] == "frontier"  # the edge about to be looked at
    assert evidence["acoustic_evidence"] == {"right_mm": 101.0} and evidence["pose"]["certain"] is True
    assert entry["progress"] == {"coverage_pct": 0.0, "frontier_count": 1}


def test_a_scan_travel_step_records_the_nearest_frontier_and_the_cell_type(brain):
    nav = _nav(brain)
    for d, state in ((N, WallState.OPEN), (E, WallState.WALL), (S, WallState.WALL), (W, WallState.WALL)):
        nav.map.set_wall(0, 0, d, state)                                  # (0,0): a dead end, open to the north
    nav.last_scan_decision = type("Decision", (), {"outcome": "MOVE", "reason": ""})()
    brain._record_step_decision(nav, PlannedAction(Primitive.FWD_CELL), None, [])
    entry = one(brain, "FWD_CELL")
    assert entry["evidence"]["decided_by"] == "rule:scan_explorer.nearest_frontier"
    assert "nearest unexplored cell 1 cell(s) away" in entry["why"]
    assert entry["evidence"]["map"]["edges"] == {"N": "OPEN", "E": "WALL", "S": "WALL", "W": "WALL"}
    assert entry["evidence"]["map"]["action_edge"] == "OPEN" and entry["evidence"]["map"]["semantic_part"] == "dead_end"
    nav.last_scan_decision = type("Decision", (), {"outcome": "COMPLETE", "reason": ""})()
    brain._record_step_decision(nav, PlannedAction(Primitive.HALT), None, [])
    assert one(brain, "HALT", "COMPLETE")["evidence"]["decided_by"] == "rule:scan_explorer.completion_gate"


def test_a_travel_step_of_the_other_modes_records_the_goal_and_the_rule(brain):
    nav = _nav(brain, mode=NavMode.A_TO_B)
    for r in range(3):                                                    # column 0 open end to end
        nav.map.set_wall(r, 0, N, WallState.OPEN)
    brain._record_step_decision(nav, PlannedAction(Primitive.FWD_CELL), None, [])
    entry = one(brain, "FWD_CELL")
    assert entry["outcome"] == "MOVE" and entry["evidence"]["mode"] == "A_TO_B"
    assert entry["evidence"]["decided_by"] == "rule:navigator.flood_fill_gradient"
    assert entry["evidence"]["chosen_goal"]["r"] == 3 and "target cell, 6 cell(s) away" in entry["evidence"]["chosen_goal"]["reason"]
    nav.replans += 1
    brain._record_step_decision(nav, PlannedAction(Primitive.FWD_CELL), None, [])
    assert "replanned: the next cell changed after new walls" in records(brain, "FWD_CELL")[-1][2]["why"]
    nav.pose_provisional = True
    brain._record_step_decision(nav, PlannedAction(Primitive.FWD_CELL), None, [])
    assert records(brain, "FWD_CELL")[-1][2]["evidence"]["decided_by"] == "rule:navigator.provisional_step"


def test_markov_recovery_events_become_records_with_the_belief_masses(brain):
    nav = _nav(brain)
    nav._note_why({"event": "MARKOV_STEP", "step": 1, "of": 6, "action": "TURN_R90", "count": 1,
                   "best": (1, 0, "N"), "belief": (0.62, 0.31), "ratio": 2.0})
    nav._note_why({"event": "MARKOV_RESOLVED", "steps": 2, "from": (0, 0, "N"), "to": (1, 0, "E"),
                   "belief": (0.83, 0.09), "ratio": 9.2, "demoted_edges": 3, "demotions": 1})
    nav._note_why({"event": "MARKOV_GAVE_UP", "outcome": "CONTINUE_PROVISIONAL", "steps": 6, "of": 6,
                   "belief": (0.55, 0.40), "ratio": 1.4, "best": (0, 0, "N"), "belief_is_best": True,
                   "contradicted": False})
    brain._record_markov_events(nav)
    assert nav.why_events == []
    step = one(brain, "TURN_R90", "DISAMBIGUATE")
    assert step["evidence"]["decided_by"] == "rule:markov_disambiguation" and step["evidence"]["confidence"] == 0.62
    assert step["evidence"]["pose"]["p_top"] == 0.62 and step["evidence"]["pose"]["p_second"] == 0.31
    assert step["evidence"]["chosen_goal"] == {"r": 1, "c": 0, "reason": "best cell hypothesis"}
    resolved = one(brain, "MARKOV_RESOLVED", "POSE_CORRECTED")
    assert "3 edge(s) demoted" in resolved["why"] and resolved["evidence"]["decided_by"] == "rule:markov_grid_resolver"
    gave_up = one(brain, "MARKOV_GAVE_UP", "CONTINUE_PROVISIONAL")
    assert "nothing contradicts it" in gave_up["why"] and "continuing provisional" in gave_up["why"]
    for _ in range(100):                                                  # the outbox is bounded when nobody drains it
        nav._note_why({"event": "MARKOV_STEP"})
    assert len(nav.why_events) == 64


def test_a_corrected_travel_and_a_front_check_contradiction_are_recorded(brain, monkeypatch):
    nav = _nav(brain)
    nav.map.set_wall(0, 0, N, WallState.OPEN)
    nav.map.set_wall(1, 0, N, WallState.WALL)
    nav.tracker.set_pose(Pose(1, 0, N))
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: [426.0] * 3)   # the ruler says: still at (0,0)
    assert brain._verify_after_fwd(nav, [426.0] * 3, 1) is True
    entry = one(brain, "TRAVEL_CORRECTION", "CORRECTED")
    assert "BELIEF CORRECTED" in entry["why"] and "covered 0 cell(s), not 1" in entry["why"]
    assert nav.pose.as_tuple() == (0, 0, N) and entry["pose"] == {"r": 0, "c": 0, "h": 0}
    assert brain.spy.calls == [(Primitive.HALT, 0)]                          # STOP, then measured again

    _fresh(brain)
    brain.travel_check_enabled = False
    nav = _nav(brain)
    nav.map.set_wall(0, 0, N, WallState.WALL)                               # the map says: a wall right ahead
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: [900.0] * 3)     # the sonar says: 900 mm
    assert brain._verify_after_fwd(nav, [61.0] * 3, 1) is True
    entry = one(brain, "FRONT_CHECK", "PROVISIONAL")
    assert nav.pose_provisional is True and brain.front_check_failures == 1
    assert "Markov recovery decides" in entry["why"] and brain.spy.calls == [(Primitive.HALT, 0)]


def test_a_front_check_fault_ends_the_run_with_its_measurements(brain, monkeypatch):
    brain.travel_check_enabled = False
    nav = _nav(brain, mode=NavMode.ESCAPE)
    nav.map.set_wall(0, 0, N, WallState.WALL)
    monkeypatch.setattr(brain, "_post_fwd_samples", lambda: [900.0] * 3)
    assert brain._verify_after_fwd(nav, [61.0] * 3, 1) is False
    assert nav.status == NavStatus.FAULT and brain.stage == "FAULT" and brain._running is False
    entry = one(brain, "FRONT_CHECK", "FAULT")
    assert entry["pose"] == {"r": 0, "c": 0, "h": 0}
    ended = one(brain, "RUN_ENDED", "FAULT")
    assert ended["evidence"]["decided_by"] == "rule:fail_safe" and ended["pose"] == {"r": 0, "c": 0, "h": 0}
    assert "front range inconsistent after FWD" in ended["why"] and "900" in ended["why"]


def test_a_recentre_clamp_and_an_executed_recentre_are_recorded(brain, monkeypatch):
    monkeypatch.setattr(brain, "_wait_fresh_front_sample", lambda t: True)
    monkeypatch.setattr(brain, "_recent_side_mm", lambda rel, **k: None)
    nav = _nav(brain)
    assert brain._request_fore_aft_recentre(nav, 250.0, why="FWD refused") is False   # 250 mm folds to +160 mm
    clamp = one(brain, "RECENTER_CLAMP", "PROVISIONAL")
    assert nav.pose_provisional is True and brain.spy.calls == []
    assert clamp["why"].startswith("recenter clamp; FWD refused: front echo 250 mm")
    assert "beyond the 60 mm bound" in clamp["why"] and clamp["evidence"]["acoustic_evidence"]["front_mm"] == 250.0
    nav.pose_provisional = False
    assert brain._request_fore_aft_recentre(nav, 90.0) is True                        # -45 mm: inside the bound
    done = one(brain, "FORE_AFT_RECENTER", "DONE")
    assert brain.spy.calls == [(Primitive.RECENTRE, 0)] and "re-centre 1/3 completed" in done["why"]


def test_a_refused_forward_that_demotes_an_edge_is_recorded(brain):
    nav = _nav(brain)
    nav.map.set_wall(0, 0, N, WallState.OPEN)
    assert brain._scan_fwd_contradicts_map(nav, [61.0] * 3) is True
    entry = one(brain, "FWD_REFUSED", "EDGE_DEMOTED")
    assert nav.map.get_wall_state(0, 0, N) == WallState.UNKNOWN        # the decision itself: trust in the edge dropped
    assert "mapped OPEN" in entry["why"] and brain.spy.calls == []


def test_the_edges_the_map_stops_trusting_are_recorded(brain):
    nav = _nav(brain)
    brain._note_scan_k0_stall(nav, Pose(0, 0, N), 61.0, 61.0)
    brain._note_scan_k0_stall(nav, Pose(0, 0, N), 61.0, 61.0)          # the default limit is 2
    entry = one(brain, "EDGE_BLOCKED", "FWD_STALLED")
    assert (0, 0, N) in nav.scan._blocked_edges and "not a written wall" in entry["why"]
    line = "edge (0,0,E) demoted to UNKNOWN by the completion gate"
    brain._record_edge_trust(nav, ["edge (0,0,S) := WALL looks=2 certain_looks=2", line])
    gate = one(brain, "EDGE_DEMOTED", "COMPLETION_GATE")
    assert line in gate["why"] and gate["evidence"]["decided_by"] == "rule:completion_gate"
    assert len(records(brain)) == 2                                   # the WALL the look set normally is not a record


def test_a_lateral_recentre_is_recorded_with_its_offset(brain, monkeypatch):
    nav = _nav(brain)
    monkeypatch.setattr(brain, "_wait_fresh_front_sample", lambda t: True)
    monkeypatch.setattr(brain, "_recent_front_mm", lambda **k: 45.0)
    monkeypatch.setattr(brain, "_recent_side_mm", lambda rel, **k: {"L": 150.0, "R": 50.0}[rel])   # 50 mm right of centre
    monkeypatch.setattr(brain, "_side_check_now", lambda nav: True)
    nav.map.set_wall(0, 0, W, WallState.WALL)                         # walls on both sides: an offset can be measured
    nav.map.set_wall(0, 0, E, WallState.WALL)
    assert brain._try_lateral_recentre(nav) is True
    entry = one(brain, "LATERAL_RECENTER", "DONE")
    assert "lateral offset +50 mm toward L (L=150.0 mm, R=50.0 mm)" in entry["why"]   # toward the wider side
    assert [p for p, _ in brain.spy.calls] == [Primitive.TURN_L90, Primitive.RECENTRE, Primitive.TURN_R90]


def test_run_end_records_why_for_every_outcome_once(brain):
    nav = _nav(brain)
    nav.status = NavStatus.SCAN_COMPLETE
    brain._finish_navigation(nav)
    brain._finish_navigation(nav)                                    # twice: still one record
    entry = one(brain, "RUN_ENDED", "SCAN_COMPLETE")
    assert "scan complete" in entry["why"] and "coverage 0.0%" in entry["why"] and entry["progress"]["coverage_pct"] == 0.0
    assert entry["evidence"]["decided_by"] == "rule:scan_explorer.completion_gate"
    _fresh(brain)
    nav = _nav(brain, mode=NavMode.ESCAPE)
    nav.status, nav._conf_ok, nav._conf_bad, nav._conf_tries = NavStatus.ESCAPED, 2, 0, 3
    brain._finish_navigation(nav)
    assert "2 confirming look(s), 0 contradicting, 3 in total" in one(brain, "RUN_ENDED", "ESCAPED")["why"]
    assert one(brain, "RUN_ENDED")["evidence"]["decided_by"] == "rule:escape.confirm_exit"


def test_the_graze_gate_is_recorded_once_per_cell_and_side(brain):
    brain._note_graze("L", 182.0)
    brain._note_graze("L", 190.0)
    brain._note_graze("R", 175.0)
    rows = records(brain, "SIDE_GRAZE_GATE")
    assert len(rows) == 2 and "corner-post graze" in rows[0][2]["why"]


# ---------------------------------------------------------------- what /maze/state carries

def test_maze_parts_follow_the_map_and_the_pose_trust(brain):
    nav = _nav(brain)
    for d, state in ((N, WallState.OPEN), (E, WallState.WALL), (S, WallState.WALL), (W, WallState.WALL)):
        nav.map.set_wall(0, 0, d, state)
    nav.map.set_wall(1, 0, E, WallState.WALL)
    first = brain._parts_locked()[1]
    assert first["available"] and first["part"] == "dead_end" and first["pose"]["known"] is True
    # an edge belongs to both of its cells: the east walls make (0,1) and (1,1) known too
    assert first["summary"]["known_cells"] == 4 and first["summary"]["reachable_cells"] == 2 and first["frontier_total"] == 1
    assert brain._parts_cache is not None and brain._parts_locked()[1] is first       # cached: nothing changed
    nav.pose_provisional = True
    untrusted = brain._parts_locked()[1]
    assert untrusted["part"] == "unknown" and untrusted["pose"]["known"] is False
    assert untrusted["summary"]["reachable_cells"] is None                 # reachability is never guessed
    brain._publish_telemetry_state()
    nav.pose_provisional = False
    nav.map.set_wall(0, 0, W, WallState.OPEN)                               # an edge changed: recomputed
    relabelled = brain._parts_locked()[1]
    assert relabelled is not untrusted and relabelled["part"] == "corner"   # open north and west, walls east and south


def test_maze_parts_survive_a_broken_module_without_killing_telemetry(brain, monkeypatch):
    nav = _nav(brain)

    def broken(*a, **k):
        raise ValueError("odd map")

    monkeypatch.setattr(brain, "_parts_locked", broken)
    brain._publish_telemetry_state()                                         # must not raise
    assert any("maze_parts" in line for line in brain.log.lines)


# ---------------------------------------------------------------- over ROS

def test_a_scan_leaves_its_decisions_and_maze_parts_on_maze_state(make):
    h = make(_small_maze(), 3, 3)
    assert h.call("SCAN").success
    state = h.wait_stage({"SCAN_COMPLETE", "SCAN_INCOMPLETE", "FAULT"}, timeout=40)
    assert state["stage"] == "SCAN_COMPLETE", state
    seen = {}
    for st in h.states:                                               # the ring is 8 deep: collect over time
        for d in st["decisions"]:
            seen[d["seq"]] = d
    decisions = [seen[k] for k in sorted(seen)]
    assert decisions[0]["action"] == "AUTONOMY" and decisions[0]["outcome"] == "STARTED"
    assert decisions[-1]["action"] == "RUN_ENDED" and decisions[-1]["outcome"] == "SCAN_COMPLETE"
    assert "coverage 100.0%" in decisions[-1]["why"]
    steps = [d for d in decisions if d["evidence"]["decided_by"].startswith("rule:scan_explorer.")
             and d["action"] != "RUN_ENDED"]                              # the end record names the gate too
    assert len(steps) >= 4, [(d["action"], d["why"]) for d in decisions]
    assert {"FWD_CELL", "HALT"} <= {d["action"] for d in steps} <= {"TURN_L90", "TURN_R90", "TURN_180", "FWD_CELL", "HALT"}
    assert all(LEGACY_KEYS <= set(d) and d["evidence"]["schema"] == SCHEMA and d["evidence"]["seq"] == d["seq"]
               for d in decisions)
    assert all(d["evidence"]["map"]["semantic_part"] in LABELS for d in steps)
    assert {d["evidence"]["decided_by"] for d in steps} == {"rule:scan_explorer.look_tour",
                                                            "rule:scan_explorer.nearest_frontier",
                                                            "rule:scan_explorer.completion_gate"}   # the last step
    assert steps[-1]["outcome"] == "COMPLETE"
    assert state["last_decision"] == state["decisions"][-1] and len(state["decisions"]) <= 8
    parts = state["maze_parts"]
    assert parts["available"] is True and parts["part"] == "dead_end"     # (1,0): three walls, open to the south
    assert parts["summary"]["cells"] == 9 and parts["summary"]["reachable_cells"] == 2
    assert parts["frontier_total"] == 0 and parts["exit_candidates"] == []
    assert "ml_completion_shadow" not in state                            # the completion shadow is off by default


def test_refused_autonomy_and_a_refused_manual_switch_are_recorded(make):
    h = make(_small_maze(), 3, 3, initial_states=("DISARMED",))         # not ARMED
    refused = h.call("SCAN")
    assert refused.success is False
    entry = h.brain._decision_log[-1]
    assert (entry["action"], entry["outcome"]) == ("AUTONOMY", "REFUSED") and "ARM the robot" in entry["why"]
    assert entry["evidence"]["decided_by"] == "rule:autonomy_start"
    h.brain._on_robot_state(String(data="ARMED"))
    assert h.call("SCAN").success
    before_manual = len(h.brain._decision_log)
    assert h.call("MANUAL").success is False                             # a scan is running: manual is refused
    manual_entries = [e for e in list(h.brain._decision_log)[before_manual:] if e["action"] == "AUTONOMY"]
    assert manual_entries and manual_entries[-1]["outcome"] == "REFUSED"
    assert "stop scanning" in manual_entries[-1]["why"].lower()
    h.call("SCAN_STOP")
    h.wait_stage({"SCAN_PAUSED", "FAULT", "SCAN_COMPLETE"}, timeout=10)


def test_agent_refusals_and_moves_are_recorded(make):
    h = make(open_grid(4, 4), 4, 4)
    assert ask(h, AGENT_FWD_CELL, 4).success is False
    refused = h.brain._decision_log[-1]
    assert (refused["action"], refused["outcome"]) == ("FWD_CELL", "REFUSED") and "1 to 3 cells" in refused["why"]
    assert refused["evidence"]["decided_by"] == "rule:agent_motion_guard" and refused["pose"] == {"r": 0, "c": 0, "h": 0}
    assert ask(h, AGENT_FWD_CELL, 1).success is True
    done = h.brain._decision_log[-1]
    assert (done["action"], done["outcome"]) == ("FWD_CELL", "DONE") and done["pose"] == {"r": 1, "c": 0, "h": 0}
    assert done["evidence"]["pose"]["certain"] is True
    assert done["evidence"]["map"]["action_edge"] == "UNKNOWN"           # nothing scanned yet: the edge ahead is unknown
    assert ask(h, AGENT_TURN_L90).success is True
    turned = h.brain._decision_log[-1]
    assert (turned["action"], turned["outcome"]) == ("TURN_L90", "DONE") and "N -> W" in turned["why"]
