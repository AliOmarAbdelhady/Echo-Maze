"""L4 Why-feed (core/why_feed.py): the structured record behind a decision and its bounded ring.

The module is logging only. These tests pin three properties the brain relies on: it can
never change what the robot does, recording never throws at the control loop, and a value
that is missing or not a finite probability is stored as None (unknown stays unknown).
"""

import ast
import inspect
import json
import math
import sys
import threading

import pytest

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.maze_parts import PART_JUNCTION3, label_parts
from echomaze_brain.core.types import Direction, PlannedAction, Pose, Primitive, WallState
from echomaze_brain.core.why_feed import (
    SCHEMA,
    AcousticEvidence,
    Alternative,
    MapEvidence,
    PoseEvidence,
    WhyFeed,
    WhyRecord,
    acoustic_evidence,
    action_direction,
    action_name,
    alternative,
    alternatives_from_frontiers,
    goal_dict,
    map_evidence,
    pose_evidence,
    semantic_part_of,
)

POSE = Pose(2, 1, Direction.SOUTH)


def make_map():
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(2, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.NORTH, WallState.WALL, confidence=0.75)
    return maze


def look(front=463.0, left=450.0, right=110.0, state="echo"):
    class Obs:              # the fields of a CellObservation the why-feed reads
        front_state = (state, front) if state == "echo" else (state, None)
        side_mm = (left, right)
    return Obs()


def edges_of(maze):
    return {(r, c, d): maze.get_wall(r, c, d) for r in range(maze.height)
            for c in range(maze.width) for d in Direction}


# --- the record ---------------------------------------------------------------------------
def test_record_has_the_design_doc_fields_and_round_trips_through_json():
    feed = WhyFeed()
    record = feed.record(
        PlannedAction(Primitive.TURN_R90), outcome="MOVE", mode="SCAN", step=42,
        goal={"r": 1, "c": 1, "reason": "explore_south_frontier"},
        decided_by="rule:nearest_frontier", confidence=0.9,
        pose=POSE, pose_certain=True, pose_provisional=False,
        map_evidence=map_evidence(make_map(), POSE, Primitive.TURN_R90, "T_JUNCTION"),
        acoustic=acoustic_evidence(look(), {"WALL": 0.001, "OPEN": 0.997, "GRAZE": 0.002}, "corner graze"),
        alternatives=alternatives_from_frontiers(
            [((1, 1), 1, 0.88, 4.0), ((3, 1), 3, 0.42, 1.0)], selected_target=(1, 1)),
        rationale="Chose the south branch because it is an unvisited subtree.")
    out = record.to_dict()
    assert out["schema"] == SCHEMA and out["seq"] == 1 and out["step"] == 42
    assert isinstance(out["timestamp"], float) and out["timestamp"] > 1.6e9
    assert out["chosen_action"] == "TURN_R90" and out["outcome"] == "MOVE" and out["mode"] == "SCAN"
    assert out["decided_by"] == "rule:nearest_frontier" and out["confidence"] == 0.9
    assert out["chosen_goal"] == {"r": 1, "c": 1, "reason": "explore_south_frontier"}
    assert out["pose"] == {"r": 2, "c": 1, "h": "SOUTH", "certain": True, "provisional": False}
    assert out["map"] == {
        "edges": {"N": "WALL", "E": "OPEN", "S": "UNKNOWN", "W": "UNKNOWN"},
        "confidence": {"N": 0.75, "E": 1.0, "S": 0.0, "W": 0.0},
        "action_edge": "UNKNOWN", "semantic_part": "T_JUNCTION"}
    assert out["acoustic_evidence"] == {
        "front_mm": 463.0, "left_mm": 450.0, "right_mm": 110.0, "front_state": "echo",
        "p_wall": 0.001, "p_open": 0.997, "p_graze": 0.002, "interpretation": "corner graze"}
    assert out["alternatives"] == [
        {"action": "go to (1,1)", "selected": True, "score": 0.88, "target": [1, 1], "dist": 1, "subtree_cells": 4.0},
        {"action": "go to (3,1)", "selected": False, "score": 0.42, "target": [3, 1], "dist": 3, "subtree_cells": 1.0}]
    assert json.loads(record.to_json()) == out == feed.snapshot()[0] == feed.last()
    assert record.to_json() == json.dumps(out)
    assert record.summary() == (
        "[SCAN] TURN_R90 at (2,1,SOUTH); that edge is unknown on the map; front echo 463 mm; "
        "decided by rule:nearest_frontier; confidence 0.90; Chose the south branch because it is "
        "an unvisited subtree.; instead of go to (3,1)")
    assert record.selected_alternative().target == (1, 1)


def test_empty_evidence_is_left_out_rather_than_filled_in():
    record = WhyRecord(seq=1, timestamp=1.0, decision="HALT").to_dict()
    assert record == {"schema": SCHEMA, "seq": 1, "timestamp": 1.0, "chosen_action": "HALT"}
    nothing = WhyFeed(capacity=1).record(Primitive.HALT).to_dict()
    assert set(nothing) == {"schema", "seq", "timestamp", "chosen_action"}
    assert WhyFeed().record(Primitive.HALT).summary() == "HALT"


@pytest.mark.parametrize("value, expected", [
    (0.5, 0.5), (1, 1.0), (0, 0.0), (0.997, 0.997),
    (float("nan"), None), (float("inf"), None), (-0.1, None), (1.2, None), ("high", None), (True, None),
])
def test_confidence_must_be_a_finite_probability(value, expected):
    assert WhyFeed().record(Primitive.HALT, confidence=value).to_dict().get("confidence") == expected


# --- the ring -------------------------------------------------------------------------------
def test_ring_keeps_only_the_newest_records_and_numbers_them():
    clock = iter(range(1000, 1100)).__next__
    feed = WhyFeed(capacity=5, clock=clock)
    for index in range(12):
        feed.record(Primitive.FWD_CELL, step=index)
    assert len(feed) == 5 and feed.capacity == 5
    entries = feed.snapshot()
    assert [entry["step"] for entry in entries] == [7, 8, 9, 10, 11]          # oldest first
    assert [entry["seq"] for entry in entries] == [8, 9, 10, 11, 12]
    assert [entry["timestamp"] for entry in entries] == [1007, 1008, 1009, 1010, 1011]
    assert feed.last()["step"] == 11
    assert [entry["seq"] for entry in feed.snapshot(2)] == [11, 12]
    feed.clear()
    assert len(feed) == 0 and feed.last() is None and feed.snapshot() == []
    assert feed.record(Primitive.HALT).seq == 13                             # the counter never restarts


def test_snapshot_and_returned_record_are_detached_from_the_ring():
    feed = WhyFeed()
    record = feed.record(Primitive.HALT, rationale="kept", alternatives=[alternative("TURN_L90")])
    record.rationale = "rewritten"
    record.alternatives[0].action = "rewritten"
    snapshot = feed.snapshot()
    snapshot[0]["chosen_action"] = "rewritten"
    snapshot[0]["pose"] = {"r": 99}
    feed.last()["chosen_action"] = "rewritten"
    feed.at(0, 0)
    assert feed.last() == {"schema": SCHEMA, "seq": 1, "timestamp": feed.last()["timestamp"],
                           "chosen_action": "HALT", "rationale": "kept",
                           "alternatives": [{"action": "TURN_L90", "selected": False}]}
    assert json.loads(feed.to_json()) == feed.snapshot()
    lines = feed.to_jsonl().splitlines()
    assert len(lines) == 1 and json.loads(lines[0]) == feed.snapshot()[0]


def test_capacity_must_be_positive():
    with pytest.raises(ValueError):
        WhyFeed(capacity=0)
    assert WhyFeed(capacity=1).capacity == 1


def test_at_filters_by_the_cell_the_decision_was_made_in():
    feed = WhyFeed()
    feed.record(Primitive.FWD_CELL, pose=(0, 0))
    feed.record(Primitive.TURN_L90, pose=Pose(1, 0, Direction.NORTH))
    feed.record(Primitive.FWD_CELL, pose=Pose(1, 0, Direction.WEST))
    feed.record(Primitive.HALT)
    assert [entry["chosen_action"] for entry in feed.at(1, 0)] == ["TURN_L90", "FWD_CELL"]
    assert feed.at(0, 0) and feed.at(9, 9) == [] and feed.at(1, 0, 1) == []


def test_concurrent_writers_keep_the_ring_consistent():
    feed = WhyFeed(capacity=50)

    def hammer(worker):
        for index in range(300):
            feed.record(Primitive.FWD_CELL, step=worker * 1000 + index)

    threads = [threading.Thread(target=hammer, args=(worker,)) for worker in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    entries = feed.snapshot()
    assert len(feed) == 50
    seqs = [entry["seq"] for entry in entries]
    assert seqs == sorted(seqs) and len(set(seqs)) == 50
    assert len({entry["step"] for entry in entries}) == 50
    assert seqs[-1] == 8 * 300


# --- logging only: it can neither move the robot nor break the loop -------------------------
def test_recording_reads_the_map_and_pose_without_touching_them():
    maze = make_map()
    before = edges_of(maze)
    pose = Pose(2, 1, Direction.SOUTH)
    feed = WhyFeed()
    feed.record(Primitive.FWD_CELL, pose=pose, map_evidence=map_evidence(maze, pose, Primitive.FWD_CELL),
                acoustic=acoustic_evidence(look()), goal=pose,
                alternatives=[alternative("TURN_L90", target=(1, 1))])
    assert edges_of(maze) == before
    assert (pose.r, pose.c, pose.heading) == (2, 1, Direction.SOUTH)
    assert pose.heading == Direction.SOUTH


@pytest.mark.parametrize("odd", [
    {"pose": object()}, {"pose": (2,)}, {"pose": {"row": "x", "col": None}}, {"pose": 7},
    {"belief": (float("nan"), "x")}, {"goal": {"r": None}}, {"goal": (1, "a", 3, 4)}, {"goal": "exit"},
    {"step": "many"}, {"step": True}, {"alternatives": [alternative("TURN_L90"), 42, None, "FWD_CELL"]},
    {"acoustic": look(state="blind")}, {"acoustic": None}, {"map_evidence": (make_map(), POSE)},
    {"confidence": object()}, {"decided_by": None}, {"outcome": None}, {"mode": None},
])
def test_record_never_raises_on_odd_input(odd):
    feed = WhyFeed()
    record = feed.record(Primitive.HALT, **odd)
    assert feed.last()["chosen_action"] == "HALT"
    assert len(feed) == 1 and json.loads(feed.to_json())
    assert record.seq == 1


def test_unreadable_evidence_is_reported_in_the_record_not_thrown():
    class Poison:
        @property
        def r(self):
            raise RuntimeError("boom")

    feed = WhyFeed()
    record = feed.record(Primitive.HALT, pose=Poison(), rationale="stop here")
    assert record.pose is None and record.rationale == "stop here | pose_evidence unreadable (RuntimeError)"
    assert "unreadable" in feed.last()["rationale"]


def test_module_is_logging_only():
    module = sys.modules["echomaze_brain.core.why_feed"]
    tree = ast.parse(inspect.getsource(module))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported |= {alias.name.split(".")[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom):
            imported.add("echomaze_brain" if node.level else (node.module or "").split(".")[0])
    # No planner, no ROS, no file or socket I/O: the only core modules read are the map and the types.
    assert imported == {"__future__", "copy", "json", "math", "threading", "time", "dataclasses", "typing",
                        "echomaze_brain"}
    assert [node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom) and node.level] == [
        "maze_map", "types"]
    source = inspect.getsource(module)
    for forbidden in ("rclpy", "navigator", "brain_node", "scan_explorer", "markov_localizer", "open(",
                      "E-STOP", "ESTOP", "DISARM", "cmd_vel"):
        assert forbidden not in source.replace("(E-STOP / STOP / DISARM)", "")


# --- evidence builders ------------------------------------------------------------------------
def test_action_direction_for_every_action_kind():
    facing = Direction.SOUTH
    assert action_direction(PlannedAction(Primitive.FWD_CELL), facing) == Direction.SOUTH
    assert action_direction(PlannedAction(Primitive.FWD_CELL, 2), facing) == Direction.SOUTH
    assert action_direction(Primitive.TURN_R90, facing) == Direction.WEST
    assert action_direction(Primitive.TURN_L90, facing) == Direction.EAST
    assert action_direction(Primitive.TURN_180, facing) == Direction.NORTH
    assert action_direction(Primitive.HALT, facing) == Direction.SOUTH
    assert action_direction("REOBSERVE", facing) == Direction.SOUTH
    assert action_direction("FWD_CELL(3)", facing) == Direction.SOUTH
    assert action_direction("F", facing) == Direction.SOUTH and action_direction("B", facing) == Direction.NORTH
    assert action_direction(Direction.EAST, None) == Direction.EAST
    assert action_direction("w", None) == Direction.WEST
    assert action_direction("NORTH", facing) == Direction.NORTH
    assert action_direction("sideways", facing) is None
    assert action_direction(None, facing) is None
    assert action_direction(Primitive.TURN_L90, None) is None


def test_action_name():
    assert action_name(PlannedAction(Primitive.FWD_CELL, 2)) == "FWD_CELL(2)"
    assert action_name(PlannedAction(Primitive.FWD_CELL)) == "FWD_CELL"
    assert action_name(Primitive.TURN_180) == "TURN_180"
    assert action_name(" REOBSERVE ") == "REOBSERVE"
    assert action_name(None) == ""
    assert action_name(42) == "42"


def test_map_evidence_reads_the_cell_the_action_is_about():
    maze = make_map()
    forward = map_evidence(maze, POSE, Primitive.FWD_CELL)
    assert forward.action_edge == "UNKNOWN"                        # south of (2,1) is unobserved
    assert map_evidence(maze, POSE, Primitive.TURN_R90).action_edge == "UNKNOWN"      # will face west
    assert map_evidence(maze, POSE, Primitive.TURN_L90).action_edge == "OPEN"         # will face east
    assert map_evidence(maze, POSE, Primitive.TURN_180).action_edge == "WALL"         # will face north
    assert map_evidence(maze, POSE).action_edge is None
    assert map_evidence(maze, POSE, Direction.WEST).edges == forward.edges
    assert map_evidence(maze, POSE, "N", semantic_part="corner").to_dict()["semantic_part"] == "corner"
    assert map_evidence(maze, (2, 1), Primitive.TURN_R90).action_edge is None        # no heading, no turn edge
    bare = WhyFeed().record(Primitive.HALT, alternatives=alternative("TURN_L90"))
    assert bare.to_dict()["alternatives"] == [{"action": "TURN_L90", "selected": False}]
    assert map_evidence(None, POSE) is None
    assert map_evidence(maze, Pose(9, 9, Direction.NORTH)) is None


def test_map_evidence_pairs_with_maze_parts():
    maze = MazeMap(3, 3, known_border=False)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    unsettled = label_parts(maze, (1, 1))                       # west still unobserved
    assert semantic_part_of(unsettled, 1, 1) == "frontier"
    maze.set_wall(1, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    analysis = label_parts(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    evidence = map_evidence(maze, pose, Primitive.FWD_CELL, semantic_part_of(analysis, 1, 1))
    assert evidence.semantic_part == PART_JUNCTION3
    assert evidence.to_dict() == {
        "edges": {"N": "OPEN", "E": "OPEN", "S": "OPEN", "W": "WALL"},
        "confidence": {"N": 1.0, "E": 1.0, "S": 1.0, "W": 1.0},
        "action_edge": "OPEN", "semantic_part": "junction3"}
    assert semantic_part_of(analysis, 0, 0) == "unknown"       # nothing of that cell was ever observed
    assert semantic_part_of(analysis, 9, 9) is None
    assert semantic_part_of(None, 1, 1) is None


def test_acoustic_evidence_reports_only_what_was_measured():
    echo = acoustic_evidence(look(), {"WALL": 0.2, "OPEN": 0.7, "GRAZE": 0.1})
    assert echo.to_dict() == {"front_mm": 463.0, "left_mm": 450.0, "right_mm": 110.0, "front_state": "echo",
                              "p_wall": 0.2, "p_open": 0.7, "p_graze": 0.1}
    blind = acoustic_evidence(look(state="blind"))
    assert blind.to_dict() == {"left_mm": 450.0, "right_mm": 110.0, "front_state": "blind"}
    silent = acoustic_evidence(look(state="blind"), {"WALL": 1.4, "OPEN": float("nan"), "GRAZE": None})
    assert silent.to_dict() == {"left_mm": 450.0, "right_mm": 110.0, "front_state": "blind"}
    assert acoustic_evidence(None).to_dict() == {}


def test_pose_evidence_forms():
    assert pose_evidence(None) is None
    assert pose_evidence(Pose(1, 2, Direction.EAST)).to_dict() == {"r": 1, "c": 2, "h": "EAST"}
    assert pose_evidence((1, 2, 3), certain=True).to_dict() == {"r": 1, "c": 2, "h": "WEST", "certain": True}
    assert pose_evidence({"row": 1, "col": 2, "heading": "N"}, provisional=True).to_dict() == {
        "r": 1, "c": 2, "h": "NORTH", "provisional": True}
    assert pose_evidence({"r": 1, "c": 2, "certain": False, "provisional": True}).to_dict() == {
        "r": 1, "c": 2, "h": None, "certain": False, "provisional": True}
    assert pose_evidence((1, 2), belief=(0.61, 0.22)).to_dict() == {
        "r": 1, "c": 2, "h": None, "p_top": 0.61, "p_second": 0.22}
    assert pose_evidence((1, 2), belief=(0.61, 2.0)).to_dict() == {"r": 1, "c": 2, "h": None, "p_top": 0.61}
    assert pose_evidence((1, 2), belief=0.5).to_dict() == {"r": 1, "c": 2, "h": None}
    assert pose_evidence(("a", 2)) is None and pose_evidence((None, 2)) is None and pose_evidence(5) is None


def test_alternatives():
    assert alternative("TURN_R90", selected=True, score=0.9).to_dict() == {
        "action": "TURN_R90", "selected": True, "score": 0.9}
    assert alternative(PlannedAction(Primitive.FWD_CELL, 2), target=(3, 1), distance=2, expected_cells=4.5).to_dict() == {
        "action": "FWD_CELL(2)", "selected": False, "target": [3, 1], "dist": 2, "subtree_cells": 4.5}
    assert alternative("X", score=-1, distance="far", target=(1,), expected_cells=float("nan")).to_dict() == {
        "action": "X", "selected": False}
    options = alternatives_from_frontiers([((1, 1), 1, 0.88, 4.0), ((3, 1), 3, 0.42, 1.0), None, ((1,), 1, 2, 3)],
                                          selected_target=(3, 1))
    assert [option.selected for option in options] == [False, True]
    assert [option.target for option in options] == [(1, 1), (3, 1)]
    assert alternatives_from_frontiers([]) == []
    assert AcousticEvidence().to_dict() == {} and MapEvidence().to_dict() == {"edges": {}}
    assert PoseEvidence(1, 2).to_dict() == {"r": 1, "c": 2, "h": None}
    assert Alternative("HALT").to_dict() == {"action": "HALT", "selected": False}


def test_goal_dict_forms():
    assert goal_dict(None) is None and goal_dict((None, 1)) is None and goal_dict("exit") is None
    assert goal_dict((1, 2)) == {"r": 1, "c": 2}
    assert goal_dict(Pose(1, 2, Direction.NORTH)) == {"r": 1, "c": 2}
    assert goal_dict({"row": 1, "col": 2, "reason": " the  exit "}) == {"r": 1, "c": 2, "reason": "the exit"}
    assert goal_dict({"r": 1.0, "c": 2.0}) == {"r": 1, "c": 2}


def test_bounded_text_and_whitespace():
    feed = WhyFeed()
    record = feed.record("  FWD_CELL  ", rationale="a\n\nrationale   with   spaces", decided_by="x" * 500)
    assert record.decision == "FWD_CELL"
    assert record.rationale == "a rationale with spaces"
    assert len(record.decided_by) == 60
    assert feed.record(Primitive.HALT, rationale="word " * 100).rationale == feed.last()["rationale"]
    assert len(feed.last()["rationale"]) <= 240
