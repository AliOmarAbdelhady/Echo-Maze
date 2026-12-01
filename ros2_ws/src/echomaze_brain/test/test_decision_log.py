"""Focused tests for the serializable, bounded SCAN explainability ring."""
import json
from types import SimpleNamespace

from echomaze_brain.brain_node import EchoMazeBrainNode
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import Direction, PlannedAction, Pose, Primitive, WallState


def _recorder():
    recorder = SimpleNamespace(_decision_log=[], _decision_seq=0, maze_map=MazeMap(3, 3, known_border=False))
    recorder._record = lambda outcome, action, reason, pose: EchoMazeBrainNode._record_decision(
        recorder, outcome, action, reason, pose
    )
    return recorder


def test_decision_ring_is_capped_at_eight_and_keeps_latest_sequence():
    recorder = _recorder()
    for i in range(10):
        recorder._record("MOVE", PlannedAction(Primitive.FWD_CELL), f"reason {i}", Pose(1, 1, Direction.NORTH))
    assert len(recorder._decision_log) == 8
    assert [entry["seq"] for entry in recorder._decision_log] == list(range(3, 11))


def test_entry_has_explanation_fields_and_edge_evidence():
    recorder = _recorder()
    entry = recorder._record("MOVE", PlannedAction(Primitive.TURN_L90), "frontier selection", Pose(1, 1, Direction.NORTH))
    assert set(("seq", "t_ms", "outcome", "action", "reason", "why", "pose")).issubset(entry)
    assert entry["action"] == "TURN_L90"
    assert entry["pose"] == {"r": 1, "c": 1, "h": 0}
    assert "turning left" in entry["why"]
    assert "west edge still unknown" in entry["why"]
    assert "frontier selection" in entry["why"]


def test_decision_ring_is_json_serializable():
    recorder = _recorder()
    recorder._record("MOVE", PlannedAction(Primitive.FWD_CELL), "", Pose(0, 0, Direction.EAST))
    encoded = json.dumps({"decisions": recorder._decision_log, "last_decision": recorder._decision_log[-1]})
    assert json.loads(encoded)["last_decision"]["action"] == "FWD_CELL"
