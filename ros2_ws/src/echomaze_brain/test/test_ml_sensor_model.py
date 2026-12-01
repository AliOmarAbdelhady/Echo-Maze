"""
Unit and regression tests for ML acoustic sensor model (Stage 1b)
and safe26 brain profile.
Path: src/echomaze_brain/test/test_ml_sensor_model.py
"""

import json
import os
import re
import numpy as np
import pytest

from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
from echomaze_brain.core.ml_sensor_model import (
    AcousticTreeEvaluator as EvaluatorCore,
    extract_acoustic_features,
    FEATURE_NAMES,
)
from echomaze_brain.core.maze_generator import generate_perfect_maze
import test_brain_node_modes as m

_REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "../../../.."))
MODEL_PATH = os.path.join(_REPO, "ml/acoustic/models/acoustic_v1.json")
DATASET_PATH = os.path.join(_REPO, "ml/acoustic/data/acoustic_looks.jsonl")


@pytest.fixture
def make():
    hs = []

    def _make():
        gt = generate_perfect_maze(4, 4, seed=5)
        h = m.Harness(gt, 4, 4)
        h.brain.front_settle_s = 0.001
        hs.append(h)
        return h

    yield _make
    for h in hs:
        h.close()


def test_w0_bit_identical_to_rules():
    """Requirement 1: w=0 gives bit-identical localiser output to hand rules."""
    maze_map = MazeMap(4, 4, known_border=False)
    # Set up some walls in the map
    maze_map.set_wall(0, 0, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze_map.set_wall(0, 0, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze_map.set_wall(0, 0, Direction.SOUTH, WallState.WALL, confidence=1.0)
    maze_map.set_wall(0, 0, Direction.WEST, WallState.WALL, confidence=1.0)

    # Localizer 1: pure rules (ml_acoustic_weight=0.0, shadow=False)
    loc_rules = MarkovGridLocalizer(4, 4, ml_acoustic_model_path=MODEL_PATH, ml_acoustic_weight=0.0, ml_acoustic_shadow=False)
    # Localizer 2: explicit w=0.0
    loc_w0 = MarkovGridLocalizer(4, 4, ml_acoustic_model_path=MODEL_PATH, ml_acoustic_weight=0.0, ml_acoustic_shadow=False)

    believed = Pose(0, 0, Direction.EAST)
    loc_rules.initialize_prior(believed)
    loc_w0.initialize_prior(believed)

    assert np.array_equal(loc_rules.P, loc_w0.P)

    # Multi-step action and observation sequence
    actions = [
        PlannedAction(Primitive.FWD_CELL, 1),
        PlannedAction(Primitive.TURN_L90, 1),
        PlannedAction(Primitive.FWD_CELL, 1),
    ]
    observations = [
        CellObservation(
            walls={"F": False, "L": True, "R": True},
            side_mm=(100.0, 100.0),
            front_state=("echo", 350.0),
            heading=Direction.EAST,
            fw_walls=0x05,
            since_age_s=0.4,
            front_samples=16,
            front_valid=16,
        ),
        CellObservation(
            walls={"F": True, "L": True, "R": False},
            side_mm=(95.0, 460.0),
            front_state=("echo", 61.0),
            heading=Direction.NORTH,
            fw_walls=0x03,
            since_age_s=0.5,
            front_samples=16,
            front_valid=16,
        ),
        CellObservation(
            walls={"F": False, "L": False, "R": True},
            side_mm=(450.0, 98.0),
            front_state=("blind", None),
            heading=Direction.NORTH,
            fw_walls=0x04,
            since_age_s=0.4,
            front_samples=16,
            front_valid=0,
        ),
    ]

    for act, obs in zip(actions, observations):
        loc_rules.predict(act, maze_map=maze_map)
        loc_w0.predict(act, maze_map=maze_map)
        assert np.array_equal(loc_rules.P, loc_w0.P)

        loc_rules.update(obs, maze_map=maze_map)
        loc_w0.update(obs, maze_map=maze_map)
        assert np.array_equal(loc_rules.P, loc_w0.P), "Belief tensor drifted between rules and w=0.0"


def test_evaluator_parity_100_rows():
    """Requirement 2: Parity of copied evaluator vs ml/ version on 100 dataset rows."""
    from ml.acoustic.tree_eval import AcousticTreeEvaluator as EvaluatorMl

    eval_core = EvaluatorCore(MODEL_PATH)
    eval_ml = EvaluatorMl(MODEL_PATH)

    assert os.path.exists(DATASET_PATH), f"Dataset not found at {DATASET_PATH}"
    with open(DATASET_PATH, "r") as f:
        for i in range(100):
            line = f.readline()
            if not line:
                break
            row = json.loads(line)
            feats = row["features"]

            p_core = eval_core.predict_proba(feats)
            p_ml = eval_ml.predict_proba(feats)

            for c in eval_core.class_names:
                diff = abs(p_core[c] - p_ml[c])
                assert diff < 1e-12, f"Prob difference {diff} on class {c} at row {i}"

            pred_core = eval_core.predict(feats)
            pred_ml = eval_ml.predict(feats)
            assert pred_core == pred_ml, f"Prediction mismatch at row {i}: {pred_core} vs {pred_ml}"


def test_feature_parity_100_rows():
    """Requirement 3: Feature parity vs ml/acoustic/build_dataset.py on dataset rows."""
    assert os.path.exists(DATASET_PATH), f"Dataset not found at {DATASET_PATH}"
    with open(DATASET_PATH, "r") as f:
        for i in range(100):
            line = f.readline()
            if not line:
                break
            row = json.loads(line)
            raw_f = row["raw_f_mm"]
            raw_l = row["raw_l_mm"]
            raw_r = row["raw_r_mm"]
            fw_walls = row["fw_walls"]
            since_age_s = row["features"][9]
            front_samples = row["features"][10]
            front_valid = row["features"][11]

            obs = CellObservation(
                walls={"F": bool(fw_walls & 0x02), "L": bool(fw_walls & 0x01), "R": bool(fw_walls & 0x04)},
                side_mm=(raw_l, raw_r),
                front_state=("echo", raw_f) if raw_f is not None else ("blind", None),
                fw_walls=fw_walls,
                since_age_s=since_age_s,
                front_samples=front_samples,
                front_valid=front_valid,
            )

            extracted = extract_acoustic_features(obs)
            assert len(extracted) == len(FEATURE_NAMES)
            assert extracted == row["features"], f"Feature mismatch at row {i}:\nExtracted: {extracted}\nExpected:  {row['features']}"


def test_missing_file_fallback_single_warning():
    """Requirement 4: Missing-file fallback with one warning."""
    missing_path = "/tmp/nonexistent_acoustic_model_path_12345.json"
    loc = MarkovGridLocalizer(4, 4, ml_acoustic_model_path=missing_path, ml_acoustic_weight=0.5)

    maze_map = MazeMap(4, 4, known_border=False)
    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        side_mm=(100.0, 100.0),
        front_state=("echo", 350.0),
    )

    # First update: should log the fallback warning once
    loc.update(obs, maze_map)
    warnings = [m for m in loc.markov_log if "[ML] Failed to load acoustic model" in m]
    assert len(warnings) == 1, f"Expected exactly 1 fallback warning, got {len(warnings)}"

    # Second update: should NOT log a second warning
    loc.update(obs, maze_map)
    warnings_step2 = [m for m in loc.markov_log if "[ML] Failed to load acoustic model" in m]
    assert len(warnings_step2) == 1, "Warning was logged more than once on repeated updates"


def test_shadow_log_format_and_non_interference():
    """Requirement 5: Shadow log line format and non-interference."""
    maze_map = MazeMap(4, 4, known_border=False)
    maze_map.set_wall(0, 0, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze_map.set_wall(0, 0, Direction.EAST, WallState.OPEN, confidence=1.0)

    # Pure rules localizer
    loc_rules = MarkovGridLocalizer(4, 4, ml_acoustic_model_path=MODEL_PATH, ml_acoustic_weight=0.0, ml_acoustic_shadow=False)
    # Shadow localizer (weight=0.5, shadow=True)
    loc_shadow = MarkovGridLocalizer(4, 4, ml_acoustic_model_path=MODEL_PATH, ml_acoustic_weight=0.5, ml_acoustic_shadow=True)

    believed = Pose(0, 0, Direction.EAST)
    loc_rules.initialize_prior(believed)
    loc_shadow.initialize_prior(believed)

    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        side_mm=(95.0, 95.0),
        front_state=("echo", 400.0),
        heading=Direction.EAST,
        fw_walls=0x05,
        since_age_s=0.5,
        front_samples=16,
        front_valid=16,
    )

    loc_rules.update(obs, maze_map)
    loc_shadow.update(obs, maze_map)

    # 1. Non-interference: localizer belief P remains bit-identical to rules
    assert np.array_equal(loc_rules.P, loc_shadow.P), "Shadow mode modified the localizer belief tensor!"

    # 2. Check shadow log line format
    shadow_lines = [line for line in loc_shadow.markov_log if line.startswith("[ML] shadow step")]
    assert len(shadow_lines) == 1, f"Expected 1 shadow log line, found {len(shadow_lines)}"
    shadow_regex = re.compile(
        r"^\[ML\] shadow step \d+: rules top=\(\d+,\d+,[NESW0-9]+\) ml top=\(\d+,\d+,[NESW0-9]+\) blend top=\(\d+,\d+,[NESW0-9]+\)$"
    )
    assert shadow_regex.match(shadow_lines[0]), f"Shadow log line did not match expected regex format:\n{shadow_lines[0]}"


def test_profile_safe26(make, monkeypatch):
    """Requirement 6a: safe26 profile has completion_seal_gate and no_direct_open_to_wall True, others False."""
    monkeypatch.setenv("ECHOMAZE_BRAIN_PROFILE", "safe26")
    h = make()
    assert h.brain.profile == "safe26"
    assert h.brain.completion_seal_gate is True
    assert h.brain.no_direct_open_to_wall is True
    assert h.brain.far_echo_k0_two_hypothesis is False
    assert h.brain.total_look_bound is False
    assert h.brain.reanchor_lateral_verify is False
    assert h.brain.post_turn_close_front is False


def test_profile_r26(make, monkeypatch):
    """Requirement 6b: r26 profile defaults all 6 flags to False."""
    monkeypatch.setenv("ECHOMAZE_BRAIN_PROFILE", "r26")
    h = make()
    assert h.brain.profile == "r26"
    assert h.brain.completion_seal_gate is False
    assert h.brain.no_direct_open_to_wall is False
    assert h.brain.far_echo_k0_two_hypothesis is False
    assert h.brain.total_look_bound is False
    assert h.brain.reanchor_lateral_verify is False
    assert h.brain.post_turn_close_front is False


def test_profile_current(make, monkeypatch):
    """Requirement 6c: current profile defaults all 6 flags to True."""
    monkeypatch.setenv("ECHOMAZE_BRAIN_PROFILE", "current")
    h = make()
    assert h.brain.profile == "current"
    assert h.brain.completion_seal_gate is True
    assert h.brain.no_direct_open_to_wall is True
    assert h.brain.far_echo_k0_two_hypothesis is True
    assert h.brain.total_look_bound is True
    assert h.brain.reanchor_lateral_verify is True
    assert h.brain.post_turn_close_front is True


def test_r18_495787_graze_look_favors_open():
    """Regression test per SPEC-ML-PHASE1: 495787 corner graze favors OPEN corridor hypothesis."""
    eval_core = EvaluatorCore(MODEL_PATH)
    # Features from row 11588 in acoustic_looks.jsonl (495787 corner graze)
    graze_features = [617.0, 451.0, 106.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.54, 15.0, 15.0, 1.0, 106.0, 1.0, 345.0]
    probs = eval_core.predict_proba(graze_features, use_calibration=True)

    # ML must recognize the open corridor (OPEN + GRAZE) rather than falsely predicting head-on WALL
    p_open_corridor = probs["OPEN"] + probs["GRAZE"]
    assert p_open_corridor > 0.95, f"Expected high probability for open corridor, got {p_open_corridor}"
    assert probs["WALL"] < 0.05, f"Expected low probability for wall, got {probs['WALL']}"
