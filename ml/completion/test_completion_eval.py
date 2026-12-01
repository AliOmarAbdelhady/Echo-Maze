#!/usr/bin/env python3
"""ml/completion tests: the pure-Python completion prior (host venv, no ROS, no LightGBM).

What is pinned here:
- the exported model loads and refuses foreign feature lists / broken trees;
- raw_score walks to the SAME leaves LightGBM walked: the golden probabilities below were
  produced by ml/completion/train.py, whose parity check (max |d_pure - d_lgbm| = 0.0 over
  3,000 held-out test edges, raw and calibrated) passed in the same run that exported the model;
- calibration is monotone (isotonic) and returns a probability;
- the rules prior and the uniform prior behave as documented, including border edges;
- p_open never answers for a KNOWN edge, and border edges get BORDER_PRIOR, never a prediction.

Run:  .venv-ml/bin/python -m pytest -q ml/completion/test_completion_eval.py
"""

from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
for path in (HERE, REPO_ROOT / "ros2_ws" / "src" / "echomaze_brain"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import completion_eval as ce  # noqa: E402
from echomaze_brain.core.maze_map import MazeMap  # noqa: E402
from echomaze_brain.core.types import Direction, WallState  # noqa: E402

MODEL = HERE / "models" / "completion_v1.json"

# Three feature rows of held-out TEST edges (dataset_meta list_seed 20261123, split 2), with the
# calibrated P(open) the parity-verified evaluator produced. If the evaluator's arithmetic
# changes, these fail; if the model is retrained, regenerate them via train.py's parity run.
GOLDEN = [
    ([0.25, 0.25, 0.0625, 0.0, 0.0, 0.0, 0.75, 0.75, 0.0, 0.0, 1.0, 3.0, 0.0, 0.0, 4.0, 3.0, 2.0, 7.0, 1.0, 0.0, 7.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.625, 0.0, 3.0, 4.0, 3.0, 4.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.7083333134651184, 0.875, 0.5625, 0.8571428656578064, 0.375], 0.9734513274336283),
    ([0.25, 0.25, 0.0625, 0.0, 0.0, 0.0, 0.75, 0.75, 1.0, 0.0, 0.0, 4.0, 0.0, 0.0, 4.0, 1.0, 0.0, 7.0, 2.0, 0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.625, 0.0, 4.0, 4.0, 4.0, 4.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.7083333134651184, 0.875, 0.5625, 0.8571428656578064, 0.375], 0.7937080969571945),
    ([0.25, 0.25, 0.0625, 0.0, 1.0, 0.0, 0.25, 0.75, 0.0, 0.0, 1.0, 3.0, 0.0, 0.0, 4.0, 5.0, 3.0, 8.0, 2.0, 0.0, 10.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.625, 0.0, 3.0, 4.0, 3.0, 4.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.7083333134651184, 0.875, 0.5625, 0.8571428656578064, 0.375], 0.7673469387755102),
]


def _prior() -> ce.CompletionPrior:
    return ce.CompletionPrior.from_json(MODEL)


def test_model_loads_and_matches_feature_list():
    prior = _prior()
    assert prior.num_trees > 0
    assert prior.feature_names == list(ce.FEATURE_NAMES)
    assert prior.calibration_type == "isotonic"


def test_foreign_features_refused():
    model = ce.CompletionPrior.from_json(MODEL)
    broken = {"metadata": dict(model.metadata, feature_names=["wrong"] * len(ce.FEATURE_NAMES)),
              "tree_info": model.model["tree_info"]}
    try:
        ce.CompletionPrior(broken)
        raised = False
    except ValueError:
        raised = True
    assert raised, "a model with foreign feature names must not load"


def test_broken_tree_refused():
    model = ce.CompletionPrior.from_json(MODEL)
    tree = model.model["tree_info"][0]
    tree["tree_structure"]["decision_type"] = "=="          # only numeric <= splits are supported
    try:
        ce.CompletionPrior(model.model)
        raised = False
    except ValueError:
        raised = True
    assert raised, "an unsupported split type must fail at load, not mid-scan"


def test_golden_probabilities_match_parity_verified_values():
    prior = _prior()
    for features, expected in GOLDEN:
        assert abs(prior.p_features(features) - expected) < 1e-9


def test_isotonic_calibration_is_monotone_probability():
    prior = _prior()
    xs = [prior.raw_score([f * (0.5 + 0.01 * k) for f in GOLDEN[0][0]]) for k in range(-20, 21)]
    pairs = sorted(zip(xs, [prior.calibrate(x) for x in xs]))
    ys = [p for _x, p in pairs]
    assert all(0.0 < p < 1.0 for p in ys)
    assert all(a <= b + 1e-12 for a, b in zip(ys, ys[1:])), "isotonic must be monotone in the raw score"


def test_p_open_known_and_border_edges():
    maze = MazeMap(4, 4, known_border=True)
    maze.set_wall(1, 1, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    prior = _prior()
    assert prior.p_open(maze, 1, 1, Direction.NORTH) is None          # known: nothing to predict
    assert prior.p_open(maze, 1, 1, Direction.SOUTH) is None
    assert 0.0 < prior.p_open(maze, 1, 1, Direction.EAST) < 1.0       # unknown internal: predicted
    # an unconfirmed edge of the outer wall (SOUTH of row 0 leaves the grid): looked for, not predicted
    open_border = MazeMap(4, 4, known_border=False)
    assert prior.p_open(open_border, 0, 0, Direction.SOUTH) == ce.BORDER_PRIOR


def test_rules_and_uniform_priors():
    maze = MazeMap(3, 3, known_border=False)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)   # (1,1) has its only passage
    for d in (Direction.EAST, Direction.WEST):
        maze.set_wall(1, 1, d, WallState.WALL, confidence=1.0)
    ctx = ce.MapContext(maze)
    # (1,1) now has open_deg 1, one unknown edge left (NORTH): opening it is not forced (it has a
    # passage), so the rules prior answers with the budget, clipped into [floor, ceiling]
    p = ce.rules_prior(ctx, 1, 1, Direction.NORTH)
    assert ce.RULES_DEFAULTS["floor"] <= p <= ce.RULES_DEFAULTS["ceiling"]
    assert ce.uniform_prior() == 0.5


def test_probabilities_helpers_agree():
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(0, 0, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(0, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, confidence=1.0)
    ctx = ce.MapContext(maze)
    keys = set(ce.probabilities("uniform", maze, ctx))
    assert keys and keys == set(ce.probabilities("rules", maze, ctx))
    learned = ce.probabilities(_prior(), maze, ctx)
    assert set(learned) == keys
    assert all(0.0 < p < 1.0 for p in learned.values())
