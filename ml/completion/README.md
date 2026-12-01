# EchoMaze ML L2a: Maze-Completion Prior

Smart Core V2, layer L2a: **P(open) for an UNKNOWN edge** of the partially-scanned maze map.
This is advice for heuristics (frontier scoring, "how much is left?"), never an assertion:
the prior never writes a map edge, never marks anything confirmed, never gates motion.

## What is here

```
ml/completion/
├── build_dataset.py        # scan real mazes with the real ScanExplorer, snapshot partial maps
├── completion_eval.py      # features + rules prior + pure-Python CompletionPrior (NO deps beyond stdlib + brain)
├── train.py                # LightGBM sweep -> budget-aware pick -> isotonic calibration -> JSON export + parity
├── test_completion_eval.py # host-run pytest: golden pins, monotone calibration, border/known semantics
├── data/
│   ├── completion_edges.npz    # 390,843 UNKNOWN edges from 6,000 mazes (build_dataset.py output)
│   └── dataset_meta.json
└── models/
    ├── completion_v1.json      # 172 trees, 648 KB, calibration in metadata (pure-Python readable)
    └── test_metrics.json       # held-out test metrics, parity numbers
```

## The dataset is real scans, not random masks

Every training mask is a scan in progress: the maze comes from the soak-test generator
(`tools/gen_maze_world.py`), the REAL `ScanExplorer` scans it in the pure-Python grid simulator
(`ml/frontier/grid_sim.py`), and the partial map is snapshotted at random moments on the way.
The label of each still-UNKNOWN internal edge is the truth. Split **by maze seed**
(`seed % 10`: 0–7 train / 8 val / 9 test), so no maze appears in two splits.

The design doc's feasibility numbers (AUC 0.819) were measured on **random-visit masks**; this
dataset is the distribution the brain actually sees mid-scan, which is harder:

| prior | AUC | Brier | NLL | Acc@0.5 |
| :--- | :---: | :---: | :---: | :---: |
| uniform ("UNKNOWN = 0.5") | 0.501 | 0.2500 | 0.6931 | 0.682 |
| rules (tree facts) | 0.501 | 0.2524 | 0.6766 | 0.612 |
| **learned (completion_v1)** | **0.720** | **0.1890** | **0.3523** | **0.692** |

Brier error −24.4 % vs the uniform prior, −25.1 % vs the rules prior, on 39,199 held-out test
edges. By distance from the explored region: adjacent AUC 0.735 / ring1 0.752 / deep 0.682 —
the model is strongest exactly on the edges frontier scoring asks about.

**Honest miss:** the design doc's exit test (AUC > 0.80, Brier < 0.17) is NOT met on the real
snapshot distribution. The gap is the dataset, not the trainer: random masks leak much more
structure than a scan-in-progress does.

## Usage (in the brain, later)

```python
from completion_eval import CompletionPrior        # ml/completion/completion_eval.py

prior = CompletionPrior.from_json("ml/completion/models/completion_v1.json")
p = prior.p_open(maze_map, r, c, Direction.EAST)   # calibrated P(open), or None / BORDER_PRIOR
probs = prior.probabilities(maze_map)              # {(r, c, "N"|"E"): p} for all UNKNOWN internal edges
```

- internal UNKNOWN edges only: `p_open` answers `None` for a known edge and `BORDER_PRIOR`
  (0.02) for an unconfirmed outer-wall edge — an exit is looked for, not predicted;
- standard library + the brain's own `MazeMap` / `types` only — same pattern as the L1 acoustic
  model (`ml/acoustic/`): offline training, JSON export, pure-Python evaluator, parity test;
- **parity:** the pure-Python walker reproduces LightGBM's raw scores and the calibrated
  probabilities to `0.0` max abs difference over 3,000 held-out test edges (train.py asserts
  this every run; `test_completion_eval.py` pins golden values for the host-only test).

## Reproduce

```bash
# 1. dataset (~11 min, 2 jobs; writes data/completion_edges.npz)
.venv-ml/bin/python -I ml/completion/build_dataset.py --n-mazes 6000 --jobs 2

# 2. train + calibrate + export + parity (~4 min; n_jobs <= 2, no docker alongside)
.venv-ml/bin/python -I ml/completion/train.py

# 3. host tests
.venv-ml/bin/python -m pytest -q ml/completion/test_completion_eval.py
```

## Model card

- **family / size**: LightGBM, 31 leaves, depth 5, 172 trees, 648 KB JSON (slimmed to the fields
  the walker reads; selected by validation logloss *after* truncation to the 700 KB budget).
- **features**: 45 per edge — maze shape, edge position, endpoint open/wall/unknown degrees,
  neighbour degrees, connected-component facts, forced-open / cycle constraints, line-of-sight
  wall geometry, scan progress fractions and the spanning-tree edge budget. No truth, nothing
  the map does not know. See `completion_eval.FEATURE_NAMES`.
- **calibration**: isotonic on validation-maze raw scores (knots stored in the JSON metadata).
- **known weakness**: NumPy float32 scalars compared against Python-float thresholds take the
  wrong branch under NumPy 2 weak promotion; `raw_score` coerces every feature to `float` first
  (found via the parity test, pinned by it).
