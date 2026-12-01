# EchoMaze ML L3: Information-Gain Frontier Choice (offline evaluation)

Smart Core V2, layer L3 stage 3a: can the **next-frontier choice** be improved by scoring
frontiers with expected information gain (weighted by the L2a completion prior) instead of
today's nearest-frontier rule? This directory answers that question **offline**, with the real
`ScanExplorer` on a pure-Python grid — no Gazebo, no ROS, no brain edits.

**Answer (512 paired mazes, 4x4–8x8 incl. non-square, loops 0 / 0.3): no.** Every information-gain
arm is significantly *worse* than today's choice. Details in `results/info_gain_512.json`.

## What is here

```
ml/frontier/
├── grid_sim.py           # the simulator: real ScanExplorer, oracle robot, maze from the soak
│                         #   generator (tools/gen_maze_world.py); policy hook on travel steps only
├── eval_info_gain.py     # the paired A/B evaluation: baseline vs nearest vs ig-doc vs ig+{prior}
├── tune_dev.py           # knob sweep on DEV seeds (never the eval seeds)
└── results/
    ├── info_gain_512.json   # the evaluation of record (512 mazes, seed 20261124)
    ├── info_gain_dev.json   # 24-maze dev run that motivated the tuning
    └── tune_dev_60.txt      # the 16-config sweep table on 60 dev mazes
```

## How the comparison is fair

- The **baseline** is the untouched explorer: `run_scan(truth, start, heading, policy=None)`.
- A **policy** may replace only the *direction of a travel step* (`InfoGainPolicy.travel_step`).
  Looks, look-tour pivots, guards, re-observation logic and the completion gate stay the
  explorer's own — the policy mirrors `decide()`'s look-tour branch exactly when the robot stands
  on a frontier. Every forward step goes over a map-OPEN edge, so the policy cannot drive into a
  wall the map knows (the simulator raises if it could).
- The **nearest** arm is the sanity check: the same hook, scored `1/(dist+1)`. It lands within
  **+2.2 moves/maze** of the baseline (CI95 [+1.2, +3.2]) — the harness itself costs ~2 moves,
  far below any reported arm difference.
- Metrics are **paired** (same maze, same truth, same start for every arm) with bootstrap CI95 on
  Δmoves and Wilson intervals on completion rates. Mazes come from `grid_sim.make_specs`
  (sizes 4x4–8x8 + non-square, loop fractions 0.0/0.3, varied start cell and heading, unique
  seeds). Eval seeds (20261124) and dev/tuning seeds (20261190) are disjoint.

## The arms

| arm | choice rule |
| :--- | :--- |
| `baseline` | today's ScanExplorer: nearest frontier, heading-stable tie-breaks |
| `nearest` | sanity: 1/(dist+1) through the policy hook |
| `ig-doc` | the design doc's formula verbatim: gain / (dist + turn penalty) |
| `ig+uniform` | tuned IG scoring (dist⁴ cost, turn penalty) with the "UNKNOWN = 0.5" prior |
| `ig+rules` | same scoring with the rules prior |
| `ig+model` | same scoring with the learned completion prior (`ml/completion`, AUC 0.72) |

Gain of a frontier = `w_look` per unknown edge (survey progress) + `P(open) × (1 + branch ×
unknown-degree beyond)` for edges that would open new territory; cost = distance (+ `turn_pen` ×
pivots on the route), exponentiated (`dist_pow`). The target sticks (switch only on a 10 % win),
the same stability lesson the explorer's tie-break learned. Tuning searched 16 configurations on
dev seeds (`tune_dev.py`); the best (`dist_pow 4, turn_pen 1`) is what `ig+*` run.

## Result of record (512 mazes)

| arm | done % | moves | fwd | turns | ≤1.5× oracle | ≤2.0× oracle | Δmoves vs baseline (CI95) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| baseline | 100 | **127.9** | **44.3** | **83.6** | 22.5 % | **81.1 %** | — |
| nearest | 100 | 130.1 | 44.8 | 85.4 | 22.9 % | 77.0 % | +2.2 [+1.2, +3.2] |
| ig-doc | 100 | 155.8 | 61.6 | 94.2 | 2.3 % | 43.8 % | +27.9 [+26.0, +29.8] |
| ig+uniform | 100 | 135.4 | 49.3 | 86.0 | 16.6 % | 68.6 % | +7.4 [+6.5, +8.4] |
| ig+rules | 100 | 134.8 | 49.0 | 85.8 | 18.8 % | 68.4 % | +6.9 [+6.0, +7.9] |
| ig+model | 100 | 136.0 | 49.6 | 86.4 | 17.0 % | 67.6 % | +8.1 [+7.2, +9.1] |

The oracle (a knowing DFS, deepest branch last) averages 78.0 moves on the same mazes, so the
design doc's ~23 % headroom is real — but greedy gain-per-cost scoring moves *away* from it, at
every maze size and every budget cut. The learned prior does not separate from uniform/rules for
this decision (+8.1 vs +7.4, overlapping error): **edge-level P(open) is not what the travel
choice is missing.** What the oracle does and a greedy scorer cannot is *finish the local subtree
before jumping* — that is an ordering fact about whole branches, not a probability on one edge.

## Reproduce

```bash
.venv-ml/bin/python -I ml/frontier/tune_dev.py --n-mazes 60          # sweep, dev seeds
.venv-ml/bin/python -I ml/frontier/eval_info_gain.py --n-mazes 512   # evaluation of record
```

~7 min for 512 mazes × 6 arms at `--jobs 2`. No docker, no Gazebo, no network.

## Consequence for the brain

**Do not integrate** (NO-GO, step 1): nothing here touches `scan_explorer.py` and nothing should.
The path to the headroom is the design doc's own stage 3b — an imitation policy trained on oracle
trajectories, which learns branch-ordering, not edge probabilities. `grid_sim.py` (oracle +
simulator) is the training-ground for that and is ready to reuse.
