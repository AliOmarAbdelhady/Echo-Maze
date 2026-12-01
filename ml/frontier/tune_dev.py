#!/usr/bin/env python3
"""Tune the InfoGainPolicy knobs on DEV maze seeds (never the eval seeds).

Each config runs the ig+model arm over the same dev mazes as the baseline, paired;
we report Δmoves (policy − baseline) with a bootstrap CI. Prints a ranked table.

Usage: .venv-ml/bin/python -I ml/frontier/tune_dev.py [--n-mazes 60] [--jobs 2]
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
for path in (REPO_ROOT / "ml" / "completion", HERE,
             REPO_ROOT / "ros2_ws" / "src" / "echomaze_brain", REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import completion_eval as ce                    # noqa: E402
import grid_sim as gs                           # noqa: E402
from eval_info_gain import MODEL_PATH, InfoGainPolicy  # noqa: E402

DEV_SEED = 20261190                 # the dev seed of eval_info_gain.py

CONFIGS = [
    # name                 dist_pow turn_pen w_look branch margin
    ("pow1-tp0 (default)", 1.0, 0.0, 0.15, 0.5, 1.10),
    ("pow2-tp0",           2.0, 0.0, 0.15, 0.5, 1.10),
    ("pow3-tp0",           3.0, 0.0, 0.15, 0.5, 1.10),
    ("pow1-tp1",           1.0, 1.0, 0.15, 0.5, 1.10),
    ("pow2-tp1",           2.0, 1.0, 0.15, 0.5, 1.10),
    ("pow3-tp1",           3.0, 1.0, 0.15, 0.5, 1.10),
    ("pow2-tp1-w05",       2.0, 1.0, 0.05, 0.5, 1.10),
    ("pow2-tp1-b25",       2.0, 1.0, 0.15, 0.25, 1.10),
    ("pow2-tp1-m15",       2.0, 1.0, 0.15, 0.5, 1.50),
    ("pow3-tp1-m15",       3.0, 1.0, 0.15, 0.5, 1.50),
    ("pow2-tp2",           2.0, 2.0, 0.15, 0.5, 1.10),
    ("pow1-tp2-m15",       1.0, 2.0, 0.15, 0.5, 1.50),
    ("pow4-tp1",           4.0, 1.0, 0.15, 0.5, 1.10),
    ("pow1.5-tp1-m13",     1.5, 1.0, 0.15, 0.5, 1.30),
    ("pow2-tp1-w40",       2.0, 1.0, 0.40, 0.5, 1.10),
    ("nearest",            None, None, None, None, None),        # sanity: should track the baseline
]

PRIOR = None


def run_one(spec):
    maze = gs.sample_maze(spec)
    rows = {}
    base = gs.run_scan(maze["truth"], maze["start"], maze["heading"], policy=None)
    rows["baseline"] = base
    for name, pow_, tp, w, b, m in CONFIGS:
        if pow_ is None:
            policy = InfoGainPolicy("uniform", nearest=True, dist_pow=1.0)
        else:
            policy = InfoGainPolicy(PRIOR, w_look=w, branch=b, switch_margin=m,
                                    dist_pow=pow_, turn_pen=tp)
        try:
            result = gs.run_scan(maze["truth"], maze["start"], maze["heading"], policy=policy)
        except RuntimeError:
            result = None
        rows[name] = result
    return rows


def mean_ci(values, bootstrap=4000, seed=7):
    import random
    if not values:
        return float("nan"), float("nan"), float("nan")
    rng = random.Random(seed)
    n = len(values)
    means = sorted(statistics.fmean([values[rng.randrange(n)] for _ in range(n)]) for _ in range(bootstrap))
    return statistics.fmean(values), means[int(0.025 * bootstrap)], means[int(0.975 * bootstrap)]


def main() -> None:
    global PRIOR
    parser = argparse.ArgumentParser()
    parser.add_argument("--n-mazes", type=int, default=60)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    PRIOR = ce.CompletionPrior.from_json(str(MODEL_PATH))

    specs = gs.make_specs(args.n_mazes, DEV_SEED)
    began = time.time()
    with Pool(args.jobs) as pool:
        all_rows = list(pool.imap_unordered(run_one, specs, chunksize=2))
    print(f"{args.n_mazes} dev mazes in {time.time() - began:.0f}s\n")

    print(f"{'config':<20}{'done':>5}{'moves':>8}{'Δmoves':>9}{'CI95':>20}{'Δturns':>8}{'Δfwd':>7}")
    base_moves = [r["baseline"].moves for r in all_rows]
    base_turns = [r["baseline"].turns for r in all_rows]
    base_fwd = [r["baseline"].fwd for r in all_rows]
    print(f"{'baseline':<20}{sum(r['baseline'].completed for r in all_rows):>5}"
          f"{statistics.fmean(base_moves):>8.2f}{'—':>9}{'—':>20}{'—':>8}{'—':>7}")
    ranked = []
    for name, *_ in CONFIGS:
        ok = [(r[name].moves - r["baseline"].moves,
               r[name].turns - r["baseline"].turns,
               r[name].fwd - r["baseline"].fwd)
              for r in all_rows if r[name] and r[name].completed and r["baseline"].completed]
        done = sum(r[name].completed for r in all_rows if r[name])
        d, lo, hi = mean_ci([x[0] for x in ok])
        dt = statistics.fmean([x[1] for x in ok]) if ok else float("nan")
        df = statistics.fmean([x[2] for x in ok]) if ok else float("nan")
        moves = statistics.fmean([r[name].moves for r in all_rows if r[name] and r[name].completed]) if ok else float("nan")
        ranked.append((d, name, done, moves, lo, hi, dt, df))
    for d, name, done, moves, lo, hi, dt, df in sorted(ranked):
        print(f"{name:<20}{done:>5}{moves:>8.2f}{d:>+9.2f}  [{lo:>+7.2f},{hi:>+7.2f}]{dt:>+8.2f}{df:>+7.2f}")


if __name__ == "__main__":
    main()
