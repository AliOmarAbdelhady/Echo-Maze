#!/usr/bin/env python3
"""
EchoMaze ML Phase 1 - Markov Rank Evaluation (Rules vs ML vs Blends)
Path: ml/acoustic/evaluate_markov_rank.py

Evaluates candidate state ranking on historical Markov recovery events comparing:
- Hand Rules (w = 0.0)
- Blended Likelihood (w = 0.25, 0.50, 0.75)
- Pure ML (w = 1.0)

Evaluates strictly through the pure-Python AcousticTreeEvaluator.
Runs two evaluation regimes:
1. Exported acoustic_v1.json evaluated on held-out test seeds (495787, 891285).
2. Full Leave-One-Seed-Out (LOSO) across all 193 recovery steps.
"""

import os
import sys
import json
import re
import math
import bisect
import subprocess
from collections import defaultdict
import numpy as np

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if CURRENT_DIR not in sys.path:
    sys.path.append(CURRENT_DIR)

from tree_eval import AcousticTreeEvaluator

_ROOT = os.environ.get("ECHOMAZE_ROOT", os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
SOAK_DIR = os.path.join(_ROOT, "logs/soak/heldout-scan")
MODEL_PATH = os.path.join(CURRENT_DIR, "models", "acoustic_v1.json")
DATA_PATH = os.path.join(CURRENT_DIR, "data", "acoustic_looks.jsonl")
RESULTS_PATH = os.path.join(CURRENT_DIR, "markov_rank_results.json")

PITCH_MM = 365.0
DIR_NAMES = ["north", "east", "south", "west"]
STEP_REGEX = re.compile(r"\[MARKOV\] step (\d+) action=([A-Z0-9_]+) top=\((\d+),(\d+),([NESW0-9]+)\)")
CLASS_TO_IDX = {"WALL": 0, "OPEN": 1, "GRAZE": 2}

def rule_channel_likelihood(is_wall: bool, obs_mm: float) -> float:
    """Analytical Gaussian / flat channel likelihood matching markov_localizer.py."""
    if is_wall:
        if obs_mm is None:
            return 1e-4
        if obs_mm <= 150.0:
            diff = obs_mm - 61.0
            return 0.95 * math.exp(-(diff ** 2) / (2.0 * (35.0 ** 2))) + 0.05
        return 1e-4
    else:
        if obs_mm is None or obs_mm > 650.0:
            return 0.90
        if obs_mm <= 150.0:
            return 1e-4
        return 0.50

def extract_all_recovery_steps(all_records):
    looks_by_run = defaultdict(list)
    for r in all_records:
        looks_by_run[(r["batch"], r["run"])].append(r)

    batches = sorted([d for d in os.listdir(SOAK_DIR) if d.startswith("batch-")])
    recovery_steps = []

    for b in batches:
        bp = os.path.join(SOAK_DIR, b)
        for s in sorted(os.listdir(bp)):
            sp = os.path.join(bp, s)
            lf = os.path.join(sp, "stack_logs", "echomaze_brain.log")
            mf = os.path.join(sp, "maze-truth.json")
            tf = os.path.join(sp, "truth-40hz.jsonl")
            if not (os.path.exists(lf) and os.path.exists(mf) and os.path.exists(tf)):
                continue
            try:
                with open(mf) as f:
                    m_data = json.load(f)
                    cells = m_data.get("cells", [])
                    meta_m = m_data.get("metadata", {})
                    rows = meta_m.get("rows", 4)
                    cols = meta_m.get("cols", 4)
                    seed_val = meta_m.get("seed")
            except Exception:
                continue

            if seed_val is None:
                continue

            truth_poses = []
            try:
                with open(tf) as f:
                    for line in f:
                        truth_poses.append(json.loads(line))
            except Exception:
                continue
            if not truth_poses:
                continue
            truth_times = [p["wall_time"] for p in truth_poses]

            run_looks = looks_by_run.get((b, s), [])
            if not run_looks:
                continue
            look_times = [l_rec["t"] for l_rec in run_looks]

            with open(lf, "r", errors="ignore") as f_log:
                for line in f_log:
                    if not STEP_REGEX.search(line):
                        continue
                    mt = re.search(r"\[INFO\] \[(\d+\.\d+)\]", line)
                    if not mt:
                        continue
                    t = float(mt.group(1))

                    idx = bisect.bisect_left(truth_times, t)
                    if idx >= len(truth_poses):
                        idx = len(truth_poses) - 1
                    tp = truth_poses[idx]
                    if abs(tp["wall_time"] - t) > 1.0:
                        continue

                    tx, ty, tyaw = tp["x"], tp["y"], tp["yaw"]
                    tr = int(round(ty / (PITCH_MM / 1000.0)))
                    tc = int(round(tx / (PITCH_MM / 1000.0)))
                    norm_yaw = (tyaw + math.pi * 2) % (math.pi * 2)
                    if norm_yaw < math.pi * 0.25 or norm_yaw >= math.pi * 1.75:
                        th = 1
                    elif math.pi * 0.25 <= norm_yaw < math.pi * 0.75:
                        th = 0
                    elif math.pi * 0.75 <= norm_yaw < math.pi * 1.25:
                        th = 3
                    else:
                        th = 2

                    l_idx = bisect.bisect_left(look_times, t)
                    cand_looks = []
                    if l_idx < len(run_looks):
                        cand_looks.append(run_looks[l_idx])
                    if l_idx > 0:
                        cand_looks.append(run_looks[l_idx - 1])
                    if not cand_looks:
                        continue

                    best_look = min(cand_looks, key=lambda c: abs(c["t"] - t))
                    if abs(best_look["t"] - t) > 1.5:
                        continue

                    recovery_steps.append({
                        "seed": seed_val,
                        "batch": b,
                        "run": s,
                        "t": t,
                        "cells": cells,
                        "rows": rows,
                        "cols": cols,
                        "truth_state": (tr, tc, th),
                        "look": best_look,
                    })

    return recovery_steps

def score_step(evaluator: AcousticTreeEvaluator, ev: dict, weights: list) -> dict:
    cells = ev["cells"]
    rows, cols = ev["rows"], ev["cols"]
    truth_state = ev["truth_state"]
    look = ev["look"]
    f_mm, l_mm, r_mm = look["raw_f_mm"], look["raw_l_mm"], look["raw_r_mm"]

    p_ml = evaluator.predict_proba(look["features"], use_calibration=True)
    p_w, p_o, p_g = p_ml["WALL"], p_ml["OPEN"], p_ml["GRAZE"]

    state_scores = {w: [] for w in weights}
    states_list = []
    for r_i in range(rows):
        for c_i in range(cols):
            for h_i in range(4):
                states_list.append((r_i, c_i, h_i))
                f_wall = cells[r_i][c_i].get(DIR_NAMES[h_i], True)
                l_wall = cells[r_i][c_i].get(DIR_NAMES[(h_i - 1) % 4], True)
                r_wall = cells[r_i][c_i].get(DIR_NAMES[(h_i + 1) % 4], True)

                l_rule_f = rule_channel_likelihood(f_wall, f_mm)
                l_rule_l = rule_channel_likelihood(l_wall, l_mm)
                l_rule_r = rule_channel_likelihood(r_wall, r_mm)
                l_ml_f = max(p_w if f_wall else (p_o + p_g), 1e-4)

                for w in weights:
                    l_blend_f = (1.0 - w) * l_rule_f + w * l_ml_f
                    state_scores[w].append(l_blend_f * l_rule_l * l_rule_r)

    ranks = {}
    if truth_state in states_list:
        t_idx = states_list.index(truth_state)
        for w in weights:
            t_score = state_scores[w][t_idx]
            rank = 1 + sum(1 for sc in state_scores[w] if sc > t_score)
            ranks[w] = rank
    return ranks

def run_evaluation():
    print(f"Loading dataset from {DATA_PATH}...")
    all_records = []
    with open(DATA_PATH, "r") as f:
        for line in f:
            all_records.append(json.loads(line))

    evaluator_v1 = AcousticTreeEvaluator(MODEL_PATH)
    meta = evaluator_v1.metadata
    test_seeds = set(meta.get("test_seeds", [495787, 891285]))

    print("Gathering recovery observation steps...")
    recovery_steps = extract_all_recovery_steps(all_records)
    print(f"Total recovery steps gathered: {len(recovery_steps)}")

    weights = [0.0, 0.25, 0.50, 0.75, 1.0]

    # Regime 1: Exported acoustic_v1.json on its held-out test seeds
    v1_ranks = {w: [] for w in weights}
    test_steps = [ev for ev in recovery_steps if ev["seed"] in test_seeds]
    for ev in test_steps:
        step_ranks = score_step(evaluator_v1, ev, weights)
        for w in weights:
            if w in step_ranks:
                v1_ranks[w].append(step_ranks[w])

    # Regime 2: Full Leave-One-Seed-Out across all 193 recovery steps
    print("Training Leave-One-Seed-Out (LOSO) models across all seeds...")
    loso_evaluators = {}
    import lightgbm as lgb
    unique_seeds = sorted(set(ev["seed"] for ev in recovery_steps))
    for ex_seed in unique_seeds:
        train_data = [r for r in all_records if r["seed"] != ex_seed]
        X_tr = np.array([r["features"] for r in train_data])
        y_tr = np.array([CLASS_TO_IDX[r["label"]] for r in train_data])
        clf = lgb.LGBMClassifier(
            objective="multiclass", num_class=3, n_estimators=60, learning_rate=0.05,
            num_leaves=15, max_depth=4, min_child_samples=20, class_weight="balanced",
            random_state=42, n_jobs=1, verbose=-1
        )
        clf.fit(X_tr, y_tr)
        dump = clf.booster_.dump_model()
        dump["metadata"] = {"calibration": {"temperature": 1.17}}
        loso_evaluators[ex_seed] = AcousticTreeEvaluator(dump)

    loso_ranks = {w: [] for w in weights}
    for ev in recovery_steps:
        s_evaluator = loso_evaluators[ev["seed"]]
        step_ranks = score_step(s_evaluator, ev, weights)
        for w in weights:
            if w in step_ranks:
                loso_ranks[w].append(step_ranks[w])

    def summarize_ranks(ranks_dict):
        summary = {}
        for w in weights:
            arr = np.array(ranks_dict[w], dtype=np.float64)
            top1 = float(np.mean(arr == 1))
            top3 = float(np.mean(arr <= 3))
            mr = float(np.mean(arr))
            mrr = float(np.mean(1.0 / arr))
            summary[str(w)] = {
                "w": w,
                "top1": round(top1, 4),
                "top3": round(top3, 4),
                "mean_rank": round(mr, 4),
                "mrr": round(mrr, 4),
                "n_steps": len(arr),
            }
        return summary

    v1_summary = summarize_ranks(v1_ranks)
    loso_summary = summarize_ranks(loso_ranks)

    print("\n" + "=" * 88)
    print(f"REGIME 1: ACOUSTIC_V1 ON HELD-OUT TEST SEEDS 495787, 891285 ({len(v1_ranks[0.0])} steps)")
    print("=" * 88)
    print(f"{'Weight w':<15} | {'Top-1 Accuracy':<16} | {'Top-3 Accuracy':<16} | {'Mean Rank':<12} | {'MRR':<10}")
    print("-" * 88)
    for w in weights:
        res = v1_summary[str(w)]
        lbl = f"w={w:.2f}" + (" (Rules)" if w == 0.0 else (" (Pure ML)" if w == 1.0 else ""))
        print(f"{lbl:<15} | {res['top1']*100:<15.1f}% | {res['top3']*100:<15.1f}% | {res['mean_rank']:<12.2f} | {res['mrr']:<10.4f}")
    print("=" * 88)

    print("\n" + "=" * 88)
    print(f"REGIME 2: FULL LEAVE-ONE-SEED-OUT (LOSO) ACROSS ALL SEEDS ({len(loso_ranks[0.0])} steps)")
    print("=" * 88)
    print(f"{'Weight w':<15} | {'Top-1 Accuracy':<16} | {'Top-3 Accuracy':<16} | {'Mean Rank':<12} | {'MRR':<10}")
    print("-" * 88)
    for w in weights:
        res = loso_summary[str(w)]
        lbl = f"w={w:.2f}" + (" (Rules)" if w == 0.0 else (" (Pure ML)" if w == 1.0 else ""))
        print(f"{lbl:<15} | {res['top1']*100:<15.1f}% | {res['top3']*100:<15.1f}% | {res['mean_rank']:<12.2f} | {res['mrr']:<10.4f}")
    print("=" * 88)

    recommended_w = 0.50
    print(f"\nRecommended Blend Weight: w = {recommended_w} (Conservative balanced blend with physical rules)")

    out_data = {
        "model_path": MODEL_PATH,
        "acoustic_v1_heldout": v1_summary,
        "loso_all_seeds": loso_summary,
        "recommended_w": recommended_w,
    }
    with open(RESULTS_PATH, "w") as f:
        json.dump(out_data, f, indent=2)
    print(f"Results saved to {RESULTS_PATH}")

    return out_data

if __name__ == "__main__":
    run_evaluation()
