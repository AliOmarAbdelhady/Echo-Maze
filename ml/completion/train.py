#!/usr/bin/env python3
"""
EchoMaze L2a: train the maze-completion prior, calibrate it, export it, prove parity.

Reads data/completion_edges.npz (build_dataset.py), splits BY MAZE (already recorded per maze
in the ``split`` column: 0 train / 1 validation / 2 test - no maze is in two splits), trains a
small LightGBM binary classifier on the train edges with early stopping on the validation
edges, fits an isotonic calibration on the validation raw scores, and exports
models/completion_v1.json in the exact shape completion_eval.CompletionPrior reads.

It then reports the test metrics of all three priors - the "UNKNOWN = 0.5" uniform prior, the
rules prior (re-derived exactly from the stored features) and the learned prior - and runs the
parity test: the pure-Python tree walker must reproduce LightGBM's raw scores and the
calibrated probabilities to machine precision on held-out test edges.

Usage (ML venv from ml/requirements.txt, n_jobs <= 2, no docker running):
    .venv-ml/bin/python ml/completion/train.py
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
for path in (HERE, HERE.parents[1] / "ros2_ws" / "src" / "echomaze_brain"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import completion_eval as ce  # noqa: E402  (parity is proven against the very evaluator the brain would use)

DATA_PATH = HERE / "data" / "completion_edges.npz"
META_PATH = HERE / "data" / "dataset_meta.json"
MODELS_DIR = HERE / "models"
EXPORT_PATH = MODELS_DIR / "completion_v1.json"
METRICS_PATH = MODELS_DIR / "test_metrics.json"
SIZE_BUDGET_BYTES = 700 * 1024        # keep the JSON a small, auditable artifact
PARITY_ROWS = 3000

# (num_leaves, max_depth, min_child_samples, learning_rate, n_estimators): small trees on purpose -
# the evaluator walks them in pure Python inside the scan loop.
CONFIGS = (
    {"num_leaves": 15, "max_depth": 4, "min_child_samples": 40, "learning_rate": 0.06, "n_estimators": 250},
    {"num_leaves": 31, "max_depth": 5, "min_child_samples": 30, "learning_rate": 0.06, "n_estimators": 300},
    {"num_leaves": 63, "max_depth": 6, "min_child_samples": 30, "learning_rate": 0.05, "n_estimators": 400},
)


def check_load_rule() -> None:
    """Same rule as ml/acoustic: training stays at n_jobs <= 2 while docker containers run."""
    try:
        result = subprocess.run(["docker", "ps", "-q"], capture_output=True, text=True)
        if result.stdout.strip():
            print("Note: docker containers running - keeping training light (n_jobs=2).")
    except Exception:
        pass


# --- metrics ------------------------------------------------------------------------------------

def brier(p: np.ndarray, y: np.ndarray) -> float:
    return float(np.mean((p - y) ** 2))


def nll(p: np.ndarray, y: np.ndarray, eps: float = 1e-15) -> float:
    return float(-np.mean(np.log(np.clip(p, eps, 1.0 - eps)[y.astype(bool)])))


def accuracy(p: np.ndarray, y: np.ndarray) -> float:
    return float(np.mean((p >= 0.5).astype(int) == y))


def all_metrics(p: np.ndarray, y: np.ndarray) -> Dict[str, float]:
    order = np.argsort(p)
    ranks = np.empty(len(p), dtype=float)
    ranks[order] = np.arange(1, len(p) + 1)
    pos, neg = int(y.sum()), int((1 - y).sum())
    # AUC = (sum of ranks of positives - n_pos*(n_pos+1)/2) / (n_pos * n_neg), tie-safe via average ranks
    auc = float((ranks[y == 1].sum() - pos * (pos + 1) / 2.0) / (pos * neg)) if pos and neg else float("nan")
    return {"auc": round(auc, 4), "brier": round(brier(p, y), 4), "nll": round(nll(p, y), 4),
            "accuracy": round(accuracy(p, y), 4), "n": int(len(p))}


# --- the rules prior, re-derived from the stored features ---------------------------------------

def rules_from_features(X: np.ndarray) -> np.ndarray:
    """The rules prior of completion_eval, evaluated from the feature rows themselves.

    Every ingredient is an exact integer stored as a small float (rows/16, cells/256, fractions
    of the internal edge count), so rounding recovers the build-time values; ``forced_open`` and
    ``same_comp`` are stored exactly. This keeps the baseline honest without rebuilding the maps.
    """
    idx = ce.FEATURE_INDEX
    rows = np.round(X[:, idx["rows_n"]] * 16.0).astype(np.int64)
    cols = np.round(X[:, idx["cols_n"]] * 16.0).astype(np.int64)
    cells = np.round(X[:, idx["cells_n"]] * 256.0).astype(np.int64)
    internal = np.maximum(1, 2 * cells - rows - cols)
    open_internal = np.round(X[:, idx["open_frac_internal"]] * internal).astype(np.int64)
    known_internal = np.round(X[:, idx["frac_known_edges"]] * internal).astype(np.int64)
    unknown_internal = internal - known_internal
    budget = (cells - 1.0 - open_internal) / np.maximum(1.0, unknown_internal.astype(float))
    forced = X[:, idx["forced_open"]] >= 0.5
    cycle = X[:, idx["same_comp"]] >= 0.5
    p = np.clip(budget, ce.RULES_DEFAULTS["floor"], ce.RULES_DEFAULTS["ceiling"])
    p[cycle] = ce.RULES_DEFAULTS["p_cycle"]
    p[forced] = ce.RULES_DEFAULTS["p_forced"]
    return p


# --- the export: only what the pure-Python walker reads -----------------------------------------

def slim_tree(node: Dict[str, Any]) -> Dict[str, Any]:
    """Keep only the fields the pure-Python walker reads (LightGBM's dump also carries gains,
    weights and counts per node - ~5x the size - which the brain has no use for)."""
    if "leaf_value" in node:
        return {"leaf_value": node["leaf_value"]}
    return {"split_feature": node["split_feature"], "threshold": node["threshold"],
            "decision_type": node.get("decision_type", "<="),
            "left_child": slim_tree(node["left_child"]), "right_child": slim_tree(node["right_child"])}


def slim_dump(dump: Dict[str, Any], num_iteration: int) -> Dict[str, Any]:
    return {"max_feature_idx": dump["max_feature_idx"], "num_class": dump.get("num_class", 1),
            "tree_info": [{"tree_structure": slim_tree(t["tree_structure"])} for t in dump["tree_info"][:num_iteration]]}


# --- training -----------------------------------------------------------------------------------

def train_and_export() -> Dict[str, Any]:
    import lightgbm as lgb
    from sklearn.isotonic import IsotonicRegression

    check_load_rule()
    began = time.time()
    with open(META_PATH, "r", encoding="utf-8") as handle:
        dataset_meta = json.load(handle)
    blob = np.load(DATA_PATH)
    X, y, category, maze_id, split = (blob["X"], blob["y"], blob["category"], blob["maze_id"], blob["split"])
    maze_split = split[maze_id]                      # split of the maze each edge belongs to
    train, val, test = (maze_split == 0), (maze_split == 1), (maze_split == 2)
    print(f"{len(y)} edges from {len(split)} mazes: train {train.sum()} / val {val.sum()} / test {test.sum()}")

    lgb_train = lgb.Dataset(X[train], label=y[train])
    lgb_val = lgb.Dataset(X[val], label=y[val], reference=lgb_train)

    best: Tuple[float, Dict[str, Any], Any, int] = (float("inf"), {}, None, 0)
    for config in CONFIGS:
        params = {"objective": "binary", "metric": "binary_logloss", "seed": 42, "verbose": -1,
                  "feature_fraction": 0.9, "bagging_fraction": 0.9, "bagging_freq": 1,
                  "feature_pre_filter": False, "n_jobs": 2, **config}
        booster = lgb.train(params, lgb_train, num_boost_round=config["n_estimators"],
                            valid_sets=[lgb_val], callbacks=[lgb.early_stopping(60, verbose=False)])
        n_full = booster.num_trees()
        full_loss = booster.best_score["valid_0"]["binary_logloss"]
        # select on the model the size budget actually ships: the affordable prefix of each config
        full_dump = booster.dump_model(num_iteration=n_full)
        n_kept = n_full
        while n_kept > 20:
            if len(json.dumps(slim_dump(full_dump, n_kept), separators=(",", ":")).encode("utf-8")) + 4096 <= SIZE_BUDGET_BYTES:
                break
            n_kept = max(20, n_kept - max(1, n_kept // 8))
        kept_raw = booster.predict(X[val], raw_score=True, num_iteration=n_kept)
        kept_loss = float(np.mean(np.where(y[val] == 1, np.log1p(np.exp(-np.clip(kept_raw, -30, 30))),
                                           np.log1p(np.exp(np.clip(kept_raw, -30, 30))))))
        print(f"  {config['num_leaves']:>2} leaves / depth {config['max_depth']}: val logloss "
              f"{full_loss:.5f} at {n_full} trees -> {n_kept} trees in budget, val logloss {kept_loss:.5f}")
        if kept_loss < best[0]:
            best = (kept_loss, config, booster, n_kept)

    val_loss, config, booster, n_trees = best
    n_full = booster.num_trees()

    # Isotonic calibration on the kept prefix, fitted on the validation mazes (never on test).
    full_dump = booster.dump_model(num_iteration=n_full)
    val_raw_kept = booster.predict(X[val], raw_score=True, num_iteration=n_trees)
    isotonic = IsotonicRegression(y_min=0.01, y_max=0.99, out_of_bounds="clip")
    isotonic.fit(val_raw_kept, y[val])
    dump = slim_dump(full_dump, n_trees)
    dump["metadata"] = {
        "model_name": "completion_v1",
        "schema": ce.MODEL_SCHEMA,
        "created_at": datetime.now(timezone.utc).isoformat(),
        "dataset": {key: dataset_meta[key] for key in ("n_mazes", "n_edges", "open_rate", "split_rule", "list_seed")},
        "feature_names": list(ce.FEATURE_NAMES),
        "best_config": config,
        "n_trees": n_trees,
        "n_trees_full": n_full,
        "val_logloss": round(val_loss, 6),
        "calibration": {"type": "isotonic", "x_out": [float(v) for v in isotonic.X_thresholds_],
                        "y_out": [float(v) for v in isotonic.y_thresholds_]},
    }
    MODELS_DIR.mkdir(parents=True, exist_ok=True)
    with open(EXPORT_PATH, "w", encoding="utf-8") as handle:
        json.dump(dump, handle, separators=(",", ":"))
    size = os.path.getsize(EXPORT_PATH)
    print(f"exported {EXPORT_PATH.name}: {n_trees} of {n_full} trees, {size / 1024:.0f} KB")

    # --- test metrics: uniform, rules, learned (+ per category, the model must win where it matters) ---
    prior = ce.CompletionPrior.from_json(EXPORT_PATH)
    p_learned = np.array([prior.p_features(row) for row in X[test].astype(np.float64)])
    p_rules = rules_from_features(X[test])
    p_uniform = np.full(test.sum(), 0.5)
    y_test = y[test].astype(float)
    metrics = {
        "uniform": all_metrics(p_uniform, y_test),
        "rules": all_metrics(p_rules, y_test),
        "learned": all_metrics(p_learned, y_test),
        "brier_reduction_vs_uniform_pct": round(100.0 * (1.0 - brier(p_learned, y_test) / brier(p_uniform, y_test)), 1),
        "brier_reduction_vs_rules_pct": round(100.0 * (1.0 - brier(p_learned, y_test) / brier(p_rules, y_test)), 1),
        "by_category": {name: {
            "uniform": all_metrics(p_uniform[category[test] == code], y_test[category[test] == code]),
            "rules": all_metrics(p_rules[category[test] == code], y_test[category[test] == code]),
            "learned": all_metrics(p_learned[category[test] == code], y_test[category[test] == code]),
        } for code, name in enumerate(("adjacent", "ring1", "deep"))},
        "model_kb": round(size / 1024, 1),
        "n_trees": n_trees,
        "seconds": round(time.time() - began, 1),
    }
    with open(METRICS_PATH, "w", encoding="utf-8") as handle:
        json.dump(metrics, handle, indent=2)

    # --- parity: pure-Python walker vs LightGBM, raw scores and calibrated probabilities --------
    rng = np.random.default_rng(0)
    sample = rng.choice(np.flatnonzero(test), size=min(PARITY_ROWS, int(test.sum())), replace=False)
    x_sample = X[sample].astype(np.float64)   # the runtime feeds plain floats; parity measures the same thing
    lgb_raw = booster.predict(x_sample, raw_score=True, num_iteration=n_trees)
    pure_raw = np.array([prior.raw_score(row) for row in x_sample])
    lgb_cal = isotonic.predict(lgb_raw)
    pure_cal = np.array([prior.p_features(row) for row in x_sample])
    raw_diff, cal_diff = float(np.max(np.abs(lgb_raw - pure_raw))), float(np.max(np.abs(lgb_cal - pure_cal)))
    metrics["parity"] = {"max_abs_diff_raw": raw_diff, "max_abs_diff_calibrated": cal_diff, "rows": int(len(sample))}
    with open(METRICS_PATH, "w", encoding="utf-8") as handle:
        json.dump(metrics, handle, indent=2)
    assert raw_diff < 1e-9, f"raw parity failed: {raw_diff}"
    assert cal_diff < 1e-9, f"calibrated parity failed: {cal_diff}"
    assert size <= SIZE_BUDGET_BYTES, f"model {size} bytes over budget {SIZE_BUDGET_BYTES}"
    print(f"parity: max|d_raw|={raw_diff:.2e}, max|d_cal|={cal_diff:.2e} over {len(sample)} test edges - PASSED")

    print(f"\n{'prior':<10} {'AUC':>7} {'Brier':>7} {'NLL':>7} {'Acc@0.5':>8}   (test edges n={int(test.sum())})")
    for name in ("uniform", "rules", "learned"):
        m = metrics[name]
        print(f"{name:<10} {m['auc']:>7.4f} {m['brier']:>7.4f} {m['nll']:>7.4f} {m['accuracy']:>8.4f}")
    print(f"Brier error vs uniform prior: -{metrics['brier_reduction_vs_uniform_pct']}%  "
          f"(vs rules prior: -{metrics['brier_reduction_vs_rules_pct']}%)")
    return metrics


if __name__ == "__main__":
    train_and_export()
