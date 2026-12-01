#!/usr/bin/env python3
"""
EchoMaze L2a: build the maze-completion dataset.

Every training mask is a real scan in progress. A maze comes from the soak-test generator
(tools/gen_maze_world.py, the one behind logs/soak/heldout-scan), the real ScanExplorer scans it
in the pure-Python grid simulator (ml/frontier/grid_sim.py), and the partial map is snapshotted
at random moments on the way. The label of each still-UNKNOWN internal edge is the truth.

Split BY MAZE SEED, so no maze (and no snapshot of it) is in two splits:

    seed % 10 in 0..7  -> train      8 / 8
    seed % 10 == 8     -> validation (calibration, early stopping, rules constants)
    seed % 10 == 9     -> test       (reported once, never used for any choice)

Output:  ml/completion/data/completion_edges.npz  +  dataset_meta.json

    X        float32  (rows, 45)   features, see completion_eval.FEATURE_NAMES
    y        uint8    (rows,)      1 = the edge is OPEN in the truth
    category uint8    (rows,)      0 adjacent to the explored region, 1 one step behind it, 2 deeper
    edge     int32    (rows, 3)    (r, c, 0 = NORTH / 1 = EAST) of the edge, from the lower / left cell
    maze_id  int32    (rows,)      index of the maze in the build order
    maze     int32    (mazes, 3)   rows, cols, loops x 100, per maze
    split    uint8    (mazes,)     0 train, 1 validation, 2 test
"""

from __future__ import annotations

import argparse
import json
import random
import sys
import time
from multiprocessing import Pool
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
for path in (REPO_ROOT / "ml" / "completion", REPO_ROOT / "ml" / "frontier", REPO_ROOT / "ros2_ws" / "src" / "echomaze_brain",
             REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import completion_eval as ce                       # noqa: E402  (the very code inference uses)
import grid_sim as gs                              # noqa: E402
from echomaze_brain.core.types import Direction, WallState  # noqa: E402

DATA_DIR = HERE / "data"
# Square 4x4 .. 8x8 and the non-square shapes of the soak matrix, plus larger mazes (the brain accepts
# up to 16x16) so the model is not tied to the sizes it is tested on.
SHAPES = ((4, 4), (5, 5), (6, 6), (8, 8), (4, 6), (6, 4), (5, 7), (7, 5), (6, 8), (8, 6),
          (10, 10), (5, 9), (9, 5), (12, 12), (7, 8), (8, 7))
# The soak matrix uses 0.0 and 0.3; the default sim world uses 0.15. The others are for robustness.
LOOPS = (0.0, 0.3, 0.15, 0.1, 0.45, 0.0, 0.3, 0.2)
SNAPSHOTS_PER_MAZE = 2.2
MAX_SNAPSHOTS = 3


def split_of(seed: int) -> int:
    """By maze seed: 0 train, 1 validation, 2 test."""
    remainder = seed % 10
    return 0 if remainder <= 7 else (1 if remainder == 8 else 2)


def make_mazes(count: int, seed: int) -> List[Tuple[int, int, int, float, int]]:
    """``(rows, cols, maze_seed, loops, start_index)`` with unique seeds, shapes and loops round-robin."""
    rng = random.Random(seed)
    used, specs = set(), []
    while len(specs) < count:
        maze_seed = rng.randrange(1, 10_000_000)
        if maze_seed in used:
            continue
        used.add(maze_seed)
        rows, cols = SHAPES[len(specs) % len(SHAPES)]
        specs.append((rows, cols, maze_seed, LOOPS[len(specs) % len(LOOPS)], rng.randrange(rows * cols)))
    return specs


def _category(ctx: ce.MapContext, start: Tuple[int, int], r: int, c: int, label: str) -> int:
    """How far the edge is from the explored region (the cells the scan can already drive to)."""
    reachable = {start}
    queue = [start]
    while queue:
        cell = queue.pop()
        for direction in ce._DIRS:
            if ctx.state(cell[0], cell[1], direction) == WallState.OPEN:
                neighbour = (cell[0] + direction.delta[0], cell[1] + direction.delta[1])
                if neighbour not in reachable:
                    reachable.add(neighbour)
                    queue.append(neighbour)
    dr, dc = ce._BY_LABEL[label].delta
    ends = ((r, c), (r + dr, c + dc))
    if any(end in reachable for end in ends):
        return 0
    for end in ends:
        for direction in ce._DIRS:
            if (end[0] + direction.delta[0], end[1] + direction.delta[1]) in reachable:
                return 1
    return 2


def build_one(spec: Tuple[int, int, int, float, int]) -> Dict[str, Any]:
    """Scan one maze with the real explorer and return the rows of its snapshots."""
    rows, cols, seed, loops, start_index = spec
    maze = gs.sample_maze(spec)
    truth, start = maze["truth"], maze["start"]
    rng = random.Random(seed * 7919 + 13)
    chance = min(0.9, SNAPSHOTS_PER_MAZE / max(4.0, 1.3 * rows * cols))     # ~2.2 snapshots per scan
    snapshots: List[Tuple[Any, int]] = []

    def on_step(scan, pose, result, event):
        if event == "fwd" and len(snapshots) < MAX_SNAPSHOTS and rng.random() < chance:
            snapshots.append((scan.map.copy(), result.primitives))

    outcome = gs.run_scan(truth, start, maze["heading"], on_step=on_step)
    if not outcome.completed:
        return {"rows": [], "maze": None, "completed": False}

    out = []
    for snapshot, step in snapshots:
        ctx = ce.MapContext(snapshot)
        keys, features = ce.feature_rows(ctx)
        for key, row in zip(keys, features):
            r, c, label = key
            direction = ce._BY_LABEL[label]
            out.append((
                row,
                int(truth.get_wall_state(r, c, direction) == WallState.OPEN),
                _category(ctx, start, r, c, label),
                (r, c, 0 if label == "N" else 1),
                step,
            ))
    return {"rows": out, "maze": (rows, cols, int(round(loops * 100))), "completed": True}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--n-mazes", type=int, default=8000)
    parser.add_argument("--seed", type=int, default=20261123, help="seed of the maze list (each maze has its own seed)")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--out", type=Path, default=DATA_DIR / "completion_edges.npz")
    args = parser.parse_args()

    specs = make_mazes(args.n_mazes, args.seed)
    began = time.time()
    rows_all: List[Any] = []
    mazes: List[Any] = []
    ids: List[int] = []
    incomplete = 0
    with Pool(args.jobs) as pool:
        for index, result in enumerate(pool.imap(build_one, specs, chunksize=16)):
            if not result["completed"]:
                incomplete += 1
                mazes.append(result["maze"])
                continue
            mazes.append(result["maze"])
            for row, label, category, edge, step in result["rows"]:
                rows_all.append((row, label, category, edge, index, step))
            if (index + 1) % 500 == 0:
                print(f"  {index + 1}/{len(specs)} mazes, {len(rows_all)} edges, {time.time() - began:.0f}s", flush=True)

    X = np.array([row[0] for row in rows_all], dtype=np.float32)
    y = np.array([row[1] for row in rows_all], dtype=np.uint8)
    category = np.array([row[2] for row in rows_all], dtype=np.uint8)
    edge = np.array([row[3] for row in rows_all], dtype=np.int32)
    maze_id = np.array([row[4] for row in rows_all], dtype=np.int32)
    maze_meta = np.array(mazes, dtype=np.int32)
    split = np.array([split_of(spec[2]) for spec in specs], dtype=np.uint8)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out, X=X, y=y, category=category, edge=edge, maze_id=maze_id,
                        maze=maze_meta, split=split, seeds=np.array([spec[2] for spec in specs], dtype=np.int64))

    meta = {
        "n_mazes": len(specs),
        "n_edges": int(len(y)),
        "n_incomplete_scans": incomplete,
        "mazes_per_split": {name: int((split == code).sum()) for code, name in enumerate(("train", "val", "test"))},
        "edges_per_split": {name: int(np.isin(maze_id, np.flatnonzero(split == code)).sum())
                            for code, name in enumerate(("train", "val", "test"))},
        "open_rate": float(y.mean()),
        "feature_names": list(ce.FEATURE_NAMES),
        "shapes": [list(shape) for shape in SHAPES],
        "loop_fractions": list(LOOPS),
        "split_rule": "seed % 10: 0..7 train, 8 validation, 9 test",
        "list_seed": args.seed,
        "snapshots_per_maze": SNAPSHOTS_PER_MAZE,
        "seconds": round(time.time() - began, 1),
        "category_names": ["adjacent", "ring1", "deep"],
    }
    with open(args.out.with_name("dataset_meta.json"), "w", encoding="utf-8") as handle:
        json.dump(meta, handle, indent=2)
    print(json.dumps({key: meta[key] for key in ("n_mazes", "n_edges", "n_incomplete_scans", "mazes_per_split",
                                                   "edges_per_split", "open_rate", "seconds")}, indent=1))


if __name__ == "__main__":
    main()
