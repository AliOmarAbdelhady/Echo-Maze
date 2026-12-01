#!/usr/bin/env python3
"""
EchoMaze ML Phase 1 - Acoustic Likelihood Dataset Builder
Path: ml/acoustic/build_dataset.py

Constructs a reproducible stationary look dataset from logs/soak/heldout-scan/batch-*.
Extracts features strictly available online to the ROS 2 brain at stationary look time.
No feature requires ground truth.

Features and online brain variables:
1.  f_mm: Front sonar distance in mm (float).
    Brain variable: obs.front_state[1] if obs.front_state[0] == "echo" else 2500.0.
2.  l_mm: Left sonar distance in mm (float).
    Brain variable: obs.side_mm[0] if obs.side_mm[0] is not None else 1500.0.
3.  r_mm: Right sonar distance in mm (float).
    Brain variable: obs.side_mm[1] if obs.side_mm[1] is not None else 1500.0.
4.  f_blind: Front sonar blind flag (1.0 = blind/none, 0.0 = valid echo).
    Brain variable: 1.0 if obs.front_state is None or obs.front_state[0] == "blind" else 0.0.
5.  l_blind: Left sonar blind flag (1.0 = blind/none, 0.0 = valid echo).
    Brain variable: 1.0 if obs.side_mm[0] is None else 0.0.
6.  r_blind: Right sonar blind flag (1.0 = blind/none, 0.0 = valid echo).
    Brain variable: 1.0 if obs.side_mm[1] is None else 0.0.
7.  fw_wall_f: Firmware front wall bit (0.0 or 1.0).
    Brain variable: 1.0 if (msg.walls & 0x02) or obs.walls.get("F") is True else 0.0.
8.  fw_wall_l: Firmware left wall bit (0.0 or 1.0).
    Brain variable: 1.0 if (msg.walls & 0x01) or obs.walls.get("L") is True else 0.0.
9.  fw_wall_r: Firmware right wall bit (0.0 or 1.0).
    Brain variable: 1.0 if (msg.walls & 0x04) or obs.walls.get("R") is True else 0.0.
10. since_age_s: Stationary sample window duration (seconds).
    Brain variable: since_age_s (time.monotonic() - since in brain_node.py).
11. front_samples: Total front range samples received in window.
    Brain variable: front_samples parameter in format_look.
12. front_valid: Valid front range samples received in window.
    Brain variable: front_valid parameter in format_look.
13. front_valid_ratio: Ratio of valid samples (front_valid / max(1, front_samples)).
    Brain variable: derived from front_valid and front_samples.
14. min_side_mm: Minimum side range (min(l_mm, r_mm)).
    Brain variable: min(obs.side_mm[0] or 1500.0, obs.side_mm[1] or 1500.0).
15. side_corridor: Lateral corridor indicator (1.0 if min_side_mm <= 150.0 else 0.0).
    Brain variable: derived from obs.side_mm.
16. side_diff_mm: Lateral differential (l_mm - r_mm) if both valid else 0.0.
    Brain variable: derived from obs.side_mm.

Ground Truth Label (from maze-truth.json & truth-40hz.jsonl):
- "WALL": true wall immediately ahead at cell boundary.
- "GRAZE": corridor open ahead, but front echo <= 650 mm while nominal distance to end wall > 650 mm.
- "OPEN": corridor open ahead without grazing (front echo > 650 mm, or blind, or end wall <= 650 mm).
"""

import os
import sys
import json
import bisect
import re
import math
import hashlib
from collections import Counter, defaultdict

_ROOT = os.environ.get("ECHOMAZE_ROOT", os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
SOAK_DIR = os.path.join(_ROOT, "logs/soak/heldout-scan")
OUTPUT_DIR = os.path.join(_ROOT, "ml/acoustic/data")
PITCH_MM = 365.0

DIRECTION_DELTAS = [
    (1, 0),   # 0: NORTH (+row, +y)
    (0, 1),   # 1: EAST  (+col, +x)
    (-1, 0),  # 2: SOUTH (-row, -y)
    (0, -1),  # 3: WEST  (-col, -x)
]
DIR_NAMES = ["north", "east", "south", "west"]

FEATURE_NAMES = [
    "f_mm",
    "l_mm",
    "r_mm",
    "f_blind",
    "l_blind",
    "r_blind",
    "fw_wall_f",
    "fw_wall_l",
    "fw_wall_r",
    "since_age_s",
    "front_samples",
    "front_valid",
    "front_valid_ratio",
    "min_side_mm",
    "side_corridor",
    "side_diff_mm",
]

CLASS_NAMES = ["WALL", "OPEN", "GRAZE"]

LOOK_REGEX = re.compile(
    r"\[INFO\] \[(\d+\.\d+)\] \[echomaze_brain_node\]: \[SCAN LOOK\] fw_walls=(0x[0-9a-fA-F]+) "
    r"walls L=([?Wo]) F=([?Wo]) R=([?Wo]) front=([^\s]+) left=([^\s]+) right=([^\s]+) "
    r"since_age=(\d+\.\d+)s front_samples=(\d+) \(valid (\d+)\)"
)

def parse_num_echo(s):
    if not s or s in ("none", "blind", "?"):
        return None
    m = re.search(r"(\d+(?:\.\d+)?)mm", s)
    return float(m.group(1)) if m else None

def raycast_front(cells, rows, cols, r, c, h):
    dr, dc = DIRECTION_DELTAS[h]
    curr_r, curr_c = r, c
    open_cells = 0
    while True:
        if not (0 <= curr_r < rows and 0 <= curr_c < cols):
            break
        wall_in_dir = cells[curr_r][curr_c].get(DIR_NAMES[h], True)
        if wall_in_dir:
            break
        next_r, next_c = curr_r + dr, curr_c + dc
        if not (0 <= next_r < rows and 0 <= next_c < cols):
            break
        open_cells += 1
        curr_r, curr_c = next_r, next_c
    return open_cells, 61.0 + open_cells * PITCH_MM

def build_dataset():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    batches = sorted([d for d in os.listdir(SOAK_DIR) if d.startswith("batch-")])
    print(f"Scanning {len(batches)} batches in {SOAK_DIR}...")

    seen_runs = set()
    records = []
    skipped_duplicates = 0
    runs_by_seed = defaultdict(int)

    for b in batches:
        bp = os.path.join(SOAK_DIR, b)
        for s in sorted(os.listdir(bp)):
            sp = os.path.join(bp, s)
            mf = os.path.join(sp, "maze-truth.json")
            tf = os.path.join(sp, "truth-40hz.jsonl")
            lf = os.path.join(sp, "stack_logs", "echomaze_brain.log")

            if not (os.path.exists(mf) and os.path.exists(tf) and os.path.exists(lf)):
                continue

            # Dedupe identical logs across replay batches
            with open(lf, "rb") as f_log:
                log_head = f_log.read(1024)
            log_size = os.path.getsize(lf)
            run_signature = (log_size, hashlib.sha256(log_head).hexdigest())

            if run_signature in seen_runs:
                skipped_duplicates += 1
                continue
            seen_runs.add(run_signature)

            # Read maze truth
            try:
                with open(mf, "r") as f:
                    m_data = json.load(f)
                    cells = m_data.get("cells", [])
                    meta = m_data.get("metadata", {})
                    rows = meta.get("rows", 4)
                    cols = meta.get("cols", 4)
                    seed = meta.get("seed")
            except Exception:
                continue

            if seed is None:
                m_seed = re.search(r"seed(\d+)", s)
                if m_seed:
                    seed = int(m_seed.group(1))

            # Read 40 Hz truth trajectory
            truth_poses = []
            try:
                with open(tf, "r") as f:
                    for line in f:
                        line = line.strip()
                        if line:
                            truth_poses.append(json.loads(line))
            except Exception:
                continue

            if not truth_poses:
                continue

            truth_times = [p["wall_time"] for p in truth_poses]
            runs_by_seed[seed] += 1

            # Read brain node look logs
            with open(lf, "r", errors="ignore") as f:
                for line in f:
                    m = LOOK_REGEX.search(line)
                    if not m:
                        continue

                    t = float(m.group(1))
                    fw_walls = int(m.group(2), 16)
                    wl, wf, wr = m.group(3), m.group(4), m.group(5)
                    f_str, l_str, r_str = m.group(6), m.group(7), m.group(8)
                    since_age_s = float(m.group(9))
                    front_samples = int(m.group(10))
                    front_valid = int(m.group(11))

                    f_mm_val = parse_num_echo(f_str)
                    l_mm_val = parse_num_echo(l_str)
                    r_mm_val = parse_num_echo(r_str)

                    # Match truth pose within 0.5s
                    idx = bisect.bisect_left(truth_times, t)
                    if idx >= len(truth_poses):
                        idx = len(truth_poses) - 1
                    tp = truth_poses[idx]
                    if abs(tp["wall_time"] - t) > 0.5:
                        continue

                    tx, ty, tyaw = tp["x"], tp["y"], tp["yaw"]
                    tr = int(round(ty / (PITCH_MM / 1000.0)))
                    tc = int(round(tx / (PITCH_MM / 1000.0)))

                    # Cardinal heading: 0=N, 1=E, 2=S, 3=W
                    norm_yaw = (tyaw + math.pi * 2) % (math.pi * 2)
                    if norm_yaw < math.pi * 0.25 or norm_yaw >= math.pi * 1.75:
                        th = 1  # EAST
                    elif math.pi * 0.25 <= norm_yaw < math.pi * 0.75:
                        th = 0  # NORTH
                    elif math.pi * 0.75 <= norm_yaw < math.pi * 1.25:
                        th = 3  # WEST
                    else:
                        th = 2  # SOUTH

                    if not (0 <= tr < rows and 0 <= tc < cols):
                        continue

                    # Ground truth labels
                    f_wall = cells[tr][tc].get(DIR_NAMES[th], True)
                    open_cells, nom_front_dist = raycast_front(cells, rows, cols, tr, tc, th)

                    if f_wall:
                        label = "WALL"
                    else:
                        if f_mm_val is not None and f_mm_val <= 650.0 and nom_front_dist > 650.0:
                            label = "GRAZE"
                        else:
                            label = "OPEN"

                    # Online features strictly available to the brain
                    f_mm = f_mm_val if f_mm_val is not None else 2500.0
                    l_mm = l_mm_val if l_mm_val is not None else 1500.0
                    r_mm = r_mm_val if r_mm_val is not None else 1500.0
                    f_blind = 1.0 if f_mm_val is None else 0.0
                    l_blind = 1.0 if l_mm_val is None else 0.0
                    r_blind = 1.0 if r_mm_val is None else 0.0
                    fw_wall_f = 1.0 if (fw_walls & 0x02) else 0.0
                    fw_wall_l = 1.0 if (fw_walls & 0x01) else 0.0
                    fw_wall_r = 1.0 if (fw_walls & 0x04) else 0.0
                    front_valid_ratio = float(front_valid) / max(1, front_samples)
                    min_side_mm = min(l_mm, r_mm)
                    side_corridor = 1.0 if min_side_mm <= 150.0 else 0.0
                    side_diff_mm = (l_mm - r_mm) if (not l_blind and not r_blind) else 0.0

                    features = [
                        f_mm,
                        l_mm,
                        r_mm,
                        f_blind,
                        l_blind,
                        r_blind,
                        fw_wall_f,
                        fw_wall_l,
                        fw_wall_r,
                        since_age_s,
                        float(front_samples),
                        float(front_valid),
                        front_valid_ratio,
                        min_side_mm,
                        side_corridor,
                        side_diff_mm,
                    ]

                    rec = {
                        "seed": seed,
                        "batch": b,
                        "run": s,
                        "t": t,
                        "features": features,
                        "label": label,
                        # Metadata for localizer ranking replay & sanity checking:
                        "tr": tr,
                        "tc": tc,
                        "th": th,
                        "f_wall": f_wall,
                        "nom_front_dist": nom_front_dist,
                        "raw_f_mm": f_mm_val,
                        "raw_l_mm": l_mm_val,
                        "raw_r_mm": r_mm_val,
                        "fw_walls": fw_walls,
                    }
                    records.append(rec)

    print(f"Extraction summary:")
    print(f"  Total unique runs: {len(seen_runs)} (deduped {skipped_duplicates} duplicate runs)")
    print(f"  Total stationary looks extracted: {len(records)}")
    counts = Counter(r["label"] for r in records)
    print(f"  Class distribution: {counts}")
    print(f"  Distinct seeds: {len(runs_by_seed)}")

    # Write output JSONL
    out_path = os.path.join(OUTPUT_DIR, "acoustic_looks.jsonl")
    with open(out_path, "w") as f:
        for r in records:
            f.write(json.dumps(r) + "\n")

    # Write metadata JSON
    sha = hashlib.sha256(open(out_path, "rb").read()).hexdigest()
    meta_path = os.path.join(OUTPUT_DIR, "dataset_meta.json")
    meta_info = {
        "dataset_file": "acoustic_looks.jsonl",
        "sha256": sha,
        "total_records": len(records),
        "class_counts": counts,
        "feature_names": FEATURE_NAMES,
        "class_names": CLASS_NAMES,
        "distinct_seeds": sorted([s for s in runs_by_seed.keys() if s is not None]),
    }
    with open(meta_path, "w") as f:
        json.dump(meta_info, f, indent=2)

    print(f"Dataset written to {out_path} (SHA-256: {sha})")
    print(f"Metadata written to {meta_path}")
    return out_path, sha

if __name__ == "__main__":
    build_dataset()
