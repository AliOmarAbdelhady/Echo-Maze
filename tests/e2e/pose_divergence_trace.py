#!/usr/bin/env python3
"""Write brain pose versus Gazebo truth at every changed /maze/state pose."""
from __future__ import annotations

import argparse
import csv
import json
import math
import signal
import subprocess
import time
from pathlib import Path
from typing import Optional

from modes_support import CONTAINER, WORLD, ROBOT, parse_dynamic_pose


def cardinal_heading(yaw: float) -> int:
    """Convert world yaw (north is +pi/2) to the brain's 0=N..3=W heading."""
    return round((math.pi / 2 - yaw) / (math.pi / 2)) % 4


def infer_primitive(previous: Optional[tuple[int, int, int]], current: tuple[int, int, int]) -> str:
    if previous is None:
        return "START"
    pr, pc, ph = previous
    row, col, heading = current
    if (pr, pc) != (row, col):
        count = abs(row - pr) + abs(col - pc)
        return f"FWD_CELL({count})" if count else "POSE_JUMP"
    delta = (heading - ph) % 4
    return {0: "STATE", 1: "TURN_R90", 2: "TURN_180", 3: "TURN_L90"}[delta]


def compare_poses(belief: dict, truth: dict, pitch: float) -> dict:
    truth_row, truth_col = round(truth["y"] / pitch), round(truth["x"] / pitch)
    truth_heading = cardinal_heading(truth["yaw"])
    heading_error = min((belief["heading"] - truth_heading) % 4,
                        (truth_heading - belief["heading"]) % 4) * 90
    return {
        "truth_row": truth_row,
        "truth_col": truth_col,
        "truth_heading": truth_heading,
        "heading_error_deg": heading_error,
        "cell_match": (belief["row"], belief["col"]) == (truth_row, truth_col),
        "heading_match": belief["heading"] == truth_heading,
        "diverged": (belief["row"], belief["col"]) != (truth_row, truth_col) or belief["heading"] != truth_heading,
        "center_error_m": math.hypot(
            truth["x"] - truth_col * pitch, truth["y"] - truth_row * pitch),
    }


def query_truth() -> dict:
    result = subprocess.run(
        ["docker", "exec", CONTAINER, "bash", "-lc",
         f"source /opt/ros/jazzy/setup.bash; timeout 5 gz topic -e -n 1 -t /world/{WORLD}/dynamic_pose/info"],
        text=True, capture_output=True, timeout=7,
    )
    pose = parse_dynamic_pose(result.stdout, ROBOT)
    if result.returncode or pose is None:
        raise RuntimeError(f"Gazebo pose query failed ({result.returncode}): {result.stderr[-300:]} {result.stdout[-300:]}")
    return pose


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", required=True)
    parser.add_argument("--maze-json", required=True)
    parser.add_argument("--failed-file", required=True)
    args = parser.parse_args()
    maze = json.loads(Path(args.maze_json).read_text())
    pitch = float(maze["metadata"]["cell_pitch"])
    csv_path = Path(args.csv)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    failed_file = Path(args.failed_file)
    rows: list[dict] = []
    previous: Optional[tuple[int, int, int]] = None
    previous_stage: Optional[str] = None
    stopping = False

    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("echomaze_e2e_pose_divergence_trace")

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    with csv_path.open("w", newline="") as output:
        fields = ["timestamp", "stage", "primitive", "brain_row", "brain_col", "brain_heading",
                  "truth_row", "truth_col", "truth_heading", "truth_x", "truth_y", "truth_yaw",
                  "cell_match", "heading_match", "heading_error_deg", "center_error_m", "diverged"]
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()

        def on_state(msg):
            nonlocal previous, previous_stage
            try:
                state = json.loads(msg.data)
                pose = state.get("pose") or {}
                current = (int(pose["row"]), int(pose["col"]), int(pose["heading"]))
                stage = str(state.get("stage", ""))
                if current == previous and stage == previous_stage:
                    return
                truth = query_truth()
                comparison = compare_poses({"row": current[0], "col": current[1], "heading": current[2]}, truth, pitch)
                row = {
                    "timestamp": f"{time.time():.6f}", "stage": stage,
                    "primitive": infer_primitive(previous, current), "brain_row": current[0],
                    "brain_col": current[1], "brain_heading": current[2],
                    "truth_x": f"{truth['x']:.5f}", "truth_y": f"{truth['y']:.5f}",
                    "truth_yaw": f"{truth['yaw']:.5f}", **comparison,
                }
                writer.writerow(row)
                output.flush()
                rows.append(row)
                previous = current
                previous_stage = stage
            except Exception as exc:  # preserve test execution and make trace errors visible
                print(f"TRACE_ERROR {type(exc).__name__}: {exc}", flush=True)

        node.create_subscription(String, "/maze/state", on_state, 50)
        try:
            while not stopping:
                rclpy.spin_once(node, timeout_sec=0.2)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    if failed_file.exists():
        first = next((row for row in rows if row["diverged"]), None)
        if first:
            print("FIRST_DIVERGENCE " + json.dumps(first, sort_keys=True), flush=True)
        else:
            print(f"FIRST_DIVERGENCE none observed ({len(rows)} pose changes; see {csv_path})", flush=True)


if __name__ == "__main__":
    main()
