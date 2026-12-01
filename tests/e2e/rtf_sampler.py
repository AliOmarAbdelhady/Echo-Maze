#!/usr/bin/env python3
"""Stream Gazebo world statistics and record the real-time factor (RTF).

Writes `wall_epoch,sim_time_s,rtf` rows to --csv until SIGTERM/SIGINT, then prints
a one-line `RTF_SUMMARY` (samples, min, mean, p05, max). Read-only: it only
subscribes to /world/<world>/stats and never touches the simulation.
"""
from __future__ import annotations

import argparse
import re
import signal
import statistics
import subprocess
import sys
import time

WORLD = "echomaze_world"


def summarize(values: list[float]) -> str:
    if not values:
        return "RTF_SUMMARY samples=0 (no /stats messages received)"
    s = sorted(values)
    p05 = s[max(0, int(0.05 * len(s)) - 1)] if len(s) >= 20 else s[0]
    return (f"RTF_SUMMARY samples={len(s)} min={s[0]:.3f} p05={p05:.3f} "
            f"mean={statistics.fmean(s):.3f} max={s[-1]:.3f}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    args = ap.parse_args()
    proc = subprocess.Popen(
        ["docker", "exec", "echomaze-e2e-gazebo", "bash", "-lc", f"source /opt/ros/jazzy/setup.bash; exec gz topic -e -t /world/{WORLD}/stats"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1, start_new_session=True)
    stopping = {"v": False}

    def stop(_s, _f):
        stopping["v"] = True
        try:
            proc.terminate()
        except Exception:
            pass

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    values: list[float] = []
    sim_sec = 0.0
    in_sim = False
    with open(args.csv, "w") as out:
        out.write("wall_epoch,sim_time_s,rtf\n")
        assert proc.stdout is not None
        for line in proc.stdout:
            line = line.strip()
            if line.startswith("sim_time"):
                in_sim = True
            elif line.startswith("real_time"):
                in_sim = False
            m = re.match(r"sec:\s*(\d+)", line)
            if m and in_sim:
                sim_sec = float(m.group(1))
            m = re.match(r"real_time_factor:\s*([0-9.eE+-]+)", line)
            if m:
                v = float(m.group(1))
                values.append(v)
                out.write(f"{time.time():.3f},{sim_sec:.0f},{v:.4f}\n")
                out.flush()
            if stopping["v"]:
                break
    print(summarize(values), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
