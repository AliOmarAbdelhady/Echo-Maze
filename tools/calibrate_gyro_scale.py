#!/usr/bin/env python3
"""Measure the yaw-gyro scale correction (firmware GYRO_SCALE_CORRECTION) by hand-rotating the car N full turns.

Procedure (car DISARMED, motors never run): line the car up against a straight wall or tape, keep it still, start
this tool, rotate the car by hand exactly ``--turns`` full turns in one direction at a brisk, uneven pace (2-4 s per
turn: a very smooth slow rotation could look "still" to the firmware's bias update), line it up again on the same
mark and keep it still. The tool detects the still -> moving -> still sequence on /imu, unwraps the yaw and prints

    new GYRO_SCALE_CORRECTION = current * (turns * 360) / |measured rotation|

Repeat 2-3 times; results should agree within about 0.5 %. The MPU-6050 scale tolerance is -3..+3 % at 25 C
(InvenSense PS-MPU-6000A-00 rev 3.4, sec. 6.1), so a result outside 0.95..1.05 means a mistake (miscounted turn,
car slipped) or a badly tilted IMU mount. Only subscribes to /imu; never commands the car.
"""

from __future__ import annotations

import argparse
import math
from typing import List, Optional, Sequence, Tuple

STILL_RATE_DPS = 2.0      # |yaw rate| below this counts as still
STILL_HOLD_S = 1.0        # still this long before the rotation starts / after it ends
MOVING_RATE_DPS = 20.0    # a rotation has started once the rate exceeds this


def unwrap_deg(values: Sequence[float]) -> List[float]:
    """Unwrap a yaw series in degrees (wrapped to [-180, 180])."""
    out: List[float] = []
    for v in values:
        if not out:
            out.append(v)
            continue
        d = v - out[-1]
        d -= 360.0 * round(d / 360.0)
        out.append(out[-1] + d)
    return out


def rotation_between_still_periods(samples: Sequence[Tuple[float, float, float]]) -> Optional[float]:
    """samples: (t_s, yaw_deg, rate_dps). Returns the unwrapped yaw change from the last still period before the
    rotation to the first still period after it, or None if no complete still -> moving -> still sequence exists."""
    if not samples:
        return None
    yaw = unwrap_deg([s[1] for s in samples])
    t = [s[0] for s in samples]
    rate = [s[2] for s in samples]
    start = next((i for i, r in enumerate(rate) if abs(r) > MOVING_RATE_DPS), None)
    if start is None:
        return None
    still_before = [i for i in range(start) if abs(rate[i]) < STILL_RATE_DPS]
    if not still_before or t[still_before[-1]] - t[still_before[0]] < STILL_HOLD_S:
        return None
    last_moving = max(i for i, r in enumerate(rate) if abs(r) > MOVING_RATE_DPS)
    after = [i for i in range(last_moving + 1, len(rate)) if abs(rate[i]) < STILL_RATE_DPS]
    if not after or t[after[-1]] - t[after[0]] < STILL_HOLD_S:
        return None
    return yaw[after[-1]] - yaw[still_before[-1]]


def new_correction(current: float, turns: int, measured_deg: float) -> float:
    return current * (turns * 360.0) / abs(measured_deg)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--domain-id", type=int, required=True, help="ROS domain of the car stack you started")
    ap.add_argument("--turns", type=int, default=3, help="full turns you will rotate the car (default 3)")
    ap.add_argument("--current", type=float, default=1.0, help="GYRO_SCALE_CORRECTION currently flashed")
    ap.add_argument("--timeout", type=float, default=90.0)
    args = ap.parse_args(argv)

    import os
    import time
    os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    samples: List[Tuple[float, float, float]] = []

    def on_imu(m: Imu) -> None:
        q = m.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        samples.append((time.monotonic(), yaw, math.degrees(m.angular_velocity.z)))

    rclpy.init()
    node = rclpy.create_node("calibrate_gyro_scale")
    node.create_subscription(Imu, "/imu", on_imu, qos_profile_sensor_data)
    print(f"Keep the car still, then rotate it by hand exactly {args.turns} full turn(s) and hold it still again.")
    end = time.monotonic() + args.timeout
    result = None
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        result = rotation_between_still_periods(samples)
        if result is not None and abs(result) > 90.0:
            break
    node.destroy_node()
    rclpy.shutdown()
    if not samples:
        print("No /imu messages: is the car stack running and the car connected?")
        return 2
    if result is None:
        print("No complete still -> rotate -> still sequence detected; try again.")
        return 1
    corr = new_correction(args.current, args.turns, result)
    error_pct = (abs(result) / (args.turns * 360.0) - 1.0) * 100.0
    print(f"measured {result:+.1f} deg for {args.turns * 360} deg true ({error_pct:+.2f} %)")
    print(f"constexpr float GYRO_SCALE_CORRECTION = {corr:.4f}f;")
    if not 0.95 <= corr <= 1.05:
        print("WARNING: outside 0.95..1.05 - recount the turns, check the car did not slip, check the IMU is mounted flat.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
