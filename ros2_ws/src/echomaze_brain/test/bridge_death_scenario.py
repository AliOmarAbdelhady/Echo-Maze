"""Scenario for test_front_check.test_node_bridge_killed_mid_primitive...: run as its own process."""
import sys
import time

import test_front_check as tf
import test_brain_node_modes as m

m.FakeBridge = m.FakeBridge   # shared fake (ruler front sonar)
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.types import Direction, WallState


def main() -> int:
    gt = generate_perfect_maze(4, 4, seed=5)
    for r in range(3):
        gt.set_wall(r, 0, Direction.NORTH, WallState.OPEN)
    h = m.Harness(gt, 4, 4)
    try:
        h.brain.front_settle_s, h.brain.front_timeout_s = 0.1, 1.0
        h.fake.hang_fwd = True
        tf.seed_known_column(h)
        assert h.call("A_TO_B", 3, 0).success
        t0 = time.time()
        while 1 not in h.fake.executed and time.time() - t0 < 10:
            time.sleep(0.05)
        assert 1 in h.fake.executed, "no FWD was ever sent"
        time.sleep(0.5)
        killed = time.time()
        h.fake.state_timer.cancel()                   # the bridge process dies: its /robot_state heartbeat stops
        h.fake.server.destroy()
        st = h.wait_stage({"FAULT"}, timeout=8)
        assert st["stage"] == "FAULT" and st["fault_reason"] == "link lost", st
        assert time.time() - killed < 6, "waited out the 15 s primitive result timeout"
        assert h.fake.executed.count(1) == 1, "FWD was retried against a dead link"
        print("SCENARIO_OK")
        return 0
    finally:
        pass


if __name__ == "__main__":
    try:
        code = main()
    except AssertionError as e:
        print("SCENARIO_FAIL", e)
        code = 1
    sys.stdout.flush()
    import os
    os._exit(code)   # the fake's blocked primitive thread must not keep the process alive
