"""tools/maze_stress.py - Closed-loop stress test: the brain's Navigator (SCAN / A_TO_B / ESCAPE) against random ground-truth mazes
with a realistic sonar model. Pure Python (no ROS). Usage: python3 maze_stress.py N [noise 0|1]"""
import random
import os
import sys
import traceback
from collections import Counter

from echomaze_brain.core.types import CellObservation, Direction, Pose, Primitive, WallState
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.maze_generator import generate_perfect_maze, add_loops_to_maze
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.flood_fill import find_shortest_path

PITCH = 365.0
FRONT_K0_MM = 75.0      # nose-to-wall at cell centre
SIDE_WALL_MM = 100.0


NOISE = set(sys.argv[3].split(",")) if len(sys.argv) > 3 else {"gauss", "drop", "flip", "fail"}
START_INDEX = int(sys.argv[4]) if len(sys.argv) > 4 else 0
RUN_TAGS = set(sys.argv[5].split(",")) if len(sys.argv) > 5 else {
    "SCAN", "A_TO_B_noscan", "ESCAPE", "DEMO_seq"
}
TRACE_SCAN = os.environ.get("ECHOMAZE_STRESS_TRACE_SCAN") == "1"


def scan_reason_category(reason):
    """Stable end-state buckets; coordinates/details remain in the full reason counter."""
    if reason.startswith("unresolved edges:") or reason == "unresolved edges after repeated observations":
        return "unresolved edges after repeated observations"
    if reason.startswith("Markov recovery unresolved"):
        return "Markov recovery unresolved"
    if reason.startswith("scan turn failed"):
        return "scan turn failed"
    if reason == "current cell disconnected from scan start":
        return reason
    if reason.startswith("look at ") and " deferred:" in reason:
        return "deferred looks"
    return reason


class Sensor:
    def __init__(self, gt, rng, noisy):
        self.gt, self.rng, self.noisy = gt, rng, noisy

    def _ray(self, r, c, d):
        """Open cells before the first wall along d; None if the ray leaves the maze (exit)."""
        k = 0
        while True:
            if not self.gt.is_inside(r, c):
                return None
            if self.gt.get_wall_state(r, c, d) == WallState.WALL:
                return k
            dr, dc = d.delta
            r, c, k = r + dr, c + dc, k + 1
            if k > 12:
                return None

    def observe(self, true):
        if not self.gt.is_inside(true.r, true.c):
            return CellObservation(walls={"L": False, "F": False, "R": False}, pose=true, heading=true.heading,
                                   side_echo=(False, False), side_states=(("blind", None), ("blind", None)),
                                   side_mm=(None, None), front_state=("blind", None))
        rng, noisy = self.rng, self.noisy
        walls, mm = {}, {}
        for rel in ("L", "F", "R"):
            d = true.heading.relative_to_absolute(rel)
            k = self._ray(true.r, true.c, d)
            base = FRONT_K0_MM if rel == "F" else SIDE_WALL_MM
            dist = None if k is None else base + k * PITCH
            if dist is not None and dist > 2500:
                dist = None
            if noisy and dist is not None:
                if "gauss" in NOISE:
                    dist += rng.gauss(0, 15)
                if "drop" in NOISE and rng.random() < 0.03:
                    dist = None                      # dropout
            mm[rel] = dist
            if rel == "F":
                # Firmware rule: no valid front echo -> UNKNOWN (never OPEN).
                walls[rel] = None if dist is None else dist < 0.82 * PITCH
            else:
                if dist is None:
                    walls[rel] = None                # no echo -> UNKNOWN (firmware rule)
                else:
                    walls[rel] = dist < 170
                    if noisy and "flip" in NOISE and rng.random() < 0.02:
                        walls[rel] = not walls[rel]  # wrong side classification
        st = lambda v: ("blind", None) if v is None else ("echo", v)
        return CellObservation(walls=walls, pose=true, heading=true.heading,
                               side_echo=(mm["L"] is not None, mm["R"] is not None),
                               side_states=(st(mm["L"]), st(mm["R"])), side_mm=(mm["L"], mm["R"]),
                               front_state=st(mm["F"]), front_stable=True)


def drive(gt, nav, sensor, rng, fail_prob, max_steps=6000):
    """Returns (true_pose, steps, collisions, obstacle_stops).

    A commanded FWD at a wall is stopped without travel by the firmware's manual
    obstacle gate; it is a recovery event, not a physical collision.  The old model
    counted the safe refusal as a collision and reported a generic failure, bypassing
    Navigator's real OBSTACLE recovery branch.
    """
    true = Pose(nav.pose.r, nav.pose.c, nav.pose.heading)
    obs = sensor.observe(true)
    steps = collisions = obstacle_stops = 0
    while not nav.done and steps < max_steps:
        steps += 1
        act = nav.step(obs)
        if nav.done:
            break
        if act.primitive == Primitive.HALT:
            obs = sensor.observe(true)
            continue
        if rng.random() < fail_prob:
            # The ROS brain passes the at-rest front medians on every primitive result. A failed
            # simulated move did not move, so its before/after ruler is equal apart from the same
            # sensor noise/dropout model; withholding both values manufactured ambiguity that the
            # real Navigator would not have when either echo is valid.
            post_obs = sensor.observe(true)
            pre_front = (
                obs.front_state[1]
                if obs.front_state is not None and obs.front_state[0] == "echo"
                else None
            )
            post_front = (
                post_obs.front_state[1]
                if post_obs.front_state is not None and post_obs.front_state[0] == "echo"
                else None
            )
            # brain_node passes the same at-rest front medians to every Navigator
            # mode (not only SCAN).  Keeping them from A_TO_B/ESCAPE manufactured a
            # localisation ambiguity that the deployed integration does not create:
            # repeated corridor wall patterns can otherwise look like a one-cell move.
            # A real dropout still supplies None and exercises the conservative fallback.
            nav.commit(act, False, pre_front_mm=pre_front, post_front_mm=post_front)
            obs = post_obs
            continue
        if act.primitive == Primitive.FWD_CELL:
            start = nav.pose
            moved_ok = True
            for _ in range(max(1, act.count or 1)):
                if gt.is_inside(true.r, true.c) and gt.get_wall_state(true.r, true.c, true.heading) != WallState.OPEN:
                    obstacle_stops += 1
                    moved_ok = False
                    break
                true = true.forward()
            post_obs = sensor.observe(true)
            pre_front = (obs.front_state[1]
                         if obs.front_state is not None and obs.front_state[0] == "echo" else None)
            post_front = (post_obs.front_state[1]
                          if post_obs.front_state is not None and post_obs.front_state[0] == "echo" else None)
            nav.commit(act, moved_ok,
                       reason="OBSTACLE" if not moved_ok else "",
                       reason_code=1 if not moved_ok else None,
                       pre_front_mm=pre_front if not moved_ok else None,
                       post_front_mm=post_front if not moved_ok else None)
            if moved_ok and nav.mode == NavMode.SCAN:
                # This harness knows whether its simulated primitive actually moved. Mirror the brain's
                # CONSISTENT-travel callback so a later noisy flank class cannot erase a physically traversed
                # opening; failed moves still record nothing and remain position-uncertain.
                nav.record_verified_traversal(start.r, start.c, start.heading)
            obs = post_obs
            continue
        if act.primitive == Primitive.TURN_L90:
            true = true.turn_left()
        elif act.primitive == Primitive.TURN_R90:
            true = true.turn_right()
        elif act.primitive == Primitive.TURN_180:
            true = true.turn_180()
        nav.commit(act, True)
        obs = sensor.observe(true)
    return true, steps, collisions, obstacle_stops


def make_maze(rng, i):
    h, w = rng.choice([3, 4, 4, 5, 6, 8]), rng.choice([3, 4, 4, 5, 6, 8])
    gt = generate_perfect_maze(h, w, seed=9000 + i)
    if i % 2:
        gt = add_loops_to_maze(gt, 0.12, seed=9000 + i)
    border = [(r, c, d) for r in range(h) for c in range(w) for d in gt.border_edges(r, c)]
    exit_edge = rng.choice(border)
    gt.set_wall(*exit_edge, WallState.OPEN)
    return gt, h, w, exit_edge


def map_errors(gt, m):
    """Edges the robot map claims (WALL/OPEN) that contradict the ground truth."""
    bad = 0
    for r in range(m.height):
        for c in range(m.width):
            for d in Direction:
                s = m.get_wall_state(r, c, d)
                if s in (WallState.WALL, WallState.OPEN) and s != gt.get_wall_state(r, c, d):
                    bad += 1
    return bad


def map_error_details(gt, m):
    return [
        (r, c, d.name, m.get_wall_state(r, c, d).name, gt.get_wall_state(r, c, d).name)
        for r in range(m.height)
        for c in range(m.width)
        for d in Direction
        if m.get_wall_state(r, c, d) in (WallState.WALL, WallState.OPEN)
        and m.get_wall_state(r, c, d) != gt.get_wall_state(r, c, d)
    ]


def map_error_edges(gt, m):
    """Unique robot-map edges that contradict ground truth (diagnostics only)."""
    bad, seen = [], set()
    for r in range(m.height):
        for c in range(m.width):
            for d in Direction:
                edge = m._get_edge_ref(r, c, d)
                if id(edge) in seen:
                    continue
                seen.add(id(edge))
                if edge.state in (WallState.WALL, WallState.OPEN) and edge.state != gt.get_wall_state(r, c, d):
                    bad.append(f"({r},{c}){d.label}:{edge.state.name}!={gt.get_wall_state(r,c,d).name} "
                               f"votes={edge.wall_votes}/{edge.open_votes}")
    return bad


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    noisy = len(sys.argv) > 2 and sys.argv[2] == "1"
    fail_prob = 0.05 if noisy and "fail" in NOISE else 0.0
    res = {k: Counter() for k in ("SCAN", "A_TO_B_noscan", "ESCAPE", "DEMO_seq")}
    failure_reasons = {k: Counter() for k in res}
    scan_end_reasons = Counter()
    scan_end_categories = Counter()
    scan_category_examples = {}
    fails = []
    for i in range(START_INDEX, START_INDEX + n):
        rng = random.Random(i)
        gt, h, w, exit_edge = make_maze(rng, i)
        start = Pose(rng.randrange(h), rng.randrange(w), rng.choice(list(Direction)))
        goal = (rng.randrange(h), rng.randrange(w))
        kw = dict(use_absolute_heading=True)

        def one(tag, fn):
            if tag not in RUN_TAGS:
                return
            try:
                ok, info = fn()
            except Exception as e:  # noqa: BLE001
                traceback.print_exc()
                detail = f"EXC {type(e).__name__}: {e}"
                ok, info = False, {"reason": detail, "detail": detail}
            res[tag]["ok" if ok else "fail"] += 1
            if not ok:
                failure_reasons[tag][info.get("reason", "unknown")] += 1
                fails.append(f"{tag} maze#{i} {h}x{w} start={start.r},{start.c},{start.heading.label} "
                             f"goal={goal} exit={exit_edge[:2]}{exit_edge[2].label}: {info['detail']}")

        def scan_run():
            m = MazeMap(h, w, known_border=False)
            sc = ScanExplorer(m, (start.r, start.c))
            nav = Navigator(m, NavMode.SCAN, start, scan=sc, **kw)
            true, steps, col, stops = drive(gt, nav, Sensor(gt, rng, noisy), rng, fail_prob)
            err = map_errors(gt, m)
            pr = sc.progress(); cov = pr.get("coverage_pct")
            cov = f"{cov} reason={pr.get('reason') or getattr(nav, 'scan_reason', '')}"
            ok = nav.status == NavStatus.SCAN_COMPLETE and col == 0 and err == 0
            if not ok:
                if TRACE_SCAN:
                    print(f"TRACE maze#{i} true={true} belief={nav.pose} status={nav.status}")
                    print(f"TRACE map_errors={map_error_details(gt, m)}")
                    print("\n".join(nav.markov_log[-80:]))
                    print(f"TRACE why_events={nav.why_events[-20:]}")
                    print("\n".join(sc.edge_log[-80:]))
                if col:
                    scan_end_reasons["collision"] += 1
                    scan_end_categories["collision"] += 1
                    scan_category_examples.setdefault("collision", []).append(i)
                elif err:
                    scan_end_reasons["map error"] += 1
                    scan_end_categories["map error"] += 1
                    scan_category_examples.setdefault("map error", []).append(i)
                else:
                    end_reason = nav.fault_reason or nav.status.value
                    scan_end_reasons[end_reason] += 1
                    category = scan_reason_category(end_reason)
                    scan_end_categories[category] += 1
                    scan_category_examples.setdefault(category, []).append(i)
            reason = nav.fault_reason or getattr(nav, "scan_reason", "") or nav.status.value
            return ok, {"reason": reason,
                        "detail": f"{nav.status} steps={steps} collisions={col} obstacle_stops={stops} "
                                  f"map_errors={err} coverage={cov}"}
        one("SCAN", scan_run)

        def atob_run():
            m = MazeMap(h, w, known_border=False)
            nav = Navigator(m, NavMode.A_TO_B, start, goal_cells=[goal], **kw)
            true, steps, col, stops = drive(gt, nav, Sensor(gt, rng, noisy), rng, fail_prob)
            bad = map_error_edges(gt, m)
            ok = nav.status == NavStatus.ARRIVED and (true.r, true.c) == goal and col == 0
            reason = ("collision" if col else nav.fault_reason or nav.status.value)
            return ok, {"reason": reason,
                        "detail": f"{nav.status} true=({true.r},{true.c}) steps={steps} collisions={col} "
                                  f"obstacle_stops={stops} "
                                  f"partial={nav.partial_travel} relocs={nav.relocalizations} map_errors={len(bad)} wrong={bad[:6]} belief={nav.pose} "
                                  f"weak_clears={nav._weak_wall_recoveries} "
                                  f"last_plan={nav._last_plan} front={nav.expected_front_wall()} "
                                  f"wants_reobserve={nav.wants_reobserve} here_exits="
                                  f"{[(d.label, nav._exit_seen.get((nav.pose.r, nav.pose.c, d), 0), m.get_wall_state(nav.pose.r, nav.pose.c, d).name) for d in m.border_edges(nav.pose.r, nav.pose.c)] if m.is_inside(nav.pose.r, nav.pose.c) else []} "
                                  f"reason={nav.fault_reason or '-'}"}
        one("A_TO_B_noscan", atob_run)

        def esc_run():
            m = MazeMap(h, w, known_border=False)
            nav = Navigator(m, NavMode.ESCAPE, start, **kw)
            true, steps, col, stops = drive(gt, nav, Sensor(gt, rng, noisy), rng, fail_prob)
            bad = map_error_edges(gt, m)
            ok = nav.status == NavStatus.ESCAPED and not gt.is_inside(true.r, true.c) and col == 0
            reason = ("collision" if col else nav.fault_reason or nav.status.value)
            return ok, {"reason": reason,
                        "detail": f"{nav.status} true=({true.r},{true.c}) steps={steps} collisions={col} "
                                  f"obstacle_stops={stops} "
                                  f"partial={nav.partial_travel} relocs={nav.relocalizations} map_errors={len(bad)} wrong={bad[:6]} belief={nav.pose} "
                                  f"weak_clears={nav._weak_wall_recoveries} "
                                  f"last_plan={nav._last_plan} front={nav.expected_front_wall()} "
                                  f"wants_reobserve={nav.wants_reobserve} here_exits="
                                  f"{[(d.label, nav._exit_seen.get((nav.pose.r, nav.pose.c, d), 0), m.get_wall_state(nav.pose.r, nav.pose.c, d).name) for d in m.border_edges(nav.pose.r, nav.pose.c)] if m.is_inside(nav.pose.r, nav.pose.c) else []} "
                                  f"reason={nav.fault_reason or '-'}"}
        one("ESCAPE", esc_run)

        def demo_run():   # the live demo order: Scan -> Go to cell (on the scanned map) -> Escape
            m = MazeMap(h, w, known_border=False)
            sc = ScanExplorer(m, (start.r, start.c))
            nav = Navigator(m, NavMode.SCAN, start, scan=sc, **kw)
            true, _, c1, s1 = drive(gt, nav, Sensor(gt, rng, noisy), rng, fail_prob)
            p = Pose(true.r, true.c, true.heading)
            known = find_shortest_path(m, (p.r, p.c), {goal}, treat_unknown_as_open=False) is not None
            nav2 = Navigator(m, NavMode.A_TO_B, p, goal_cells=[goal], known_only=known, **kw)
            true, _, c2, s2 = drive(gt, nav2, Sensor(gt, rng, noisy), rng, fail_prob)
            p = Pose(true.r, true.c, true.heading)
            nav3 = Navigator(m, NavMode.ESCAPE, p, **kw)
            true, _, c3, s3 = drive(gt, nav3, Sensor(gt, rng, noisy), rng, fail_prob)
            ok = (nav2.status == NavStatus.ARRIVED and nav3.status == NavStatus.ESCAPED and c1 + c2 + c3 == 0)
            reason = ("collision" if c1 + c2 + c3 else
                      f"scan:{nav.fault_reason or getattr(nav, 'scan_reason', '') or nav.status.value};"
                      f"goto:{nav2.fault_reason or nav2.status.value};"
                      f"escape:{nav3.fault_reason or nav3.status.value}")
            return ok, {"reason": reason,
                        "detail": f"scan={nav.status} goto={nav2.status} escape={nav3.status} "
                                  f"collisions={c1 + c2 + c3} obstacle_stops={s1 + s2 + s3} reason={reason}"}
        one("DEMO_seq", demo_run)

    label = f"noise={sorted(NOISE)}" if noisy else "ideal sensors"
    print(f"== {n} random mazes, {label}")
    for k, v in res.items():
        if k not in RUN_TAGS:
            continue
        print(f"{k:14s} pass {v['ok']:4d}/{n}  ({100.0 * v['ok'] / n:.1f}%)")
        if failure_reasons[k]:
            print(" " * 16 + "failure reasons: " + ", ".join(
                f"{reason}={count}" for reason, count in failure_reasons[k].most_common()))
    if scan_end_reasons:
        print("-- SCAN failure categories:")
        for reason, count in scan_end_categories.most_common():
            examples = ",".join(str(i) for i in scan_category_examples.get(reason, [])[:8])
            suffix = f" (example maze# {examples})" if examples else ""
            print(f"  {count:4d}  {reason}{suffix}")
        print("-- SCAN failure reasons:")
        for reason, count in scan_end_reasons.most_common():
            print(f"  {count:4d}  {reason}")
    print(f"-- first failures ({len(fails)} total):")
    for f in fails[:25]:
        print("  ", f[:260])
    non_scan_fails = [f for f in fails if not f.startswith("SCAN ")]
    print(f"-- non-SCAN failures ({len(non_scan_fails)} total):")
    for f in non_scan_fails[:50]:
        print("  ", f[:400])


if __name__ == "__main__":
    main()
