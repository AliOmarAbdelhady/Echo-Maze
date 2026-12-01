#!/usr/bin/env python3
"""
EchoMaze L3, offline evaluation: does an information-gain frontier choice beat today's?

Runs the REAL ScanExplorer (read-only import) in the pure-Python grid simulator (grid_sim.py)
over generated mazes and compares, maze by maze (paired):

  baseline      today's choice: nearest frontier with heading-stable tie-breaks (policy=None)
  nearest       sanity arm: the same hook, scored 1/(dist+1) - must track the baseline
  ig-doc        the design doc's formula verbatim: gain / (dist + turn penalty), uniform prior
  ig+uniform    tuned information-gain scoring with the "UNKNOWN = 0.5" prior (structure only)
  ig+rules      tuned information-gain scoring with the rules prior         (three maze facts)
  ig+model      tuned information-gain scoring with the learned completion prior (ml/completion)

The policy (InfoGainPolicy) NEVER takes over looks, guards or the completion gate: when the
robot stands on a frontier cell it mirrors the explorer's own look-tour pivot exactly; only the
choice of WHICH frontier to travel to (and the route's next step) is replaced. Every forward
step goes over a map-OPEN edge, so the policy can never drive into a wall the map knows.

Usage (host venv, no Gazebo, no docker):
    .venv-ml/bin/python -I ml/frontier/eval_info_gain.py --n-mazes 512 --out ml/frontier/results/info_gain_512.json
    .venv-ml/bin/python -I ml/frontier/eval_info_gain.py --n-mazes 60  --dev   # tuning run, different seeds
"""

from __future__ import annotations

import argparse
import json
import math
import random
import statistics
import sys
import time
from multiprocessing import Pool
from pathlib import Path
from typing import Dict, List, Optional, Tuple

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
for path in (REPO_ROOT / "ml" / "completion", HERE, REPO_ROOT / "ros2_ws" / "src" / "echomaze_brain", REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import completion_eval as ce                    # noqa: E402
import grid_sim as gs                           # noqa: E402
from echomaze_brain.core import scan_explorer as se   # noqa: E402  (read-only: private helpers are read, never set)
from echomaze_brain.core.flood_fill import INF, flood_fill  # noqa: E402
from echomaze_brain.core.scan_explorer import ScanOutcome  # noqa: E402
from echomaze_brain.core.types import Direction, PlannedAction, Primitive, WallState  # noqa: E402

MODEL_PATH = REPO_ROOT / "ml" / "completion" / "models" / "completion_v1.json"
RESULTS_DIR = HERE / "results"
Cell = Tuple[int, int]

# --- the policy -------------------------------------------------------------------------------


class InfoGainPolicy:
    """Travel-target choice by expected information gain per travel step.

    ``prior`` decides P(open) of an unknown edge: "uniform", "rules", or a loaded
    completion_eval.CompletionPrior. ``w_look`` is what resolving one unknown edge is worth even
    when it turns out to be a wall (survey progress); an edge that opens NEW territory is worth
    ``1 + branch * unknown_deg(neighbour)`` times its P(open) on top. Score = gain / (dist + 1).
    The target sticks (hysteresis ``switch_margin``): a new target must beat the current one by
    10 % before the robot re-aims, the same stability lesson the explorer's tie-break learned.
    """

    def __init__(self, prior, w_look: float = 0.15, branch: float = 0.5, switch_margin: float = 1.10,
                 max_frontier_dist: int = 40, nearest: bool = False,
                 dist_pow: float = 1.0, turn_pen: float = 0.0):
        self.prior = prior
        self.w_look = w_look
        self.branch = branch
        self.switch_margin = switch_margin
        self.max_frontier_dist = max_frontier_dist
        self.nearest = nearest                      # sanity arm: score = 1/(dist+1), i.e. today's choice
        self.dist_pow = dist_pow                    # cost exponent: 1 = the doc formula, higher = more local
        self.turn_pen = turn_pen                    # pivots on the route add to the cost (the doc's turn penalty)
        self.target: Optional[Cell] = None
        self.calls = 0

    # -- priors --------------------------------------------------------------------------------

    def _edge_probabilities(self, scan, frontiers: Dict[Cell, List[Direction]]) -> Dict[Tuple[Cell, Direction], float]:
        """P(open) for the unknown edges of the frontier cells only (all the scorer reads)."""
        if self.prior == "uniform":
            return {(cell, direction): 0.5 for cell, directions in frontiers.items() for direction in directions}
        maze_map = scan.map
        ctx = ce.MapContext(maze_map)
        probs: Dict[Tuple[Cell, Direction], float] = {}
        for cell, directions in frontiers.items():
            for direction in directions:
                dr, dc = direction.delta
                inside = maze_map.is_inside(cell[0] + dr, cell[1] + dc)
                if isinstance(self.prior, ce.CompletionPrior):
                    p = self.prior.p_open(maze_map, cell[0], cell[1], direction, ctx=ctx)
                    probs[(cell, direction)] = ce.BORDER_PRIOR if p is None else p
                elif inside:                                 # "rules": internal edges only, as in completion_eval
                    probs[(cell, direction)] = ce.rules_prior(ctx, cell[0], cell[1], direction)
                else:                                        # an unconfirmed border edge: looked for, not predicted
                    probs[(cell, direction)] = ce.BORDER_PRIOR
        return probs

    # -- frontier bookkeeping (the explorer's own definitions, read-only) ------------------------

    def _reachable(self, scan) -> set:
        return {cell for cell, distance in
                flood_fill(scan.map, {scan.root}, treat_unknown_as_open=False).items() if distance < INF}

    def _frontiers(self, scan) -> Dict[Cell, List[Direction]]:
        """The explorer's own frontier set: scan._frontiers(reachable)."""
        return scan._frontiers(self._reachable(scan))

    def _lookable(self, scan, frontiers: Dict[Cell, List[Direction]]) -> Dict[Cell, List[Direction]]:
        """Frontiers minus edges the explorer would not look at again (look-count bounds,
        pose-certainty limits) - the same filter decide() applies before travelling."""
        pose_certain = getattr(scan, "_pose_certain", True)
        out: Dict[Cell, List[Direction]] = {}
        for cell, directions in frontiers.items():
            lookable = [d for d in directions
                        if scan._edge_lookable(cell[0], cell[1], d, pose_certain=pose_certain)]
            if lookable:
                out[cell] = lookable
        return out

    # -- the hook ------------------------------------------------------------------------------

    def travel_step(self, pose, scan) -> PlannedAction:
        self.calls += 1
        here = (pose.r, pose.c)
        frontiers = self._lookable(scan, self._frontiers(scan))
        maze_map = scan.map

        # 1. Standing on a frontier: the look tour owns the pivots - mirror the explorer exactly.
        if here in frontiers:
            candidates = frontiers.pop(here)
            if pose.heading in candidates:
                # the explorer would REOBSERVE straight ahead; the hook never fires for that, but
                # if it did, driving on would skip the look - pivot to the tour's first target instead
                candidates = [d for d in candidates if d != pose.heading] or list(candidates)
            tour = scan._plan_look_tour(pose.heading, list(candidates))
            if tour is not None:
                guarded = scan._guard_cancelling_pivot(scan._toward(pose.heading, tour), pose.heading)
                if guarded.outcome != ScanOutcome.REOBSERVE:
                    return guarded.action
            # every remaining look cancels a pivot: the explorer defers and travels - so do we
        if not frontiers:
            return self._fallback(pose, scan)

        # 2. Score the frontiers by expected gain per travel cost (the doc: gain / (dist + turn pen)).
        probs = self._edge_probabilities(scan, frontiers)
        field = flood_fill(maze_map, {here}, treat_unknown_as_open=False)   # distance from the robot
        reachable = {cell for cell, distance in field.items() if distance < INF}
        routes: Dict[Cell, int] = {}                # pivots on the descent route, for the turn penalty
        if self.turn_pen:
            target_fields = {cell: flood_fill(maze_map, {cell}, treat_unknown_as_open=False)
                             for cell in frontiers if field.get(cell, INF) < INF}
            for cell, tfield in target_fields.items():
                routes[cell] = self._route_turns(maze_map, here, cell, tfield, pose.heading)
        scored: Dict[Cell, float] = {}
        for cell, directions in frontiers.items():
            distance = field.get(cell, INF)
            if distance >= INF or distance > self.max_frontier_dist:
                continue
            cost = float(distance + 1 + self.turn_pen * routes.get(cell, 0))
            if self.nearest:
                scored[cell] = 1.0 / cost ** self.dist_pow
                continue
            gain = 0.0
            for direction in directions:
                p = probs.get((cell, direction), 0.5)
                dr, dc = direction.delta
                neighbour = (cell[0] + dr, cell[1] + dc)
                new_territory = neighbour not in reachable and maze_map.is_inside(neighbour[0], neighbour[1])
                gain += self.w_look
                if new_territory:
                    unknown_beyond = sum(
                        maze_map.get_wall_state(neighbour[0], neighbour[1], d) == WallState.UNKNOWN for d in Direction)
                    gain += p * (1.0 + self.branch * unknown_beyond)
            scored[cell] = gain / cost ** self.dist_pow
        if not scored:
            return self._fallback(pose, scan)

        # 3. Stable target: keep it while it stays scoreable; switch only on a clear win.
        #    The fixed absolute cell order breaks ties heading-flip-stably (the explorer's lesson).
        best_cell = min(scored, key=lambda cell: (-scored[cell], cell))
        if self.target not in scored:
            self.target = best_cell
        elif best_cell != self.target and scored[best_cell] > scored[self.target] * self.switch_margin:
            self.target = best_cell

        # 4. First step of the route to the target, over map-OPEN edges only.
        target_field = flood_fill(maze_map, {self.target}, treat_unknown_as_open=False)
        next_dir = self._first_step(maze_map, here, self.target, target_field)
        if next_dir is None:
            return self._fallback(pose, scan, set())
        return step_action(pose.heading, next_dir)

    def _route_turns(self, maze_map, here: Cell, target: Cell, target_field: Dict[Cell, int],
                     heading: Direction) -> int:
        """Pivots on the descent route from ``here`` to ``target`` (a 180 flip is one TURN_180).
        Same greedy descent as ``_first_step``, walked only to count direction changes."""
        cell, turns, guard = here, 0, 0
        current = heading
        while cell != target and guard < 256:
            guard += 1
            best = None
            for direction in Direction:
                dr, dc = direction.delta
                neighbour = (cell[0] + dr, cell[1] + dc)
                if maze_map.get_wall_state(cell[0], cell[1], direction) == WallState.OPEN and \
                        target_field.get(neighbour, INF) < target_field.get(cell, INF):
                    if best is None or target_field[neighbour] < target_field[best[1]]:
                        best = (direction, neighbour)
            if best is None:
                return turns
            if best[0] != current:
                turns += 1
                current = best[0]
            cell = best[1]
        return turns

    def _first_step(self, maze_map, here: Cell, target: Cell, target_field: Dict[Cell, int]) -> Optional[Direction]:
        """Descend the target's distance field from ``here``; return the direction of the first hop."""
        cell = here
        first: Optional[Direction] = None
        guard = 0
        while cell != target and guard < 256:
            guard += 1
            best = None
            for direction in Direction:
                dr, dc = direction.delta
                neighbour = (cell[0] + dr, cell[1] + dc)
                if maze_map.get_wall_state(cell[0], cell[1], direction) == WallState.OPEN and \
                        target_field.get(neighbour, INF) < target_field.get(cell, INF):
                    if best is None or target_field[neighbour] < target_field[best[1]]:
                        best = (direction, neighbour)
            if best is None:
                return first if first is not None else None
            if first is None:
                first = best[0]
            cell = best[1]
        return first

    def _fallback(self, pose, scan) -> PlannedAction:
        """The explorer's own nearest-frontier step (scan_explorer.decide, the travel branch), for
        when the scorer has nothing to say: descend toward the nearest frontier cell."""
        frontiers = self._frontiers(scan)
        if not frontiers:
            return PlannedAction(Primitive.FWD_CELL)          # unreachable in practice: hook fires on moves only
        field = flood_fill(scan.map, set(frontiers), treat_unknown_as_open=False)
        here = (pose.r, pose.c)
        neighbours = [(field[nr, nc], (nr, nc), d) for nr, nc, d in scan.map.get_neighbors(pose.r, pose.c)
                      if field.get((nr, nc), INF) < field.get(here, INF)]
        if not neighbours:
            return step_action(pose.heading, pose.heading)
        neighbours.sort(key=lambda step: (step[0], step[1]))
        return step_action(pose.heading, neighbours[0][2])


def step_action(heading: Direction, target: Direction) -> PlannedAction:
    """The explorer's _toward: FWD when already aimed, else the single pivot that aims there.
    ``turn_left()`` is (value - 1) % 4, so diff 3 is a left pivot and diff 1 a right one."""
    if target == heading:
        return PlannedAction(Primitive.FWD_CELL)
    diff = (int(target) - int(heading)) % 4
    primitive = (Primitive.FWD_CELL, Primitive.TURN_R90, Primitive.TURN_180, Primitive.TURN_L90)[diff]
    return PlannedAction(primitive)


# --- one maze, all arms -----------------------------------------------------------------------

# The arms. "ig-doc" is the design doc's formula verbatim (gain / (dist + turn penalty), local
# exponent 1); the tuned "ig+*" arms use the best sweep config on dev seeds (tune_dev.py:
# dist_pow 4, turn_pen 1 - the most competitive information-gain scoring found). "nearest" is the
# sanity arm: the same hook, scored 1/(dist+1) - it must track the baseline or the harness is unfair.
TUNED = dict(w_look=0.15, branch=0.5, switch_margin=1.10, dist_pow=4.0, turn_pen=1.0)
DOC = dict(w_look=0.15, branch=0.5, switch_margin=1.10, dist_pow=1.0, turn_pen=1.0)
ARMS = ("baseline", "nearest", "ig-doc", "ig+uniform", "ig+rules", "ig+model")


def make_policy(arm: str, model_path: str):
    if arm == "baseline":
        return None
    if arm == "nearest":
        return InfoGainPolicy("uniform", nearest=True, dist_pow=1.0)
    if arm == "ig-doc":
        return InfoGainPolicy("uniform", **DOC)
    if arm.startswith("ig+"):
        prior = ce.CompletionPrior.from_json(model_path) if arm == "ig+model" else arm[len("ig+"):]
        return InfoGainPolicy(prior, **TUNED)
    raise ValueError(f"unknown arm {arm}")


def run_arm(spec, arm: str, model_path: str) -> Dict[str, object]:
    maze = gs.sample_maze(spec)
    truth, start, heading = maze["truth"], maze["start"], maze["heading"]
    policy = make_policy(arm, model_path)
    try:
        result = gs.run_scan(truth, start, heading, policy=policy)
        return {"completed": result.completed, "outcome": result.outcome, "reason": result.reason[:160],
                "fwd": result.fwd, "turns": result.turns, "moves": result.moves, "looks": result.looks,
                "seconds": round(result.seconds, 3)}
    except RuntimeError as error:                    # a policy step the simulator refuses (wall / loop)
        return {"completed": False, "outcome": "ERROR", "reason": str(error)[:160],
                "fwd": 0, "turns": 0, "moves": 0, "looks": 0, "seconds": 0.0}


def run_maze(spec) -> Dict[str, object]:
    rows, cols, seed, loops, start_index = spec
    maze = gs.sample_maze(spec)
    oracle = gs.oracle_cost(maze["truth"], maze["start"], maze["heading"])
    lower = gs.lower_bound_fwd(maze["truth"], maze["start"])
    arms = {}
    for arm in ARMS:
        arms[arm] = run_arm(spec, arm, str(MODEL_PATH))
    return {"rows": rows, "cols": cols, "seed": seed, "loops": loops,
            "oracle_moves": oracle["moves"], "oracle_fwd": oracle["fwd"], "lb_fwd": lower,
            "arms": arms}


# --- statistics -------------------------------------------------------------------------------


def mean_ci(values: List[float], bootstrap: int = 10000, seed: int = 7, ci: float = 0.95) -> Tuple[float, float, float]:
    """Mean and bootstrap percentile CI."""
    if not values:
        return float("nan"), float("nan"), float("nan")
    rng = random.Random(seed)
    n = len(values)
    means = []
    for _ in range(bootstrap):
        sample = [values[rng.randrange(n)] for _ in range(n)]
        means.append(statistics.fmean(sample))
    means.sort()
    lo = means[int((1.0 - ci) / 2.0 * bootstrap)]
    hi = means[min(bootstrap - 1, int((1.0 + ci) / 2.0 * bootstrap))]
    return statistics.fmean(values), lo, hi


def wilson(count: int, n: int, z: float = 1.96) -> Tuple[float, float]:
    if n == 0:
        return float("nan"), float("nan")
    p = count / n
    denom = 1.0 + z * z / n
    centre = (p + z * z / (2 * n)) / denom
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denom
    return centre - half, centre + half


def summarise(runs: List[Dict], arms) -> Dict:
    n = len(runs)
    out: Dict[str, object] = {"n_mazes": n, "arms": {}}
    for arm in arms:
        results = [run["arms"][arm] for run in runs]
        moves = [r["moves"] for r in results if r["completed"]]
        fwd = [r["fwd"] for r in results if r["completed"]]
        turns = [r["turns"] for r in results if r["completed"]]
        looks = [r["looks"] for r in results if r["completed"]]
        completed = sum(r["completed"] for r in results)
        within = sum(r["completed"] and r["moves"] <= 1.5 * run["oracle_moves"]
                     for r, run in zip(results, runs) if run["oracle_moves"] > 0)
        ratio = [r["moves"] / run["oracle_moves"] for r, run in zip(results, runs)
                 if r["completed"] and run["oracle_moves"] > 0]
        m, m_lo, m_hi = mean_ci(moves)
        out["arms"][arm] = {
            "completed": completed, "completed_pct": round(100.0 * completed / n, 1),
            "completed_ci95": [round(100.0 * v, 1) for v in wilson(completed, n)],
            "within_1p5x_oracle": within, "within_1p5x_oracle_pct": round(100.0 * within / n, 1),
            "moves_mean": round(m, 2), "moves_ci95": [round(m_lo, 2), round(m_hi, 2)],
            "fwd_mean": round(statistics.fmean(fwd), 2) if fwd else None,
            "turns_mean": round(statistics.fmean(turns), 2) if turns else None,
            "looks_mean": round(statistics.fmean(looks), 2) if looks else None,
            "moves_per_oracle_mean": round(statistics.fmean(ratio), 3) if ratio else None,
            "errors": sum(r["outcome"] == "ERROR" for r in results),
        }
    # paired deltas vs baseline (same maze, same truth)
    out["paired_vs_baseline"] = {}
    for arm in arms[1:]:
        deltas, both, only_base, only_arm = [], 0, 0, 0
        for run in runs:
            base, other = run["arms"]["baseline"], run["arms"][arm]
            if base["completed"] and other["completed"]:
                deltas.append(other["moves"] - base["moves"])
                both += 1
            elif base["completed"]:
                only_base += 1
            elif other["completed"]:
                only_arm += 1
        d, d_lo, d_hi = mean_ci(deltas)
        out["paired_vs_baseline"][arm] = {
            "n_both_completed": both, "n_only_baseline": only_base, "n_only_arm": only_arm,
            "moves_delta_mean": round(d, 2), "moves_delta_ci95": [round(d_lo, 2), round(d_hi, 2)],
            "verdict": "policy fewer moves" if d_hi < 0 else ("policy more moves" if d_lo > 0 else "no significant difference"),
        }
    return out


# --- main -------------------------------------------------------------------------------------


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--n-mazes", type=int, default=512)
    parser.add_argument("--seed", type=int, default=None, help="default: 20261124 (eval) / 20261190 (dev)")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--dev", action="store_true", help="tuning run on different maze seeds")
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    seed = args.seed if args.seed is not None else (20261190 if args.dev else 20261124)
    out_path = args.out or (RESULTS_DIR / ("info_gain_dev.json" if args.dev else f"info_gain_{args.n_mazes}.json"))

    specs = gs.make_specs(args.n_mazes, seed)
    began = time.time()
    runs: List[Dict] = []
    if args.jobs > 1:
        with Pool(args.jobs) as pool:
            for index, run in enumerate(pool.imap(run_maze, specs, chunksize=4)):
                runs.append(run)
                if (index + 1) % 50 == 0:
                    print(f"  {index + 1}/{len(specs)} mazes, {time.time() - began:.0f}s", flush=True)
    else:
        for index, spec in enumerate(specs):
            runs.append(run_maze(spec))
            if (index + 1) % 50 == 0:
                print(f"  {index + 1}/{len(specs)} mazes, {time.time() - began:.0f}s", flush=True)

    arms = ARMS
    summary = summarise(runs, arms)
    summary["seed"] = seed
    summary["sizes"] = f"4x4..8x8 (+non-square), loops 0.0/0.3"
    summary["seconds"] = round(time.time() - began, 1)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as handle:
        json.dump({"summary": summary, "runs": runs}, handle, indent=1)

    print(f"\n{summary['n_mazes']} mazes, seed {seed}  ({summary['seconds']}s)")
    header = f"{'arm':<11}{'done%':>7}{'≤1.5x orc':>10}{'moves':>8}{'fwd':>7}{'turns':>7}{'looks':>7}{'mv/orc':>8}{'err':>5}"
    print(header)
    for arm in arms:
        a = summary["arms"][arm]
        print(f"{arm:<11}{a['completed_pct']:>7.1f}{a['within_1p5x_oracle_pct']:>10.1f}"
              f"{a['moves_mean']:>8.2f}{a['fwd_mean'] or 0:>7.2f}{a['turns_mean'] or 0:>7.2f}"
              f"{a['looks_mean'] or 0:>7.2f}{a['moves_per_oracle_mean'] or 0:>8.3f}{a['errors']:>5}")
    print()
    for arm, delta in summary["paired_vs_baseline"].items():
        print(f"  {arm:<11} Δmoves {delta['moves_delta_mean']:>+7.2f}  CI95 [{delta['moves_delta_ci95'][0]:+.2f}, "
              f"{delta['moves_delta_ci95'][1]:+.2f}]  (both {delta['n_both_completed']}, "
              f"only-base {delta['n_only_baseline']}, only-arm {delta['n_only_arm']}) -> {delta['verdict']}")
    print(f"\nwrote {out_path}")


if __name__ == "__main__":
    main()
