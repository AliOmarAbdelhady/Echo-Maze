#!/usr/bin/env python3
"""
EchoMaze L3 grid simulator: drives the REAL ScanExplorer on a pure-Python grid.

No Gazebo, no ROS. The maze comes from the soak-test generator (tools/gen_maze_world.py), the
robot is a perfect oracle (ideal localisation, ideal wall bits from the truth), and every
sensing / planning decision is made by echomaze_brain.core.scan_explorer.ScanExplorer exactly
as the brain runs it. Only travel steps can be replaced, by a ``policy`` object, so a new
frontier choice is compared against today's on equal terms.

Cost model (one decision of ScanExplorer.decide() = one primitive):
  look    = a REOBSERVE: one stationary sample window
  fwd     = FWD_CELL: one cell of travel
  turn    = TURN_L90 / TURN_R90 / TURN_180: one pivot
``moves`` = fwd + turn is the design doc's metric ("steps and turns to complete").
"""

from __future__ import annotations

import math
import random
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
BRAIN_SRC = REPO_ROOT / "ros2_ws" / "src" / "echomaze_brain"
for path in (BRAIN_SRC, REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from echomaze_brain.core.flood_fill import INF, flood_fill          # noqa: E402
from echomaze_brain.core.maze_map import MazeMap                    # noqa: E402
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome   # noqa: E402
from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState  # noqa: E402
from echomaze_brain.core.why_feed import action_direction           # noqa: E402

Cell = Tuple[int, int]
PITCH_MM = 365.0
SONAR_MAX_MM = 4000.0          # HC-SR04 range: farther, or nothing at all, reads as "blind"
WALL_ECHO_MM = 60.0            # a wall one post away (the robot re-centres ~60 mm off it)
PROBE_MM = 40.0                # firmware back-off after a pivot (the brain passes the measured value)

# The soak runs (logs/soak/heldout-scan/*/seeds.json): square 4x4 .. 8x8, loops 0.0 or 0.3.
SIZES = ((4, 4), (5, 5), (6, 6), (8, 8))
LOOP_FRACTIONS = (0.0, 0.3)


def _wall_state(wall: bool) -> WallState:
    return WallState.WALL if wall else WallState.OPEN


def truth_map(rows: int, cols: int, seed: int, loops: float = 0.0,
              exit_opening: Optional[Tuple[int, int, str]] = None,
              start_cell: Cell = (0, 0), start_heading: str = "N", seal_start: bool = False) -> Tuple[MazeMap, Cell, Direction]:
    """A maze from the soak generator as a MazeMap whose every edge is the truth.

    ``seal_start`` is False as in the soak runs (``--no-seal-start``: faithful topology).
    """
    from tools.gen_maze_world import MazeGenerator

    generator = MazeGenerator(rows, cols, seed=seed, loop_fraction=loops, start_cell=tuple(start_cell),
                              exit_opening=exit_opening, start_heading=start_heading, seal_start=seal_start)
    generator.generate()
    maze = MazeMap(rows, cols, known_border=True)
    for r in range(rows):
        for c in range(cols):
            walls = generator.grid[r][c]
            maze.set_wall(r, c, Direction.NORTH, _wall_state(walls.north), confidence=1.0)
            maze.set_wall(r, c, Direction.EAST, _wall_state(walls.east), confidence=1.0)
            if r == 0:
                maze.set_wall(r, c, Direction.SOUTH, _wall_state(walls.south), confidence=1.0)
            if c == 0:
                maze.set_wall(r, c, Direction.WEST, _wall_state(walls.west), confidence=1.0)
    maze.known_border = all(
        maze.get_wall_state(r, c, d) == WallState.WALL
        for r in range(rows) for c in range(cols) for d in maze.border_edges(r, c))
    return maze, tuple(start_cell), Direction.from_str(start_heading)


def ray_mm(truth: MazeMap, pose: Pose, direction: Direction) -> Optional[float]:
    """Distance to the first wall along ``direction`` from the robot's cell centre.

    None when the ray leaves the maze or exceeds the sonar range (the open-field "blind" reading).
    """
    dr, dc = direction.delta
    r, c, hops = pose.r, pose.c, 0
    while truth.is_inside(r, c):
        state = truth.get_wall_state(r, c, direction)
        if state == WallState.WALL:
            return (hops + 0.5) * PITCH_MM
        if state != WallState.OPEN:
            raise ValueError("truth map has an UNKNOWN edge")
        r, c, hops = r + dr, c + dc, hops + 1
        if (hops + 0.5) * PITCH_MM > SONAR_MAX_MM:
            return None
    return None


def oracle_observation(truth: MazeMap, pose: Pose) -> CellObservation:
    """What a perfect robot would report standing in ``pose``: left / front / right of the truth."""
    heading = pose.heading
    walls = {key: truth.get_wall_state(pose.r, pose.c, heading.relative_to_absolute(key)) == WallState.WALL
             for key in ("L", "F", "R")}
    front = ray_mm(truth, pose, heading)
    left = ray_mm(truth, pose, heading.turn_left())
    right = ray_mm(truth, pose, heading.turn_right())
    return CellObservation(
        walls=walls, pose=pose, confidence=1.0,
        front_state=("echo", front) if front is not None else ("blind", None),
        side_mm=(left, right),
    )


@dataclass
class ScanResult:
    completed: bool
    outcome: str
    reason: str
    fwd: int = 0
    turns: int = 0
    turn_deg: int = 0
    looks: int = 0
    cells_reachable: int = 0
    cells_surveyed: int = 0
    decisions: List[str] = field(default_factory=list)
    seconds: float = 0.0

    @property
    def moves(self) -> int:
        return self.fwd + self.turns

    @property
    def primitives(self) -> int:
        return self.fwd + self.turns + self.looks


def run_scan(truth: MazeMap, start: Cell, heading: Direction, policy=None, *,
             max_primitives: Optional[int] = None, trace: bool = False,
             on_step: Optional[Callable[[ScanExplorer, Pose, ScanResult, str], None]] = None,
             scan: Optional[ScanExplorer] = None) -> ScanResult:
    """Scan ``truth`` from ``start`` with the real ScanExplorer. ``policy.travel_step(pose, scan)`` may
    replace the direction of a travel step; looks, guards and the completion gate stay the explorer's.

    ``on_step(scan, pose, result, event)`` is called after every primitive with event
    ``"look"`` / ``"turn"`` / ``"fwd"`` (used to snapshot partial maps).
    """
    limit = max_primitives if max_primitives is not None else 40 * truth.height * truth.width
    if scan is None:
        scan = ScanExplorer(MazeMap(truth.height, truth.width, known_border=False), start)
    pose = Pose(start[0], start[1], heading)
    result = ScanResult(completed=False, outcome="", reason="")
    pending_probe = False
    began = time.perf_counter()

    def note(event: str) -> None:
        if trace:
            result.decisions.append(f"{event}@({pose.r},{pose.c},{pose.heading.label})")
        if on_step is not None:
            on_step(scan, pose, result, event)

    while result.primitives < limit:
        decision = scan.decide(pose)
        if decision.outcome == ScanOutcome.REOBSERVE:
            if pending_probe:                       # the brain records the pivot back-off before the look
                scan.record_probe(pose.r, pose.c, pose.heading, displaced_mm=PROBE_MM)
                pending_probe = False
            scan.observe(pose, oracle_observation(truth, pose))
            result.looks += 1
            note("look")
            continue
        if decision.outcome in (ScanOutcome.COMPLETE, ScanOutcome.INCOMPLETE):
            result.outcome = decision.outcome.value
            result.reason = decision.reason
            result.completed = decision.outcome == ScanOutcome.COMPLETE
            break
        action = decision.action
        if policy is not None and truth.get_wall_state(pose.r, pose.c, action_direction(action, pose.heading)) == WallState.OPEN:
            action = policy.travel_step(pose, scan)       # a travel step: the direction may be replaced
        target_direction = action_direction(action, pose.heading)
        if action.primitive == Primitive.FWD_CELL:
            for _ in range(max(1, action.count)):
                if truth.get_wall_state(pose.r, pose.c, pose.heading) != WallState.OPEN:
                    raise RuntimeError(f"policy drove into a wall at {pose}")
                scan.record_traversal(pose.r, pose.c, pose.heading)
                pose = pose.forward()
                result.fwd += 1
                note("fwd")
        elif action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180):
            degrees = {Primitive.TURN_L90: 90, Primitive.TURN_R90: 90, Primitive.TURN_180: 180}[action.primitive]
            pose = Pose(pose.r, pose.c, target_direction)
            result.turns += 1
            result.turn_deg += degrees
            pending_probe = True
            note("turn")
        else:
            raise RuntimeError(f"unexpected action {action}")
    else:
        result.outcome, result.reason = "BUDGET", f"more than {limit} primitives"
    progress = scan.progress()
    result.cells_reachable = progress["reachable_cells"]
    result.cells_surveyed = progress["surveyed_cells"]
    result.seconds = time.perf_counter() - began
    return result


# --- the optimum this cost model allows ------------------------------------------------------

def oracle_cost(truth: MazeMap, start: Cell, heading: Direction) -> Dict[str, int]:
    """A depth-first scan that knows the maze: shallow branches first, the deepest branch last.

    Taking the deepest branch last means the scan never has to drive back out of it. On a tree
    that gives the fewest forward steps any scan can take, 2 * (N - 1) - depth of the final
    cell, so this is the reference for "completed within x1.xx of the best possible".
    """
    adjacency: Dict[Cell, List[Tuple[Cell, Direction]]] = {}
    for r in range(truth.height):
        for c in range(truth.width):
            adjacency[r, c] = [((r + d.delta[0], c + d.delta[1]), d) for d in Direction
                               if truth.get_wall_state(r, c, d) == WallState.OPEN]
    total = truth.height * truth.width
    if total == 1 or not adjacency[start]:
        return {"fwd": 0, "turns": 0, "moves": 0}
    state = {"fwd": 0, "turns": 0, "heading": heading, "cell": start}
    visited = {start}

    def depth(cell: Cell) -> int:
        """Longest chain below ``cell`` that does not pass through an already visited cell."""
        best = 0
        stack = [(cell, 0)]
        seen = {cell}
        while stack:
            place, hops = stack.pop()
            best = max(best, hops)
            for neighbour, _direction in adjacency[place]:
                if neighbour not in visited and neighbour not in seen:
                    seen.add(neighbour)
                    stack.append((neighbour, hops + 1))
        return best

    def turn_to(direction: Direction) -> None:
        if direction != state["heading"]:
            state["turns"] += 1
            state["heading"] = direction

    def walk(cell: Cell) -> None:
        children = [(n, d) for n, d in adjacency[cell] if n not in visited]
        children.sort(key=lambda item: depth(item[0]))            # deepest branch last
        for child, direction in children:
            if len(visited) == total:
                return
            turn_to(direction)
            state["fwd"] += 1
            state["cell"] = child
            visited.add(child)
            walk(child)
            if len(visited) == total:
                return                                          # the last branch ended the scan: no way back
            turn_to(direction.turn_180())
            state["fwd"] += 1
            state["cell"] = cell

    walk(start)
    assert len(visited) == total, f"oracle visited {len(visited)} of {total} cells"
    return {"fwd": state["fwd"], "turns": state["turns"], "moves": state["fwd"] + state["turns"]}


def lower_bound_fwd(truth: MazeMap, start: Cell) -> Optional[int]:
    """Fewest forward steps for a perfect maze (a tree): 2 * (N - 1) - the deepest cell from ``start``.
    None when the maze has loops, where shortcuts allow a shorter walk."""
    cells = truth.height * truth.width
    open_edges = sum(truth.get_wall_state(r, c, d) == WallState.OPEN
                     for r in range(truth.height) for c in range(truth.width)
                     for d in (Direction.NORTH, Direction.EAST))
    if open_edges != cells - 1:
        return None
    distances = flood_fill(truth, {start}, treat_unknown_as_open=False)
    deepest = max(distances.values())
    return None if deepest >= INF else 2 * (cells - 1) - deepest


# --- maze sets --------------------------------------------------------------------------------

def sample_maze(spec: Tuple[int, int, int, float, int]) -> Dict[str, object]:
    """One maze of the evaluation set. ``spec`` = (rows, cols, seed, loops, start_index)."""
    rows, cols, seed, loops, start_index = spec
    start = (start_index // cols, start_index % cols)
    heading = Direction(seed % 4)
    truth, start, heading = truth_map(rows, cols, seed, loops, start_cell=start, start_heading=heading.label)
    return {"rows": rows, "cols": cols, "seed": seed, "loops": loops, "truth": truth,
            "start": start, "heading": heading}


def make_specs(count: int, seed: int, sizes=SIZES, loops=LOOP_FRACTIONS, non_square: bool = True) -> List[Tuple]:
    """Deterministic maze specs: sizes and loop fractions alternate like the soak matrix, the start
    cell and heading vary, and every maze seed is unique."""
    rng = random.Random(seed)
    shapes = list(sizes)
    if non_square:
        shapes += [(4, 6), (6, 4), (5, 7), (7, 5), (6, 8), (8, 6)]
    used = set()
    specs = []
    while len(specs) < count:
        shape = shapes[len(specs) % len(shapes)]
        maze_seed = rng.randrange(1, 10_000_000)
        if maze_seed in used:
            continue
        used.add(maze_seed)
        loop_fraction = loops[len(specs) % len(loops)]
        specs.append((shape[0], shape[1], maze_seed, loop_fraction, rng.randrange(shape[0] * shape[1])))
    return specs
