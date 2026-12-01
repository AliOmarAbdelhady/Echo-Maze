"""R3 look policy (2026-11-20 replay RCA): pivots are the scan's scrub budget.

Every pivot scrubs the skid-steer chassis (415 measured: mean 27.8 mm, p90 57, max 112;
per cell visit 1/2/3 turns accumulate to p90 47/68/100 mm). The batch-7 diagnostic replays
wasted them: A1 (0,2) pivoted 540 deg in one cell (L90-180-R90-180), A1 (0,1) and A2 ran
cancelling TURN_180 pairs, A3 used 9 x TURN_180. These tests pin the new policy:
  * the look tour of one cell visit minimises the total pivot angle,
  * no two pivots of a visit cancel (180+180, L90+R90) - the re-look is deferred instead,
  * edges that a side sonar already proposed as WALL are visited last among equal-cost tours.
"""
import itertools

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome
from echomaze_brain.core.types import CellObservation, Direction, Pose, Primitive, WallState

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST


def _explorer():
    maze = MazeMap(5, 5, known_border=False)
    scan = ScanExplorer(maze, (2, 2))
    scan._visit_cell = (2, 2)
    return scan


def _simulate_visit(scan, start, candidates):
    """Execute the tour decision-by-decision like the brain would; returns [(target, pivot_deg)].

    A target equal to the current heading is a 0-deg REOBSERVE (not a pivot)."""
    scan._visit_heading = start
    scan._visit_prev_heading = None
    steps = []
    cur = start
    todo = list(candidates)
    while todo:
        if cur in todo:
            steps.append((cur, 0))
            todo.remove(cur)
            continue
        target = scan._plan_look_tour(cur, todo)
        if target is None:
            steps.append((None, None))       # deferred: refusing to pivot back
            break
        steps.append((target, scan._rot_cost(cur, target)))
        scan._visit_prev_heading = cur
        cur = target
        scan._visit_heading = cur
        todo.remove(target)
    return steps


def _brute_force_optimum(start, candidates):
    """Minimum total pivot angle over all visit orders (no cancellation constraint, no prev pivot)."""
    best = None
    for perm in itertools.permutations(candidates):
        seq = (start, *perm)
        cost = sum(ScanExplorer._rot_cost(seq[i], seq[i + 1]) for i in range(len(seq) - 1))
        if best is None or cost < best:
            best = cost
    return best


def test_look_tour_is_optimal_and_never_cancels():
    scan = _explorer()
    starts = [N, E, S, W]
    subsets = [
        list(combo)
        for size in (1, 2, 3, 4)
        for combo in itertools.combinations(starts, size)
    ]
    for start in starts:
        for candidates in subsets:
            seq = _simulate_visit(scan, start, candidates)
            assert all(t is not None for t, _ in seq), (
                f"start={start.name} cands={[d.name for d in candidates]}: a fresh visit never defers")
            total = sum(deg for _, deg in seq)
            assert total == _brute_force_optimum(start, candidates), (
                f"start={start.name} cands={[d.name for d in candidates]} seq={seq}: "
                f"{total} deg is not the minimum tour")
            # no cancelling pair: for consecutive real pivots a->b, b->c: c != a
            headings = [start] + [t for t, _ in seq]
            for i in range(1, len(headings) - 1):
                if seq[i - 1][1] != 0 and seq[i][1] != 0:
                    assert headings[i + 1] != headings[i - 1], (
                        f"cancelling pivot pair in {seq}")


def test_look_tour_all_four_unknowns_costs_270_not_540():
    """A1 (0,2) pivoted L90-180-R90-180 (540 deg) for four looks; the tour does it in 270."""
    scan = _explorer()
    seq = _simulate_visit(scan, N, [N, E, S, W])
    assert sum(deg for _, deg in seq) == 270
    assert seq[0] == (N, 0), "the head-on look at the current heading is free and comes first"


def test_look_tour_defers_a_cancelling_re_look():
    """A1 (0,1) / A2 pattern: after TURN_180 the only unknown left is the heading just left.

    Planning must refuse the twin 180 (and the L90+R90 twin): the edge keeps its remaining
    looks and the visit ends without the pair."""
    scan = _explorer()
    scan._visit_heading = N
    scan._visit_prev_heading = S          # the last pivot came S -> N: pivoting to S would cancel it
    assert scan._plan_look_tour(N, [S]) is None
    scan._visit_prev_heading = W          # L90+R90 twin
    assert scan._plan_look_tour(N, [W]) is None
    assert scan._plan_look_tour(N, [S]) is not None       # 180 to S is a fresh heading: allowed


def test_decide_never_returns_a_cancelling_turn_180_pair():
    """decide()-level: the twin TURN_180 must not be scheduled; the scan moves on instead."""
    maze = MazeMap(3, 3, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    # (1,1): only SOUTH unknown; WEST open (the way out to other frontiers).
    maze.set_wall(1, 1, N, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, E, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, W, WallState.OPEN, confidence=1.0)
    maze.set_wall(0, 1, N, WallState.WALL, confidence=1.0)      # neighbour (0,1) partly known
    pose = Pose(1, 1, N)
    scan.decide(pose)                                           # establishes the visit at (1,1)/N
    scan._visit_prev_heading = S                                # the robot pivoted S -> N to get here
    decision = scan.decide(pose)
    assert decision.action.primitive != Primitive.TURN_180, (
        "the twin of the executed TURN_180 must not be scheduled (R3)")
    assert decision.outcome == ScanOutcome.MOVE                  # leave toward the other frontier


def test_side_sonar_wall_proposals_are_looked_at_last():
    """Doctrine: a flank glance cannot confirm, but it CAN deprioritise: equal-cost tours visit
    the flank-proposed WALL edge last, so a possibly-OPEN edge is confirmed first."""
    maze = MazeMap(3, 3, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, N)
    # side-sonar proposal: WEST reads wall from the NORTH-facing pose (flank, head_on=False)
    scan.observe(pose, CellObservation({"L": True}))
    assert scan._flank_wall_proposed((1, 1), W)
    assert not scan._flank_wall_proposed((1, 1), E)
    scan._visit_cell = (1, 1)
    target = scan._plan_look_tour(N, [W, E])
    assert target == E, "the flank-proposed WALL edge (W) is visited last among equal-cost tours"
