"""ZC-MARKOV (2026-11-27): provisional connectivity - crossings the robot made without a trusted pose are passable for
planning and never written to the map - and the end of OPEN traversals recorded under a recovering pose.
Each test names the batch whose log it stands for. Evidence: the Markov recovery investigation (sections 6, 7 and 9)."""

import pytest

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
from echomaze_brain.core.navigator import NavMode, Navigator, NavStatus, TRAVEL_UNVERIFIED_REASON
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome, _edge
from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState

S, N, E, W = Direction.SOUTH, Direction.NORTH, Direction.EAST, Direction.WEST


def look(walls, heading, front=None, sides=None):
    return CellObservation(dict(walls), heading=heading, front_state=front, side_mm=sides)


# =====================================================================================================
# A. Provisional connectivity: never on the map, passable for planning (batch-1795801288024559433 seed 495787)
# =====================================================================================================

def _corridor_scan():
    """Root (4,3); the robot drove (5,5) -> (4,5) -> (3,5) -> (2,5) south down a far-echo corridor (495787, L91-L161).
    Only (5,5,S) is on the map; the two recovery moves had no CONSISTENT travel verdict, so (4,5,S) and (3,5,S) are
    UNKNOWN."""
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (4, 3))
    maze.set_wall(4, 3, N, WallState.OPEN, confidence=1.0)
    maze.set_wall(5, 3, E, WallState.OPEN, confidence=1.0)
    maze.set_wall(5, 4, E, WallState.OPEN, confidence=1.0)
    maze.set_wall(5, 5, S, WallState.OPEN, confidence=1.0)
    return maze, scan


def test_unrecorded_recovery_travel_ends_disconnected_on_the_tree():
    """The defect: the robot stands two cells behind edges the map never saw (495787, L165)."""
    maze, scan = _corridor_scan()
    decision = scan.decide(Pose(2, 5, S), pose_certain=False)
    assert decision.outcome == ScanOutcome.INCOMPLETE
    assert decision.reason == "current cell disconnected from scan start"


def test_provisional_crossing_keeps_the_scan_alive_and_the_map_untouched():
    maze, scan = _corridor_scan()
    assert scan.record_provisional_traversal(4, 5, S) is True
    assert scan.record_provisional_traversal(3, 5, S) is True
    # The map is not touched: both edges stay UNKNOWN and are still frontiers to survey.
    assert maze.get_wall_state(4, 5, S) == WallState.UNKNOWN
    assert maze.get_wall_state(3, 5, S) == WallState.UNKNOWN
    assert scan.is_provisional(4, 5, S) and scan.is_provisional(3, 5, S)
    # (2,5) is one edge name from either side: the canonical key makes it the same provisional crossing.
    assert scan.is_provisional(2, 5, N)
    decision = scan.decide(Pose(2, 5, S), pose_certain=False)
    assert decision.outcome != ScanOutcome.INCOMPLETE
    # Reachability as published is unchanged: the crossing bridges planning only.
    assert (2, 5) not in scan._reachable()
    assert scan.progress()["reachable_cells"] == 5


def test_provisional_reach_only_follows_noted_crossings_that_are_not_walls():
    maze, scan = _corridor_scan()
    assert scan._reachable() == {(4, 3), (5, 3), (5, 4), (5, 5), (4, 5)}      # (4,5) is reached through (5,5,S)
    scan.record_provisional_traversal(4, 5, S)
    assert scan._provisional_reach(scan._reachable()) == {(3, 5)}
    scan.record_provisional_traversal(3, 5, S)
    assert scan._provisional_reach(scan._reachable()) == {(3, 5), (2, 5)}
    # A provisional note on an edge the map now says WALL is not passable and is dropped by the next note.
    maze.set_wall(4, 5, S, WallState.WALL, confidence=1.0)
    assert scan._provisional_reach(scan._reachable()) == set()
    assert scan.record_provisional_traversal(4, 5, S) is False
    assert not scan.is_provisional(4, 5, S)


def test_verified_traversal_replaces_the_provisional_note_with_a_real_open_edge():
    maze, scan = _corridor_scan()
    scan.record_provisional_traversal(4, 5, S)
    scan.record_traversal(4, 5, S)
    assert maze.get_wall_state(4, 5, S) == WallState.OPEN
    assert not scan.is_provisional(4, 5, S)


def test_verified_wall_ends_a_provisional_crossing_of_the_same_edge():
    """A trusted k=0 wall stop after a recovery move: the robot cannot have crossed that edge."""
    maze, scan = _corridor_scan()
    scan.record_provisional_traversal(4, 5, S)
    scan.record_wall(4, 5, S)
    assert maze.get_wall_state(4, 5, S) == WallState.WALL
    assert not scan.is_provisional(4, 5, S)
    scan.record_provisional_traversal(3, 5, S)
    assert scan.decide(Pose(2, 5, S), pose_certain=False).reason == "current cell disconnected from scan start"


def test_blocked_and_unresolved_edges_are_never_passable_and_a_new_scan_forgets_crossings():
    maze, scan = _corridor_scan()
    scan.record_provisional_traversal(4, 5, S)
    scan.block_edge(4, 5, S, "FWD stalled 3x")
    assert not scan.is_provisional(4, 5, S)
    scan.record_provisional_traversal(4, 5, S)
    scan.mark_unresolved(4, 5, S, "parked")
    assert scan._provisional_reach(scan._reachable()) == set()
    scan.reset_retries()
    assert not scan.is_provisional(4, 5, S)


def test_pose_correction_demotion_keeps_a_real_traversal_as_provisional():
    """batch-1795362794356875429 seed 495787 (L786-L796): a CONSISTENT traversal recorded just before the correction was
    demoted with everything else, and the corrected cell was 'disconnected' by its own correction."""
    maze, scan = _corridor_scan()
    scan.record_traversal(4, 3, S)
    assert maze.get_wall_state(4, 3, S) == WallState.OPEN
    assert scan.demote_edges_after(scan._evidence[_edge(4, 3, S)].updated_t - 1.0) >= 1
    assert maze.get_wall_state(4, 3, S) == WallState.UNKNOWN
    assert scan.is_provisional(4, 3, S)
    assert (3, 3) in scan._provisional_reach(scan._reachable())


def test_scan_never_completes_over_a_provisional_edge_until_it_is_surveyed():
    maze = MazeMap(2, 1, known_border=False)
    scan = ScanExplorer(maze, (1, 0))
    for r, c, d in ((1, 0, S), (1, 0, E), (1, 0, W), (0, 0, N), (0, 0, E), (0, 0, W)):
        scan.record_wall(r, c, d)
    scan.record_provisional_traversal(1, 0, N, why="far-echo accepted")
    decision = scan.decide(Pose(1, 0, N))
    assert decision.outcome == ScanOutcome.REOBSERVE      # the UNKNOWN crossing is a frontier, not a completion
    assert scan.complete is False
    # Two certain head-on looks make it real OPEN; only then is the maze complete.
    far = look({"F": False}, N, front=("echo", 900.0))
    scan.observe(Pose(1, 0, N), far, pose_certain=True)
    scan.observe(Pose(1, 0, N), far, pose_certain=True)
    assert maze.get_wall_state(1, 0, N) == WallState.OPEN
    assert not scan.is_provisional(1, 0, N)
    assert scan.decide(Pose(1, 0, N)).outcome == ScanOutcome.COMPLETE


def test_travel_is_planned_through_a_provisional_crossing():
    """With the pose trusted again on the far side, the way back is through the provisional edges (planning view only)."""
    maze, scan = _corridor_scan()
    scan.record_provisional_traversal(4, 5, S)
    scan.record_provisional_traversal(3, 5, S)
    # everything around (2,5) except the way back is surveyed: the only frontier left is the provisional corridor
    for r, c, d in ((2, 5, S), (2, 5, E), (2, 5, W), (4, 5, E), (4, 5, W), (3, 5, E), (3, 5, W)):
        scan.record_wall(r, c, d)
    decision = scan.decide(Pose(2, 5, S))
    assert decision.outcome == ScanOutcome.MOVE
    assert decision.action.primitive == Primitive.TURN_180    # to face the way back; never HALT/"disconnected"
    assert maze.get_wall_state(4, 5, S) == WallState.UNKNOWN  # the map itself was not opened


def test_without_provisional_crossings_nothing_changes():
    """An edge the map already states is never noted, so ordinary scan travel leaves nothing to bridge."""
    maze, scan = _corridor_scan()
    assert scan.record_provisional_traversal(5, 5, S) is False
    assert scan._provisional_edges == {}
    decision = scan.decide(Pose(5, 5, S))
    assert decision.outcome == ScanOutcome.MOVE and decision.action.primitive != Primitive.HALT   # as on the tree


def test_a_wall_at_any_confidence_ends_a_provisional_crossing():
    """ZC-BRAIN tightening (review, 2026-11-28): passable only while the map says UNKNOWN.  A WALL at confidence
    0.5 on a noted crossing is not passable and not in the reach set - planning through a suspected wall would send a
    FWD into it.  A stated OPEN (any confidence) is not bridged either: the map already carries it."""
    maze, scan = _corridor_scan()
    assert scan.record_provisional_traversal(4, 5, S) is True
    assert scan._provisional_reach(scan._reachable()) == {(3, 5)}
    maze.set_wall(4, 5, S, WallState.WALL, confidence=0.5)
    assert not scan.is_provisional(4, 5, S)
    assert scan._provisional_reach(scan._reachable()) == set()
    assert scan.record_provisional_traversal(4, 5, S) is False, "nothing to bridge: the map states a wall"
    assert scan._provisional_edges == {}
    maze.set_wall(4, 5, S, WallState.OPEN, confidence=0.5)
    assert scan.record_provisional_traversal(4, 5, S) is False
    assert not scan.is_provisional(4, 5, S)
    maze.set_wall(4, 5, S, WallState.UNKNOWN, confidence=0.0)
    assert scan.record_provisional_traversal(4, 5, S) is True and scan.is_provisional(4, 5, S)


# =====================================================================================================
# A. Every SCAN forward move notes its crossing; a verified traversal under a recovering pose stays provisional
# =====================================================================================================

def test_scan_forward_move_through_an_unknown_edge_notes_a_provisional_crossing():
    maze, scan = _corridor_scan()
    nav = Navigator(maze, NavMode.SCAN, Pose(5, 5, S), scan=scan, use_absolute_heading=True)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(4, 5, S)
    assert not scan.is_provisional(5, 5, S)                 # (5,5,S) was already OPEN on the map
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)  # a recovery move into (4,5,S), still UNKNOWN on the map
    assert nav.pose == Pose(3, 5, S)
    assert scan.is_provisional(4, 5, S)
    assert maze.get_wall_state(4, 5, S) == WallState.UNKNOWN


def test_failed_or_non_scan_forward_moves_note_nothing():
    maze, scan = _corridor_scan()
    nav = Navigator(maze, NavMode.SCAN, Pose(5, 5, S), scan=scan, use_absolute_heading=True)
    before = nav.pose
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason_code=TRAVEL_UNVERIFIED_REASON)
    assert nav.pose == before
    assert scan._provisional_edges == {}
    goal_maze = MazeMap(6, 6, known_border=False)
    for r in range(6):
        for c in range(6):
            for d in Direction:
                goal_maze.set_wall(r, c, d, WallState.OPEN, confidence=1.0)
    traveller = Navigator(goal_maze, NavMode.A_TO_B, Pose(0, 0, E), goal_cells={(0, 3)})
    traveller.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert traveller.pose == Pose(0, 1, E)                  # no scan, no note, no error


@pytest.mark.parametrize("recovering", ["provisional", "markov"])
def test_verified_traversal_under_a_recovering_pose_is_never_written_open(recovering):
    """batch-1795426103205798176 seed 551644 (L29 correct WALL, L399 overwritten to OPEN by a recovery traversal)."""
    maze, scan = _corridor_scan()
    maze.set_wall(4, 5, S, WallState.WALL, confidence=1.0)
    assert maze.get_wall_state(4, 5, S) == WallState.WALL
    nav = Navigator(maze, NavMode.SCAN, Pose(5, 5, S), scan=scan, use_absolute_heading=True)
    if recovering == "provisional":
        nav.pose_provisional = True
    else:
        nav._markov_localizer = MarkovGridLocalizer(6, 6)
    nav.record_verified_traversal(4, 5, S)
    assert maze.get_wall_state(4, 5, S) == WallState.WALL   # a wall is a wall: the crossing is not even noted
    assert not scan.is_provisional(4, 5, S)
    nav.record_verified_traversal(3, 5, S)                  # an UNKNOWN edge: provisional, passable, never OPEN
    assert maze.get_wall_state(3, 5, S) == WallState.UNKNOWN
    assert scan.is_provisional(3, 5, S)


def test_verified_traversal_with_a_trusted_pose_is_written_open_as_before():
    maze, scan = _corridor_scan()
    nav = Navigator(maze, NavMode.SCAN, Pose(5, 5, S), scan=scan, use_absolute_heading=True)
    nav.record_verified_traversal(4, 5, S)
    assert maze.get_wall_state(4, 5, S) == WallState.OPEN
    assert not scan.is_provisional(4, 5, S)


def test_markov_pose_correction_needs_a_physical_anchor_before_writing_open():
    """Regression for stress seed 6: a wrong Markov correction wrote six false OPEN edges."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 0))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 0, N), scan=scan, use_absolute_heading=True)
    nav.pose_provisional = True

    class ResolvedElsewhere:
        markov_log = []

        def update(self, *args, **kwargs):
            return None

        def is_resolved(self, *args, **kwargs):
            return True, Pose(2, 1, N), 0.95, 0.02, 47.5

    nav._markov_localizer = ResolvedElsewhere()
    obs = look({"F": None, "L": None, "R": None}, N, front=("blind", None))

    nav._step_markov_recovery(obs)
    nav.record_verified_traversal(2, 1, N)

    assert nav.pose == Pose(2, 1, N)
    assert nav.pose_provisional and not nav.pose_certain
    assert maze.get_wall_state(2, 1, N) == WallState.UNKNOWN
    assert scan.is_provisional(2, 1, N)


def test_recovery_down_a_corridor_no_longer_ends_disconnected():
    """Navigator-level replay of the 495787 shape (L98-L165): withheld travel, four turns, two far-echo moves, then
    'step exhaustion: belief confirmed as candidate #1 … continuing scan provisional'. The tree's next decision was
    INCOMPLETE 'current cell disconnected from scan start'."""
    maze, scan = _corridor_scan()
    for r, c, d in ((5, 5, N), (5, 5, E)):
        scan.record_wall(r, c, d)
    nav = Navigator(maze, NavMode.SCAN, Pose(5, 5, S), scan=scan, use_absolute_heading=True)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    # the brain's travel latch after 'front-range correction withheld (unknown)': pose provisional (L100)
    nav.pose_provisional = True
    nav.scan.pose_provisional = True
    far = ("echo", 1049.0)
    actions = []
    # the first step creates the filter and plans step 1; each look carries the absolute heading
    for heading, walls, sides in ((S, {"L": True, "F": False, "R": False}, (104.0, 451.0)),
                                  (E, {"F": True, "L": False, "R": False}, (418.0, 995.0)),
                                  (N, {"L": False, "F": False, "R": True}, (452.0, 104.0)),
                                  (W, {"L": False, "F": False, "R": False}, (933.0, 379.0)),
                                  (S, {"L": True, "F": False, "R": False}, (102.0, 318.0))):
        actions.append(nav.step(look(walls, heading, ("echo", 56.0) if walls["F"] else far, sides)).primitive)
        nav.commit(PlannedAction(actions[-1]), True)
    assert actions == [Primitive.TURN_L90] * 4 + [Primitive.FWD_CELL] and nav.pose == Pose(3, 5, S)
    actions.append(nav.step(look({"L": True, "F": False, "R": True}, S, ("echo", 963.0), (94.0, 96.0))).primitive)
    nav.commit(PlannedAction(actions[-1]), True)
    assert actions[-1] == Primitive.FWD_CELL and nav.pose == Pose(2, 5, S)
    # six recovery steps are spent: the belief is the filter's own top, so the scan continues behind its own path
    final = nav.step(look({"L": True, "F": False, "R": False}, S, ("echo", 905.0), (95.0, 827.0)))
    assert nav.status != NavStatus.SCAN_INCOMPLETE, nav.fault_reason
    assert final.primitive in (Primitive.HALT, Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180)
    assert scan.is_provisional(4, 5, S) and scan.is_provisional(3, 5, S)
    assert maze.get_wall_state(4, 5, S) == WallState.UNKNOWN and maze.get_wall_state(3, 5, S) == WallState.UNKNOWN


# =====================================================================================================
# A. The brain's wiring: a CONSISTENT travel verdict under a recovering pose (brain_node.py, _verify_after_fwd)
# =====================================================================================================

import test_brain_node_modes as m  # noqa: E402  (the other brain tests build their node the same way)
from echomaze_brain.core.maze_generator import generate_perfect_maze  # noqa: E402


@pytest.fixture
def make():
    hs = []

    def _make(gt=None):
        if gt is None:
            gt = generate_perfect_maze(6, 6, seed=42)
        h = m.Harness(gt, 6, 6)
        h.brain.front_settle_s = 0.001
        hs.append(h)
        return h

    yield _make
    for h in hs:
        h.close()


def _recovering_nav(make, monkeypatch, provisional):
    """Seed 551644, L29 and L399: (2,2,W) is a correct WALL; the robot, one cell off, then makes a FWD that the ruler
    calls CONSISTENT (426 -> 61 mm: one cell) while the pose is recovering."""
    maze = MazeMap(6, 6, known_border=False)
    maze.set_wall(2, 2, W, WallState.WALL, confidence=1.0)
    scan = ScanExplorer(maze, (1, 2))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 2, E), scan=scan, use_absolute_heading=True)
    nav.pose_provisional = provisional
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    h.front_check_enabled = False
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [61.0, 61.0, 61.0])
    return h, nav, maze, scan


def test_consistent_recovery_forward_does_not_open_a_map_wall(make, monkeypatch):
    h, nav, maze, scan = _recovering_nav(make, monkeypatch, provisional=True)
    assert h._verify_after_fwd(nav, [426.0] * 3, 1) is True
    assert maze.get_wall_state(2, 2, W) == WallState.WALL        # the tree wrote OPEN here (seed 551644, L399)
    assert not scan.is_provisional(2, 1, E)


def test_consistent_recovery_forward_through_an_unknown_edge_stays_provisional(make, monkeypatch):
    h, nav, maze, scan = _recovering_nav(make, monkeypatch, provisional=True)
    maze.set_wall(2, 2, W, WallState.UNKNOWN, confidence=0.0)
    assert h._verify_after_fwd(nav, [426.0] * 3, 1) is True
    assert maze.get_wall_state(2, 2, W) == WallState.UNKNOWN     # passable for planning, never written OPEN
    assert scan.is_provisional(2, 1, E)


def test_consistent_forward_with_a_trusted_pose_is_still_a_verified_traversal(make, monkeypatch):
    h, nav, maze, scan = _recovering_nav(make, monkeypatch, provisional=False)
    maze.set_wall(2, 2, W, WallState.UNKNOWN, confidence=0.0)
    assert h._verify_after_fwd(nav, [426.0] * 3, 1) is True
    assert maze.get_wall_state(2, 2, W) == WallState.OPEN        # as before the patch
    assert not scan.is_provisional(2, 1, E)
