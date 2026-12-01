import pytest

import test_brain_node_modes as m
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.scan_explorer import ScanExplorer, _edge
from echomaze_brain.core.types import CellObservation, Direction, PlannedAction, Pose, Primitive, WallState


@pytest.fixture
def make():
    hs = []

    def _make():
        gt = generate_perfect_maze(4, 4, seed=5)
        h = m.Harness(gt, 4, 4)
        h.brain.front_settle_s = 0.001
        hs.append(h)
        return h

    yield _make
    for h in hs:
        h.close()


def test_two_certain_near_flank_echoes_promote_wall():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    obs = CellObservation({"L": True}, side_mm=(100.0, None))
    scan.observe(pose, obs)
    scan.observe(pose, obs)
    assert maze.get_wall_state(1, 1, Direction.WEST) == WallState.WALL
    assert any("via flank 100 mm" in entry for entry in scan.edge_log)


def test_uncertain_and_far_flank_echoes_do_not_promote():
    for mm, certain in ((100.0, False), (300.0, True)):
        maze = MazeMap(3, 3, known_border=False)
        pose = Pose(1, 1, Direction.NORTH)
        scan = ScanExplorer(maze, (1, 1))
        obs = CellObservation({"L": True}, side_mm=(mm, None))
        scan.observe(pose, obs, pose_certain=certain)
        scan.observe(pose, obs, pose_certain=certain)
        assert maze.get_wall_state(1, 1, Direction.WEST) == WallState.UNKNOWN


def test_flank_never_promotes_open():
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    obs = CellObservation({"L": False}, side_mm=(100.0, None))
    scan.observe(pose, obs)
    scan.observe(pose, obs)
    assert maze.get_wall_state(1, 1, Direction.WEST) == WallState.UNKNOWN


def test_seed578879_mismatch_withheld_fwd_keeps_flank_looks_uncertain(make, monkeypatch):
    """REAL seed-578879 sequence (R30b).

    FWD (1,2,E)->(1,3,E); travel verdict MISMATCH k=1 (pre 1142 mm -> post 621 mm: travelled
    521 mm vs commanded 365 mm) with anchor UNKNOWN, so the front-range correction is WITHHELD.
    The old code only bumped travel_unverified and left pose_certain=True, so the next two
    REOBSERVE flank looks (left sonar grazing a corner at 164/166 mm while the robot was
    ~112 mm off-centre laterally) promoted the wrong WALL on edge (1,3,NORTH) - ground truth
    OPEN. The fix latches the provisional mechanism until re-anchor, so the looks never
    increment certain_looks and can never promote the WALL; a later re-anchored certain look
    can still set it."""
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (1, 3))
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 2, Direction.EAST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"

    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(1, 3, Direction.EAST)

    pre = [1142.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [621.0] * 3)

    assert h._verify_after_fwd(nav, pre, 1) is True

    # R30b: the withheld correction must latch provisional (the old code left certain=True here)
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert scan.pose_provisional is True

    # The two REOBSERVE looks of the seed: left flank 164/166 mm corner graze, right 529/530 mm
    obs1 = CellObservation({"L": True, "F": False, "R": False}, side_mm=(164.0, 529.0), front_state=("echo", 621.0))
    obs2 = CellObservation({"L": True, "F": False, "R": False}, side_mm=(166.0, 530.0), front_state=("echo", 620.0))
    nav._step_scan_continue(obs1)
    nav._step_scan_continue(obs2)

    edge_key = _edge(1, 3, Direction.NORTH)
    ev = scan._evidence.get(edge_key)
    assert ev is not None and ev.certain_looks == 0
    assert maze.get_wall_state(1, 3, Direction.NORTH) == WallState.UNKNOWN

    # Re-anchor (head-on front-range anchor after a later FWD, or an accepted Markov
    # confirmation): certain looks count again and the edge can still be set.
    nav.mark_anchor()
    honest = CellObservation({"L": True, "F": False, "R": False}, side_mm=(100.0, None), front_state=("echo", 700.0))
    nav._step_scan_continue(honest)
    nav._step_scan_continue(honest)
    assert maze.get_wall_state(1, 3, Direction.NORTH) == WallState.WALL


def test_consistent_fwd_then_flank_looks_still_promote_wall(make, monkeypatch):
    """Control (no loss of mapping power): a FWD whose travel verdict is CONSISTENT keeps the
    pose certain, so the SAME two flank looks at 164/166 mm still write the wall. The only
    difference from the seed-578879 test is the verified travel."""
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (1, 3))
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 2, Direction.EAST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"

    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(1, 3, Direction.EAST)

    pre = [766.0] * 3          # travelled 365 mm exactly: CONSISTENT, both echoes in the ruler window
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [401.0] * 3)

    assert h._verify_after_fwd(nav, pre, 1) is True
    assert nav.pose_provisional is False
    assert nav.pose_certain is not False

    obs1 = CellObservation({"L": True, "F": False, "R": False}, side_mm=(164.0, 529.0), front_state=("echo", 621.0))
    obs2 = CellObservation({"L": True, "F": False, "R": False}, side_mm=(166.0, 530.0), front_state=("echo", 620.0))
    nav._step_scan_continue(obs1)
    nav._step_scan_continue(obs2)

    assert maze.get_wall_state(1, 3, Direction.NORTH) == WallState.WALL
    ev = scan._evidence.get(_edge(1, 3, Direction.NORTH))
    assert ev is not None and ev.certain_looks >= 2


def test_navigator_scan_observe_under_provisional_or_markov_keeps_flank_uncertain():
    """Verify that Navigator propagates provisional and Markov-unresolved state to ScanExplorer,
    preventing flank looks from being counted as certain."""
    maze = MazeMap(6, 6, known_border=False)
    pose = Pose(1, 3, Direction.EAST)
    scan = ScanExplorer(maze, (1, 3))
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, max_front_looks=2)
    nav.pose_provisional = True
    nav.pose_certain = False

    obs = CellObservation({"L": True, "F": False, "R": False}, side_mm=(166.0, 530.0), front_state=("echo", 620.0))
    nav._step_scan_continue(obs)
    nav._step_scan_continue(obs)

    edge_key = _edge(1, 3, Direction.NORTH)
    ev = nav.scan._evidence.get(edge_key)
    assert ev is not None
    assert ev.certain_looks == 0
    assert maze.get_wall_state(1, 3, Direction.NORTH) == WallState.UNKNOWN
