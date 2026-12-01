"""Tests for Round 15 RCA fixes:
1. Deflected / lost-echo FWD verification in brain_node sets pose_provisional = True,
   pose_certain = False, and leaves pose unchanged.
2. Uncertain front looks do not burn the certain look budget in ScanExplorer.
3. Uncertain look cap of 3 terminates with INCOMPLETE.
4. Certain looks still count toward max_front_looks.
"""

import math
import pytest

import test_brain_node_modes as m
from echomaze_brain.core.front_check import TravelCheckParams
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome
from echomaze_brain.core.types import (
    CellObservation,
    Direction,
    Pose,
    WallState,
)


@pytest.fixture
def make():
    hs = []

    def _make(gt=None):
        if gt is None:
            gt = generate_perfect_maze(4, 4, seed=5)
        h = m.Harness(gt, 4, 4)
        h.brain.front_settle_s = 0.001
        hs.append(h)
        return h

    yield _make
    for h in hs:
        h.close()


def test_uncertain_look_does_not_burn_certain_budget():
    """Fix 2: Looks taken while uncertain count in _uncertain_front_looks, leaving _front_looks untouched."""
    maze = MazeMap(3, 3, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1), max_front_looks=4, max_uncertain_front_looks=3)

    obs = CellObservation({"F": True, "L": True, "R": True})

    # Take 2 uncertain looks
    scan.observe(pose, obs, pose_certain=False)
    scan.observe(pose, obs, pose_certain=False)

    edge = (1, 1, Direction.NORTH)
    assert scan._uncertain_front_looks.get(edge, 0) == 2
    assert scan._front_looks.get(edge, 0) == 0

    # Certain budget is completely unburned (4 remaining)
    assert scan._edge_lookable(1, 1, Direction.NORTH, pose_certain=True) is True

    # Now take a certain look
    scan.observe(pose, obs, pose_certain=True)
    assert scan._uncertain_front_looks.get(edge, 0) == 2
    assert scan._front_looks.get(edge, 0) == 1


def test_uncertain_cap_of_3_terminates():
    """Fix 2: 3 uncertain looks exhaust the uncertain budget and terminate with INCOMPLETE."""
    maze = MazeMap(1, 1, known_border=False)
    pose = Pose(0, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (0, 0), max_front_looks=4, max_uncertain_front_looks=3)

    # Observation with only front looking at an unknown edge; other directions mapped to WALL
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.SOUTH, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.WEST, WallState.WALL, 1.0)

    obs = CellObservation({"F": True})

    # 3 uncertain looks
    for _ in range(3):
        scan.observe(pose, obs, pose_certain=False)

    edge = (0, 0, Direction.NORTH)
    assert scan._uncertain_front_looks.get(edge, 0) == 3
    assert scan._front_looks.get(edge, 0) == 0

    # While uncertain, edge is no longer lookable
    assert scan._edge_lookable(0, 0, Direction.NORTH, pose_certain=False) is False

    # Decide while uncertain terminates INCOMPLETE
    decision = scan.decide(pose, pose_certain=False)
    assert decision.outcome == ScanOutcome.INCOMPLETE
    assert "unresolved edges after repeated observations" in decision.reason


def test_certain_look_still_counts():
    """Fix 2: Certain looks count toward max_front_looks (cap of 4) and terminate."""
    maze = MazeMap(1, 1, known_border=False)
    pose = Pose(0, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (0, 0), max_front_looks=4, max_uncertain_front_looks=3)

    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.SOUTH, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.WEST, WallState.WALL, 1.0)

    # Disputed observation so edge stays UNKNOWN after looks
    # Alternate wall and open observations to prevent confirming either
    for i in range(4):
        obs = CellObservation({"F": (i % 2 == 0)})
        scan.observe(pose, obs, pose_certain=True)

    edge = (0, 0, Direction.NORTH)
    assert scan._front_looks.get(edge, 0) == 4
    assert scan._uncertain_front_looks.get(edge, 0) == 0

    # Certain budget exhausted
    assert scan._edge_lookable(0, 0, Direction.NORTH, pose_certain=True) is False

    decision = scan.decide(pose, pose_certain=True)
    assert decision.outcome == ScanOutcome.INCOMPLETE
    assert "unresolved edges after repeated observations" in decision.reason


def test_deflected_fwd_sets_pose_provisional(make, monkeypatch):
    """Fix 1: FWD with yaw deflection Δ > 15° and NO_DATA sets pose_provisional=True,
    pose_certain=False, and leaves pose unchanged."""
    maze = MazeMap(4, 4, known_border=False)
    start_pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    nav.pose_certain = True
    nav.pose_provisional = False

    # Pre-samples valid > 500 mm, post-samples lost (NO_DATA)
    pre = [600.0, 600.0, 600.0]
    post = [None, None, None]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_recent_side_mm", lambda *a, **k: None)

    # Yaw deflected by 37° across FWD
    before_yaw = (100.0, 0.0)
    h._latest_yaw = (101.0, math.radians(37.0))

    verified = h._verify_after_fwd(nav, pre, 1, before_yaw=before_yaw)

    assert verified is True
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert nav.pose == start_pose  # Pose unchanged, not reverted to start or halted


def test_undeflected_no_data_fwd_behaves_as_before(make, monkeypatch):
    """Fix 1: Undeflected FWD with NO_DATA does not set pose_provisional or clear pose_certain."""
    maze = MazeMap(4, 4, known_border=False)
    start_pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    nav.pose_certain = True
    nav.pose_provisional = False

    # Pre-samples None, post-samples None (undeflected NO_DATA)
    pre = [None, None, None]
    post = [None, None, None]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_recent_side_mm", lambda *a, **k: None)

    # Yaw change across FWD is small (2°)
    before_yaw = (100.0, 0.0)
    h._latest_yaw = (101.0, math.radians(2.0))

    verified = h._verify_after_fwd(nav, pre, 1, before_yaw=before_yaw)

    assert verified is True
    assert nav.pose_provisional is False
    assert nav.pose_certain is True
    assert nav.pose == start_pose
