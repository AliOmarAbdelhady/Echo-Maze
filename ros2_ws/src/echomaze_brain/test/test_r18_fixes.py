"""
Tests for Round 18 RCA fixes:
1. R18 Fix 3: k=0 physical wall stop revert requires post reading <= 120 mm OR
   confirmed end wall in map. Corridor grazes at 400+ mm never revert travel.
2. Tight-wall pivot scrub hazard: when a pivot is commanded with min(L, R) < 60 mm,
   mark pose_certain = False after turn and log warning.
"""

import math
import time
import pytest

import test_brain_node_modes as m
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import (
    CellObservation,
    Direction,
    PlannedAction,
    Pose,
    Primitive,
    WallState,
)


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


def test_k0_revert_guard_far_echo_does_not_revert(make, monkeypatch):
    """R18 Fix 3: A k=0 mismatch with post reading 463 mm (> 120 mm) on an unconfirmed edge
    does NOT revert the pose to start cell; travel is withheld/unverified."""
    maze = MazeMap(6, 6, known_border=False)
    # Start at (3, 0) North; believed pose has advanced to (4, 0) North after FWD
    advanced_pose = Pose(4, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (3, 0))
    nav = Navigator(maze, NavMode.SCAN, advanced_pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    h.front_check_enabled = False  # Isolate travel ruler check

    # Seed 495787 condition: pre=619, post=463 mm
    pre = [619.0, 619.0, 619.0]
    post = [463.0, 463.0, 463.0]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_recent_side_mm", lambda *a, **k: None)

    verified = h._verify_after_fwd(nav, pre, 1)

    assert verified is True
    # Pose must NOT be reverted to (3, 0)
    assert nav.pose == advanced_pose
    assert nav.unverified_fwd == 1


def test_k0_revert_guard_near_wall_reverts(make, monkeypatch):
    """R18 Fix 3: A k=0 mismatch with post reading <= 120 mm (physical wall stop)
    reverts the pose to the start cell."""
    maze = MazeMap(6, 6, known_border=False)
    advanced_pose = Pose(4, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (3, 0))
    nav = Navigator(maze, NavMode.SCAN, advanced_pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    h.front_check_enabled = False

    # Near wall collision: pre=61 mm, post=61 mm (k=0, post <= 120 mm)
    pre = [61.0, 61.0, 61.0]
    post = [61.0, 61.0, 61.0]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_recent_side_mm", lambda *a, **k: None)

    verified = h._verify_after_fwd(nav, pre, 1)

    assert verified is True
    # Pose is reverted to start cell (3, 0)
    assert nav.pose == Pose(3, 0, Direction.NORTH)


def test_k0_revert_guard_confirmed_wall_reverts(make, monkeypatch):
    """R18 Fix 3: A k=0 mismatch with a confirmed wall in the map (conf >= 0.8)
    reverts the pose even if post reading is > 120 mm (up to pitch + 150 mm)."""
    maze = MazeMap(6, 6, known_border=False)
    # Mark edge at (3, 0, NORTH) as confirmed WALL
    maze.set_wall(3, 0, Direction.NORTH, WallState.WALL, confidence=1.0)

    advanced_pose = Pose(4, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (3, 0))
    nav = Navigator(maze, NavMode.SCAN, advanced_pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    h.front_check_enabled = False

    # Pre=250 mm, post=250 mm (k=0, post <= 515 mm, confirmed wall)
    pre = [250.0, 250.0, 250.0]
    post = [250.0, 250.0, 250.0]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_recent_side_mm", lambda *a, **k: None)

    verified = h._verify_after_fwd(nav, pre, 1)

    assert verified is True
    assert nav.pose == Pose(3, 0, Direction.NORTH)


def test_tight_pivot_scrub_hazard_marks_uncertain(make, monkeypatch):
    """Slice 2: A pivot commanded with min(L, R) < 60 mm marks nav.pose_certain = False."""
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    nav.pose_certain = True

    # Pre-turn side reading has Right sonar = 31 mm (< 60 mm scrub hazard)
    turn_pre_tight = {"L": 100.0, "R": 31.0}
    # Post-turn readings centered
    turn_post_centered = {"L": 100.0, "R": 100.0, "F": 1000.0}

    def mock_recent_side(side, **_kw):
        if hasattr(h, "_in_post_turn") and h._in_post_turn:
            return turn_post_centered.get(side)
        return turn_pre_tight.get(side)

    monkeypatch.setattr(h, "_recent_side_mm", mock_recent_side)
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: 1000.0)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_resense", lambda: True)

    def mock_wait_fresh(t):
        h._in_post_turn = True

    monkeypatch.setattr(h, "_wait_fresh_front_sample", mock_wait_fresh)

    action = PlannedAction(Primitive.TURN_L90)
    monkeypatch.setattr(nav, "step", lambda obs: action)
    h._latest_obs = CellObservation({"F": False, "L": True, "R": True})
    h._test_tick()

    # Tight wall pivot must mark pose_certain = False
    assert nav.pose_certain is False


def test_wide_pivot_maintains_certainty(make, monkeypatch):
    """Slice 2: A pivot with side clearance >= 60 mm maintains pose_certain = True."""
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)

    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    nav.pose_certain = True

    # Pre-turn sides are clear (100 mm each >= 60 mm)
    turn_pre_clear = {"L": 100.0, "R": 100.0}
    turn_post_clear = {"L": 100.0, "R": 100.0, "F": 1000.0}

    def mock_recent_side(side, **_kw):
        if hasattr(h, "_in_post_turn") and h._in_post_turn:
            return turn_post_clear.get(side)
        return turn_pre_clear.get(side)

    monkeypatch.setattr(h, "_recent_side_mm", mock_recent_side)
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: 1000.0)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_resense", lambda: True)

    def mock_wait_fresh(t):
        h._in_post_turn = True

    monkeypatch.setattr(h, "_wait_fresh_front_sample", mock_wait_fresh)

    action = PlannedAction(Primitive.TURN_L90)
    monkeypatch.setattr(nav, "step", lambda obs: action)
    h._latest_obs = CellObservation({"F": False, "L": True, "R": True})
    h._test_tick()

    # Clear turn keeps pose_certain = True
    assert nav.pose_certain is True
