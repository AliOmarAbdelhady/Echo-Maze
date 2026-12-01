"""Unit tests for Builder Slice 1: Side-wall post-transition travel verification.

Tests cover:
  1. Left / Right WALL -> gap (post drop-off)
  2. Left / Right gap -> WALL (post rise-up)
  3. Continuous wall rejection (stall defence: steady wall != displacement)
  4. Both sides disagreeing (one says crossed, the other contradicts a known edge -> not verified)
  5. Low confidence map edges (conf < 0.8)
  6. Ambiguous readings (between 160 mm and 280 mm)
  7. Navigator integration (verifies this move only; never clears earlier uncertainty)
"""
import pytest

from echomaze_brain.core.front_check import (
    SidePostParams,
    check_side_post_transition,
    is_side_near,
    is_side_far,
)
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.types import Direction, Pose, WallState


def test_is_side_near_and_far():
    p = SidePostParams()
    # Near: 0 < mm <= 160
    assert is_side_near(50.0, p)
    assert is_side_near(160.0, p)
    assert not is_side_near(160.1, p)
    assert not is_side_near(None, p)
    assert not is_side_near(-5.0, p)
    assert not is_side_near(float("nan"), p)
    assert not is_side_near(float("inf"), p)

    # Far: None or mm >= 280 or non-finite
    assert is_side_far(None, p)
    assert is_side_far(float("inf"), p)
    assert is_side_far(280.0, p)
    assert is_side_far(350.0, p)
    assert not is_side_far(279.9, p)
    assert not is_side_far(100.0, p)

    # Transition zone: 160 < mm < 280 is neither near nor far
    assert not is_side_near(200.0, p)
    assert not is_side_far(200.0, p)


def test_left_wall_to_gap_verified_none_post():
    """Start L is WALL, target L is OPEN; pre is near, post is None (timeout/gap)."""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.OPEN, 1.0)
    start_r = (WallState.UNKNOWN, 0.0)
    target_r = (WallState.UNKNOWN, 0.0)

    ok, side, pre, post = check_side_post_transition(
        pre_l=110.0, post_l=None,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is True
    assert side == "L"
    assert pre == 110.0
    assert post is None


def test_left_wall_to_gap_verified_far_post():
    """Start L is WALL, target L is UNKNOWN; pre is near, post is far (350 mm)."""
    start_l = (WallState.WALL, 0.9)
    target_l = (WallState.UNKNOWN, 0.0)
    start_r = (WallState.UNKNOWN, 0.0)
    target_r = (WallState.UNKNOWN, 0.0)

    ok, side, pre, post = check_side_post_transition(
        pre_l=95.0, post_l=350.0,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is True
    assert side == "L"
    assert pre == 95.0
    assert post == 350.0


def test_right_wall_to_gap_verified():
    """Start R is WALL, target R is OPEN; pre is near, post is None."""
    start_l = (WallState.UNKNOWN, 0.0)
    target_l = (WallState.UNKNOWN, 0.0)
    start_r = (WallState.WALL, 1.0)
    target_r = (WallState.OPEN, 1.0)

    ok, side, pre, post = check_side_post_transition(
        pre_l=None, post_l=None,
        pre_r=105.0, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is True
    assert side == "R"
    assert pre == 105.0
    assert post is None


def test_left_gap_to_wall_verified():
    """Start L is OPEN, target L is WALL; pre is far, post is near."""
    start_l = (WallState.OPEN, 1.0)
    target_l = (WallState.WALL, 1.0)
    start_r = (WallState.UNKNOWN, 0.0)
    target_r = (WallState.UNKNOWN, 0.0)

    ok, side, pre, post = check_side_post_transition(
        pre_l=None, post_l=100.0,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is True
    assert side == "L"
    assert pre is None
    assert post == 100.0


def test_right_gap_to_wall_verified():
    """Start R is OPEN, target R is WALL; pre is far (400 mm), post is near (90 mm)."""
    start_l = (WallState.UNKNOWN, 0.0)
    target_l = (WallState.UNKNOWN, 0.0)
    start_r = (WallState.OPEN, 0.9)
    target_r = (WallState.WALL, 0.95)

    ok, side, pre, post = check_side_post_transition(
        pre_l=None, post_l=None,
        pre_r=400.0, post_r=90.0,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is True
    assert side == "R"
    assert pre == 400.0
    assert post == 90.0


def test_continuous_wall_both_sides_rejected():
    """Correction 1: Continuous wall -> wall tracking is NOT verified (stall also sees steady wall)."""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.WALL, 1.0)
    start_r = (WallState.WALL, 1.0)
    target_r = (WallState.WALL, 1.0)

    ok, side, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=102.0,
        pre_r=95.0, post_r=97.0,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is False


def test_one_side_transition_other_continuous_wall_accepted():
    """Left opens (doorway), right continues as solid wall without contradiction."""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.OPEN, 1.0)
    start_r = (WallState.WALL, 1.0)
    target_r = (WallState.WALL, 1.0)

    ok, side, pre, post = check_side_post_transition(
        pre_l=105.0, post_l=None,
        pre_r=100.0, post_r=102.0,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is True
    assert side == "L"
    assert pre == 105.0
    assert post is None


def test_disagreement_one_crossed_other_contradicts_target():
    """Left says crossed (WALL -> gap), but Right post-reading contradicts known target WALL."""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.OPEN, 1.0)
    start_r = (WallState.OPEN, 1.0)
    target_r = (WallState.WALL, 1.0)

    # Right post reads None (far) which contradicts target_r WALL
    ok, side, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=None,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is False


def test_disagreement_one_crossed_other_contradicts_start():
    """Left says crossed, but Right pre-reading contradicts known start WALL."""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.OPEN, 1.0)
    start_r = (WallState.WALL, 1.0)
    target_r = (WallState.WALL, 1.0)

    # Right pre reads None (far) which contradicts start_r WALL
    ok, side, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=None,
        pre_r=None, post_r=100.0,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is False


def test_low_confidence_rejected():
    """Start edge confidence below 0.8 must be rejected."""
    start_l = (WallState.WALL, 0.79)
    target_l = (WallState.OPEN, 1.0)
    start_r = (WallState.UNKNOWN, 0.0)
    target_r = (WallState.UNKNOWN, 0.0)

    ok, _, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=None,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is False


def test_target_wall_contradicts_gap():
    """Start L is WALL, but target L is also known WALL; post reading is None -> contradicts target!"""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.WALL, 1.0)
    start_r = (WallState.UNKNOWN, 0.0)
    target_r = (WallState.UNKNOWN, 0.0)

    ok, _, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=None,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is False


def test_ambiguous_reading_rejected():
    """Post reading in ambiguous dead-zone (200 mm) is neither near nor far."""
    start_l = (WallState.WALL, 1.0)
    target_l = (WallState.OPEN, 1.0)
    start_r = (WallState.UNKNOWN, 0.0)
    target_r = (WallState.UNKNOWN, 0.0)

    ok, _, _, _ = check_side_post_transition(
        pre_l=100.0, post_l=200.0,
        pre_r=None, post_r=None,
        start_l=start_l, target_l=target_l,
        start_r=start_r, target_r=target_r,
    )
    assert ok is False


def test_navigator_verify_side_post_travel():
    """verify_side_post_travel verifies the move but leaves unverified_fwd and pose_provisional untouched."""
    maze_map = MazeMap(4, 4)
    # Start at (0, 0) facing NORTH. Left is WEST, Right is EAST.
    # Set (0, 0, EAST) to WALL, (1, 0, EAST) to OPEN.
    maze_map.set_wall(0, 0, Direction.EAST, WallState.WALL, confidence=1.0)
    maze_map.set_wall(1, 0, Direction.EAST, WallState.OPEN, confidence=1.0)

    nav = Navigator(
        maze_map=maze_map,
        mode=NavMode.A_TO_B,
        start_pose=Pose(0, 0, Direction.NORTH),
        goal_cells=[(3, 3)],
    )

    # Simulate provisional state after blind move to (1, 0)
    nav.tracker.set_pose(Pose(1, 0, Direction.NORTH))
    nav.unverified_fwd = 2
    nav.pose_provisional = True

    # Left side is outer wall (continuous wall at col 0: pre=100, post=100)
    # Right side transitions from WALL (at (0,0)) to gap (at (1,0))
    ok, side, pre, post = nav.verify_side_post_travel(
        pre_l=100.0, post_l=100.0,
        pre_r=110.0, post_r=None,
        start_pose=Pose(0, 0, Direction.NORTH),
        target_pose=Pose(1, 0, Direction.NORTH),
    )
    assert ok is True
    assert side == "R"
    assert pre == 110.0
    assert post is None
    # Review 11-22: verification of THIS move must not erase earlier uncertainty (a replay regression:
    # clearing pose_provisional let a wrong pose through, giving 'current cell disconnected from scan start').
    assert nav.unverified_fwd == 2
    assert nav.pose_provisional is True


def test_navigator_verify_side_post_travel_negative():
    """Continuous wall does not reset Navigator unverified_fwd."""
    maze_map = MazeMap(4, 4)
    # Both start and target have EAST wall
    maze_map.set_wall(0, 0, Direction.EAST, WallState.WALL, confidence=1.0)
    maze_map.set_wall(1, 0, Direction.EAST, WallState.WALL, confidence=1.0)

    nav = Navigator(
        maze_map=maze_map,
        mode=NavMode.A_TO_B,
        start_pose=Pose(0, 0, Direction.NORTH),
        goal_cells=[(3, 3)],
    )
    nav.tracker.set_pose(Pose(1, 0, Direction.NORTH))
    nav.unverified_fwd = 2
    nav.pose_provisional = True

    ok, _, _, _ = nav.verify_side_post_travel(
        pre_l=None, post_l=None,
        pre_r=100.0, post_r=100.0,
        start_pose=Pose(0, 0, Direction.NORTH),
        target_pose=Pose(1, 0, Direction.NORTH),
    )
    assert ok is False
    assert nav.unverified_fwd == 2
    assert nav.pose_provisional is True
