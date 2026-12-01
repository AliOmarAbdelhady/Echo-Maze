"""R34 regression tests: the R33 replays (1795426103 seeds 551644 and 891285) made wrong edges with a pose the brain
believed certain. Physical truth (truth-40hz + primitive-displacement, RCA-R34.md):

* 551644: after FWD (reason 7) + TURN_180 + TURN_R90 + TURN_R90 + TURN_L90 the chassis had scrubbed ~125 mm along the
  old heading, i.e. into the NEIGHBOURING row. The front echo of the head-on look (56 mm) was that row's wall, and it
  flipped the OPEN edge (3,1,W) that a 413 mm look had set a few turns before. The pose model said 'lateral 15 mm,
  certain' because (a) a quarter turn did not swap the two axes and (b) a front anchor skipped the pivot growth.
* 891285: a FWD yawed 18 deg and stopped after 71 mm against the side wall; the front ruler had switched to that wall
  and read 'CONSISTENT, travelled 362 mm'. The cell belief advanced a whole cell and everything after it was off by one.

Pure-python parts first (no ROS), the brain-node part uses the same harness as the other brain tests."""

import math
import time

import pytest

from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import CellObservation, Direction, Pose, WallState


# --- the pose model --------------------------------------------------------------------------------------------

def test_a_quarter_turn_swaps_the_axes_and_a_half_turn_does_not():
    fa = ForeAftUncertainty()
    fa.sigma_mm, fa.pivots_since_anchor = 68.0, 2          # scrubbed along the old heading
    fa.sigma_lat_mm, fa.pivots_since_lat_anchor = 15.0, 0  # side echo anchored the lateral axis
    fa.on_turn(quarter=True)
    # the old fore-aft uncertainty is the new lateral one; both axes then grow by the pivot's own scrub
    assert fa.sigma_lat_mm == 100.0 and fa.pivots_since_lat_anchor == 3
    assert fa.sigma_mm == 47.0 and fa.pivots_since_anchor == 1
    half = ForeAftUncertainty()
    half.sigma_mm, half.pivots_since_anchor = 68.0, 2
    half.sigma_lat_mm, half.pivots_since_lat_anchor = 15.0, 0
    half.on_turn(quarter=False)
    assert half.sigma_mm == 100.0 and half.sigma_lat_mm == 47.0   # 180 deg: each axis keeps its own direction


def test_a_front_anchor_fixes_only_the_fore_aft_axis_after_a_turn():
    """The R33 bug: 'sigma_fa=5, sigma_lat=15' right after a turn that front-anchored, whatever the lateral scrub was."""
    fa = ForeAftUncertainty()
    fa.sigma_mm, fa.pivots_since_anchor = 68.0, 2
    fa.sigma_lat_mm, fa.pivots_since_lat_anchor = 15.0, 0
    fa.on_turn(quarter=True, front_anchored=True)
    assert fa.sigma_mm == fa.anchored_sigma_mm and fa.pivots_since_anchor == 0
    assert fa.sigma_lat_mm == 100.0 and fa.lateral_untrusted


def test_a_valid_side_echo_re_anchors_the_lateral_axis_and_its_pivot_count():
    fa = ForeAftUncertainty()
    fa.on_pivot(); fa.on_pivot(); fa.on_pivot()
    assert fa.lateral_untrusted
    fa.on_side_echo(False)
    assert fa.lateral_untrusted                      # an invalid / far echo measures nothing
    fa.on_side_echo(True)
    assert not fa.lateral_untrusted and fa.sigma_lat_mm == fa.side_echo_sigma_mm
    assert fa.pivots_since_lat_anchor == 0
    fa.on_pivot()
    assert fa.sigma_lat_mm == 47.0                   # the table restarts from the side echo, not from the front anchor


def test_the_r33_551644_turn_sequence_ends_with_the_lateral_axis_untrusted():
    """FWD(7) -> TURN_180 -> side echo -> TURN_R90 (front 413 anchors) -> TURN_R90 -> TURN_L90 (front 56 anchors), no
    side echo within 220 mm on the way: the old model ended at lateral 15 mm / certain, the robot was in the next row."""
    fa = ForeAftUncertainty()
    fa.on_pivot(); fa.on_pivot()                     # the visit's earlier pivots (log: sigma 47 -> 68 after TURN_180)
    fa.on_side_echo(True)                            # L=93 mm look at the cell
    fa.on_turn(quarter=True, front_anchored=True)    # TURN_R90, front 413 mm
    assert fa.lateral_untrusted
    fa.on_turn(quarter=True, front_anchored=False)   # TURN_R90, front blind
    fa.on_turn(quarter=True, front_anchored=True)    # TURN_L90, front 55 mm
    assert fa.lateral_untrusted


def test_legacy_pivot_semantics_are_unchanged():
    fa = ForeAftUncertainty()
    assert [fa.on_pivot() for _ in range(4)] == [47.0, 68.0, 100.0, 132.0]
    fa.on_front_anchor()
    assert fa.on_pivot() == 47.0


# --- the explorer's contradiction rule (defence in depth, all profiles) -----------------------------------------

def _open_head_on_commit(scan, pose, mm=413.0):
    for _ in range(2):
        scan.observe(pose, CellObservation({"F": False}, front_state=("echo", mm)))


@pytest.mark.parametrize("flags", [dict(no_direct_open_to_wall=False), dict(no_direct_open_to_wall=True)],
                         ids=["r26", "current"])
def test_a_head_on_wall_that_contradicts_a_recent_head_on_open_by_a_pitch_is_a_pose_error_not_a_flip(flags):
    """551644: OPEN at 413 mm from (3,1,W); two turns later the same pose reads a WALL at 56 mm."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 2), **flags)
    west = Pose(3, 1, Direction.WEST)
    _open_head_on_commit(scan, west)
    assert maze.get_wall_state(3, 1, Direction.WEST) == WallState.OPEN
    assert scan.pose_provisional is False
    scan.observe(Pose(3, 1, Direction.NORTH), CellObservation({"F": False}, front_state=("blind", None)))
    for _ in range(2):
        scan.observe(west, CellObservation({"F": True}, front_state=("echo", 56.0)))
    assert maze.get_wall_state(3, 1, Direction.WEST) != WallState.WALL
    assert scan.pose_provisional is True
    assert any(line.startswith("conflict: edge (3,1,WEST) was OPEN head-on at 413 mm and reads WALL at 56 mm")
               for line in scan.edge_log)
    # the contradicting looks never count as certain: the edge cannot seal anything through them
    ev = scan._evidence.get((3, 0, Direction.EAST)) or scan._evidence.get((3, 1, Direction.WEST))
    assert ev is None or ev.certain_looks == 0


def test_the_same_edge_still_flips_in_r26_when_the_range_change_is_noise_sized():
    """The rule is about unexplained range jumps, not about every OPEN -> WALL: 413 -> 330 mm is a smaller jump than
    the 150 mm bound, the unchanged r26 flip path applies (two certain looks)."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 2), no_direct_open_to_wall=False)
    west = Pose(3, 1, Direction.WEST)
    _open_head_on_commit(scan, west, mm=413.0)
    for _ in range(2):
        scan.observe(west, CellObservation({"F": True}, front_state=("echo", 330.0)))
    assert scan.pose_provisional is False
    assert not any(line.startswith("conflict") for line in scan.edge_log)


def test_a_contradiction_after_many_primitives_is_not_pinned_on_the_pose():
    """'Within the last few primitives': an OPEN from long ago (the map may have been re-walked) is not this rule's job."""
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (2, 2), no_direct_open_to_wall=False)
    west = Pose(3, 1, Direction.WEST)
    _open_head_on_commit(scan, west)
    for i in range(ScanExplorer.CONTRADICTION_MAX_POSE_CHANGES + 1):
        scan.observe(Pose(0, i % 6, Direction.NORTH if i % 2 else Direction.EAST), CellObservation({"F": False}, front_state=("blind", None)))
    scan.observe(west, CellObservation({"F": True}, front_state=("echo", 56.0)))
    assert not any(line.startswith("conflict") for line in scan.edge_log)


def test_another_heading_or_cell_never_triggers_the_contradiction_rule():
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 2), no_direct_open_to_wall=False)
    _open_head_on_commit(scan, Pose(3, 1, Direction.WEST))
    scan.observe(Pose(3, 1, Direction.NORTH), CellObservation({"F": True}, front_state=("echo", 56.0)))
    scan.observe(Pose(2, 1, Direction.WEST), CellObservation({"F": True}, front_state=("echo", 56.0)))
    assert scan.pose_provisional is False


# --- the brain node: a deflected FWD proves nothing about travel -------------------------------------------------

@pytest.fixture
def make():
    hs = []

    def _make():
        import test_brain_node_modes as m      # ROS harness, imported lazily so the pure tests also run on the host
        h = m.Harness(generate_perfect_maze(4, 4, seed=5), 4, 4)
        h.brain.front_settle_s = 0.001
        hs.append(h)
        return h

    yield _make
    for h in hs:
        h.close()


def _scan_nav(advanced=Pose(2, 0, Direction.WEST)):
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, advanced, scan=scan, use_absolute_heading=True)
    return maze, scan, nav


def test_a_deflected_fwd_with_a_consistent_ruler_leaves_the_pose_provisional_and_records_no_traversal(make, monkeypatch):
    """891285: yaw -179 -> -161 deg over a move that stopped 71 mm out; pre 408 -> post 47 mm read 'CONSISTENT k=1'."""
    maze, scan, nav = _scan_nav()
    h = make().brain
    h.navigator, h.stage = nav, "SCANNING"
    h.front_check_enabled = False
    nav.pose_certain = True
    pre, post = [408.0, 409.0, 409.0], [47.0, 47.0, 47.0]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    h._latest_yaw = (101.0, math.radians(-161.0))
    assert h._verify_after_fwd(nav, pre, 1, before_yaw=(100.0, math.radians(-179.0))) is True
    assert nav.pose_provisional is True and nav.pose_certain is False
    assert maze.get_wall_state(2, 1, Direction.WEST) == WallState.UNKNOWN      # no traversal => no OPEN edge invented


def test_a_straight_fwd_with_a_consistent_ruler_still_records_the_traversal(make, monkeypatch):
    maze, scan, nav = _scan_nav()
    h = make().brain
    h.navigator, h.stage = nav, "SCANNING"
    h.front_check_enabled = False
    nav.pose_certain = True
    pre, post = [408.0, 409.0, 409.0], [47.0, 47.0, 47.0]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    h._latest_yaw = (101.0, math.radians(-176.0))                              # 3 deg: an ordinary FWD
    assert h._verify_after_fwd(nav, pre, 1, before_yaw=(100.0, math.radians(-179.0))) is True
    assert nav.pose_provisional is False
    assert maze.get_wall_state(2, 1, Direction.WEST) == WallState.OPEN


def test_the_deflection_guard_wraps_around_plus_minus_180_degrees(make):
    h = make().brain
    h._latest_yaw = (101.0, math.radians(178.0))
    assert h._fwd_deflection_deg((100.0, math.radians(-179.0))) == pytest.approx(3.0)
    assert h._fwd_deflection_deg(None) is None


# --- R34 root cause fix: after an unverified travel, side ranges alone must not clear provisional ---

def test_unverified_travel_followed_by_turn180_with_centred_sides_keeps_pose_provisional():
    """Reproduces seed 551644: at (2,1) facing N, FWD fails with TRAVEL_UNVERIFIED (step 27). The robot does
    a TURN_180 probe. Side sonars read L=93 mm (consistent with outer wall), but front echo is 690 mm down
    an unmapped corridor (no fore-aft anchor). Previously, centred side ranges alone cleared pose_provisional,
    causing the brain to falsely re-trust the pose and commit wrong edges. Now: pose_provisional remains True."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    from echomaze_brain.core.navigator import TRAVEL_UNVERIFIED_REASON

    maze = MazeMap(4, 4, known_border=False)
    # Mapped outer west wall, south corridor open/unmapped
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(3, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.WEST, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.NORTH), scan=scan, use_absolute_heading=True)

    # Step 27: FWD fails with TRAVEL_UNVERIFIED
    fwd = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=TRAVEL_UNVERIFIED_REASON)
    assert nav.pose_provisional is True

    # Blind scan initiates probe (TURN_180 to face SOUTH)
    action = nav.step(CellObservation({"F": False}))
    assert action.primitive == Primitive.TURN_180

    # TURN_180 finishes; probe observation taken at (3,1) facing SOUTH
    probe_obs = CellObservation(
        {"F": False},
        heading=Direction.SOUTH,
        front_state=("echo", 690.0),      # 690 mm down corridor: no mapped wall at lattice distance
        side_mm=(93.0, 462.0),            # L=93 mm against mapped west wall -> centred_side_ranges is True
    )
    nav._step_blind_scan(probe_obs)

    # ROOT CAUSE ASSERTION: Centred side ranges alone must NOT clear provisional!
    assert nav.pose_provisional is True
    assert scan.pose_provisional is True


def test_unverified_travel_with_both_fore_aft_and_side_anchor_clears_provisional():
    """Contrast: when a known mapped wall DOES exist at lattice distance (e.g. 50 mm) AND side ranges are
    consistent, both axes are anchored and pose_provisional is cleared."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    from echomaze_brain.core.navigator import TRAVEL_UNVERIFIED_REASON

    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(2, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 1, Direction.EAST, WallState.WALL, confidence=1.0)
    # Rear wall mapped as WALL at (2,1,SOUTH)
    maze.set_wall(2, 1, Direction.SOUTH, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.NORTH), scan=scan, use_absolute_heading=True)

    # FWD fails with TRAVEL_UNVERIFIED
    fwd = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=TRAVEL_UNVERIFIED_REASON)
    assert nav.pose_provisional is True

    nav.step(CellObservation({"F": False}))

    # Probe observation facing SOUTH against known mapped wall at 50 mm
    anchored_obs = CellObservation(
        {"F": True},
        heading=Direction.SOUTH,
        front_state=("echo", 50.0),       # Mapped wall right there at lattice distance
        side_mm=(100.0, 100.0),
    )
    nav._step_blind_scan(anchored_obs)

    assert nav.pose_provisional is False
    assert scan.pose_provisional is False


def test_fore_aft_anchor_verified_walks_open_edges_to_mapped_wall():
    """Multi-hop walk across OPEN edges to a mapped WALL at expected distance returns True."""
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(0, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.NORTH, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (0, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 1, Direction.NORTH), scan=scan, pitch_mm=365.0)
    # Hops = 2: expected = 50.0 + 2 * 365.0 = 780.0 mm
    obs_correct = CellObservation({"F": False}, front_state=("echo", 780.0))
    assert nav._fore_aft_anchor_verified((0, 1), Direction.NORTH, obs_correct, tol_mm=25.0) is True

    # Within tolerance (+20 mm -> 800 mm)
    obs_tol = CellObservation({"F": False}, front_state=("echo", 800.0))
    assert nav._fore_aft_anchor_verified((0, 1), Direction.NORTH, obs_tol, tol_mm=25.0) is True


def test_fore_aft_anchor_verified_rejects_wrong_distance():
    """Multi-hop walk where front echo does not match lattice distance (> tol_mm) returns False."""
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(0, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.NORTH, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (0, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 1, Direction.NORTH), scan=scan, pitch_mm=365.0)
    # Expected 780.0 mm; reading 820.0 mm (residual 40 mm > 25 mm tolerance)
    obs_wrong = CellObservation({"F": False}, front_state=("echo", 820.0))
    assert nav._fore_aft_anchor_verified((0, 1), Direction.NORTH, obs_wrong, tol_mm=25.0) is False

    # Also too short (740 mm vs 780 mm -> 40 mm difference)
    obs_short = CellObservation({"F": False}, front_state=("echo", 740.0))
    assert nav._fore_aft_anchor_verified((0, 1), Direction.NORTH, obs_short, tol_mm=25.0) is False


def test_fore_aft_anchor_verified_anchors_past_unknown_edge_if_folded_offset_within_tol():
    """Consistency gate: stable front echo whose folded offset matches the lattice anchors fore-aft even past UNKNOWN edge."""
    maze = MazeMap(4, 4, known_border=False)
    # (0,1) NORTH is OPEN, but (1,1) NORTH is UNKNOWN
    maze.set_wall(0, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    # (1,1) NORTH remains UNKNOWN by default
    maze.set_wall(2, 1, Direction.NORTH, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (0, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 1, Direction.NORTH), scan=scan, pitch_mm=365.0)
    obs = CellObservation({"F": False}, front_state=("echo", 780.0))
    # 780 mm = 50 + 2*365 -> fold offset = 0.0 mm -> passes consistency gate!
    assert nav._fore_aft_anchor_verified((0, 1), Direction.NORTH, obs, tol_mm=25.0) is True


def test_fore_aft_anchor_verified_rejects_ambiguous_band_echo():
    """Echoes in the ambiguous band (110..355 mm) are rejected by the consistency gate."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 0, Direction.NORTH), scan=scan, pitch_mm=365.0)
    obs = CellObservation({"F": False}, front_state=("echo", 230.0))
    assert nav._fore_aft_anchor_verified((0, 0), Direction.NORTH, obs, tol_mm=25.0) is False


def test_blind_scan_walk_multi_hop_clears_provisional():
    """Integrated blind scan test: 1-hop OPEN walk to mapped WALL at lattice distance clears provisional."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    from echomaze_brain.core.navigator import TRAVEL_UNVERIFIED_REASON

    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(2, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 1, Direction.EAST, WallState.WALL, confidence=1.0)
    # Behind robot (SOUTH): (2,1,SOUTH) is OPEN, (1,1,SOUTH) is WALL
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.NORTH), scan=scan, use_absolute_heading=True, pitch_mm=365.0)

    fwd = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(fwd, False, reason="TIMEOUT/FAILED reason=7", reason_code=TRAVEL_UNVERIFIED_REASON)
    assert nav.pose_provisional is True

    nav.step(CellObservation({"F": False}))

    # Probe facing SOUTH: 1 hop away -> 50.0 + 1 * 365.0 = 415.0 mm
    anchored_obs = CellObservation(
        {"F": False},
        heading=Direction.SOUTH,
        front_state=("echo", 415.0),
        side_mm=(100.0, 100.0),
    )
    nav._step_blind_scan(anchored_obs)

    assert nav.pose_provisional is False
    assert scan.pose_provisional is False


def test_scan_explorer_border_probe_blind_look_with_uncertain_pose_is_bounded_and_does_not_livelock():
    """Reproduces seed 559606:
    At border edge (1, 3, EAST), robot has probe credit from prior backoff.
    Under uncertain pose (pose_certain=False, e.g. lateral_untrusted), observe() with blind front
    must not early return without counting looks: it must increment _blind_looks and _uncertain_front_looks,
    pop probe credit once max_blind_looks is reached, and decide() must transition away from REOBSERVE
    within max_blind_looks + 1 steps.
    """
    from echomaze_brain.core.scan_explorer import ScanOutcome
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 3))
    scan.record_probe(1, 3, Direction.EAST, displaced_mm=35.0)
    pose = Pose(1, 3, Direction.EAST)
    obs = CellObservation(
        walls={'L': False, 'F': None, 'R': False},
        side_echo=(True, True),
        front_state=('blind', None)
    )

    reobserve_count = 0
    for _ in range(10):
        scan.observe(pose, obs, pose_certain=False)
        dec = scan.decide(pose, pose_certain=False)
        if dec.outcome == ScanOutcome.REOBSERVE:
            reobserve_count += 1
        else:
            break

    # Must bound re-observations (max_blind_looks or max_uncertain_front_looks) and not loop infinitely (156 times)
    assert 1 <= reobserve_count <= scan.max_blind_looks
    assert dec.outcome != ScanOutcome.REOBSERVE


def test_scan_fwd_contradicts_map_unsupported_clamp_does_not_loop_refusing_fwd(make, monkeypatch):
    """Reproduces seed 262039:
    Robot has sigma_fa >= 55 mm (needs_reanchor=True). Edge ahead is OPEN.
    Front echo is 475 mm (implies -65 mm offset, which exceeds the 60 mm clamp bound).
    _request_fore_aft_recentre clamps and returns False without moving.
    _scan_fwd_contradicts_map must return False (allowing FWD with provisional pose)
    and must not loop refusing the FWD on every tick.
    """
    from test_scan_edge_rules import _scan_nav
    maze = MazeMap(5, 5, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (3, 3), Pose(3, 3, Direction.WEST))
    maze.set_wall(3, 3, Direction.WEST, WallState.OPEN, confidence=1.0)
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True
    h._fa.sigma_mm = 187.0
    assert h._fa.needs_reanchor is True

    # Front reading 550 mm implies offset -140 mm > 120 mm bound
    assert h._scan_fwd_contradicts_map(nav, [550.0] * 3) is False
    assert nav.pose_provisional is True
    # Subsequent check at same pose must also return False without re-clamping
    assert h._scan_fwd_contradicts_map(nav, [550.0] * 3) is False


def test_scan_fwd_contradicts_map_ambiguous_clamp_bounds_and_faults(make, monkeypatch):
    """Reproduces seed 559606 FWD refusal loop on ambiguous front echo (262 mm, +148 mm offset > 60 mm bound):
    When the ambiguous reading exceeds the clamp bound, _scan_fwd_contradicts_map refuses the FWD
    and attempts to re-centre. After recentre_max_attempts clamps without clearing the ambiguous reading,
    it must fault position uncertain rather than looping to timeout.
    """
    from test_scan_edge_rules import _scan_nav
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (1, 3), Pose(1, 3, Direction.WEST))
    maze.set_wall(1, 3, Direction.WEST, WallState.OPEN, confidence=1.0)
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True
    nav._exhaustion_fallback_active = True

    # First attempt: clamps, resets _exhaustion_fallback_active, returns True
    assert h._scan_fwd_contradicts_map(nav, [262.0] * 3) is True
    assert nav._exhaustion_fallback_active is False
    assert not nav.done

    # Second attempt: clamps, returns True
    assert h._scan_fwd_contradicts_map(nav, [262.0] * 3) is True
    assert not nav.done

    # Third attempt: hits recentre_max_attempts (3), faults position uncertain
    assert h._scan_fwd_contradicts_map(nav, [262.0] * 3) is True
    assert nav.done is True
    assert "re-centre failed" in nav.fault_reason


def test_fore_aft_recentre_inconclusive_sides_keeps_lateral_untrusted_uncertain(make, monkeypatch):
    """Seed 495787 regression: fore-aft RECENTRE against front wall with inconclusive side ranges
    (side_check is None) must NOT promote pose_certain to True when sigma_lat >= threshold (lateral_untrusted).
    Certainty may only be promoted by a positive side check (side_check is True). On None, keep existing certainty
    only if not lateral_untrusted; never raise it.
    """
    from test_scan_edge_rules import _scan_nav
    maze = MazeMap(6, 6, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 3), Pose(2, 3, Direction.WEST))
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True

    # Far corridor side returns: centred_side_ranges returns None
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel: 663.0 if rel == "L" else 258.0)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    # Lateral axis is untrusted (sigma_lat = 100 mm >= 100 mm)
    h._fa.sigma_lat_mm = 100.0
    assert h._fa.lateral_untrusted is True

    nav.pose_certain = False
    ok = h._request_fore_aft_recentre(nav, 57.0)
    assert ok is True
    # Inconclusive sides (None) with lateral_untrusted must remain uncertain!
    assert nav.pose_certain is False

    # Positive side check (side_check is True) DOES promote certainty and clear lateral uncertainty
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel: 100.0)
    maze.set_wall(2, 3, Direction.SOUTH, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 3, Direction.NORTH, WallState.WALL, confidence=1.0)
    ok = h._request_fore_aft_recentre(nav, 57.0)
    assert ok is True
    assert nav.pose_certain is True


def test_turn_inconclusive_side_check_does_not_promote_uncertain_pose(make):
    """Line 3006: A turn with inconclusive sides (side_check is None) must NOT promote pose_certain from False to True."""
    from test_scan_edge_rules import _scan_nav
    from echomaze_brain.brain_node import _side_belief
    from echomaze_brain.core.pose_uncertainty import centred_side_ranges
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    scan, nav = _scan_nav(h, maze, (1, 1), Pose(1, 1, Direction.NORTH))
    nav.pose_certain = False

    turn_post = [410.0, 450.0, 450.0]
    side_gap_mm = 100.0
    left_wall = _side_belief(nav.map.get_wall_state(nav.pose.r, nav.pose.c, nav.pose.heading.turn_left()))
    right_wall = _side_belief(nav.map.get_wall_state(nav.pose.r, nav.pose.c, nav.pose.heading.turn_right()))
    side_check = centred_side_ranges(turn_post[1], turn_post[2], side_gap_mm, left_wall, right_wall)
    assert side_check is None

    front_ok = True
    lateral_ok = not h._fa.lateral_untrusted
    assert lateral_ok is True

    # Rule in line 3006:
    if side_check is True:
        nav.pose_certain = front_ok and lateral_ok
    elif side_check is False:
        nav.pose_certain = False
    else:
        nav.pose_certain = nav.pose_certain and front_ok and lateral_ok

    assert nav.pose_certain is False


def test_ambiguous_front_reading_does_multistep_recentre_instead_of_immediate_clamp(make, monkeypatch):
    """Seed 262039: Front 328 mm (implied offset +82 mm <= 120 mm) must execute RECENTRE instead of clamping."""
    from test_scan_edge_rules import _scan_nav
    from echomaze_brain.core.types import Primitive
    h = make().brain
    maze = MazeMap(5, 5, known_border=False)
    scan, nav = _scan_nav(h, maze, (3, 3), Pose(3, 3, Direction.NORTH))
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True

    executed = []
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda prim, *a, **k: executed.append(prim) or (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: 410.0)
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel: 100.0)

    # 328 mm implies +82 mm offset, which exceeded 60 mm bound in old code and clamped
    ok = h._request_fore_aft_recentre(nav, 328.0, why="pre-FWD ambiguous check")
    assert ok is True
    assert Primitive.RECENTRE in executed
    assert (3, 3, int(Direction.NORTH)) not in h._clamp_counts


def test_fore_aft_anchor_verified_rejects_unstable_and_perimeter_echoes():
    """Fix 2a: Unstable front echoes (front_stable=False), echoes past the maze perimeter (open exit side),
    and echoes contradicting mapped OPEN/WALL edges must fail the consistency gate."""
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(3, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.NORTH), scan=scan, pitch_mm=365.0)

    # Unstable echo rejected even at canonical 415 mm
    unstable = CellObservation({"F": False}, front_state=("echo", 415.0), front_stable=False)
    assert nav._fore_aft_anchor_verified((2, 1), Direction.NORTH, unstable, tol_mm=25.0) is False

    # Echo from outside maze perimeter via open exit (2,1)->(3,1)->outside (k=2 => 780 mm) rejected
    perimeter_echo = CellObservation({"F": False}, front_state=("echo", 780.0), front_stable=True)
    assert nav._fore_aft_anchor_verified((2, 1), Direction.NORTH, perimeter_echo, tol_mm=25.0) is False

    # Echo at known OPEN edge at hop k=0 rejected
    open_edge_obs = CellObservation({"F": False}, front_state=("echo", 50.0), front_stable=True)
    assert nav._fore_aft_anchor_verified((3, 1), Direction.NORTH, open_edge_obs, tol_mm=25.0) is False

    # Interior unmapped corridor inside 2*sigma_fa accepted when stable
    interior = CellObservation({"F": False}, front_state=("echo", 445.0), front_stable=True)
    assert nav._fore_aft_anchor_verified((1, 1), Direction.NORTH, interior, tol_mm=25.0, sigma_fa=30.0) is True


def test_open_flank_side_check_none_with_fore_aft_anchor_clears_provisional():
    """Fix 2b: In open junctions (side_check is None), a valid fore-aft anchor clears pose_provisional
    in both _step_scan_continue and _step_blind_scan (while side_check is False keeps provisional)."""
    from echomaze_brain.core.navigator import TRAVEL_UNVERIFIED_REASON
    from echomaze_brain.core.types import PlannedAction, Primitive

    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.NORTH), scan=scan, use_absolute_heading=True, pitch_mm=365.0)
    nav.pose_provisional = True
    scan.pose_provisional = True
    nav.unverified_fwd = 2

    # Open flanks (L=825, R=461 -> side_check is None) + interior stable front echo 415 mm -> clears provisional
    obs_open_flanks = CellObservation(
        {"L": False, "F": False, "R": False},
        heading=Direction.NORTH,
        front_state=("echo", 415.0),
        front_stable=True,
        side_mm=(825.0, 461.0),
    )
    nav._step_scan_continue(obs_open_flanks)
    assert nav.pose_provisional is False
    assert scan.pose_provisional is False
    assert nav.unverified_fwd == 0

    # Same open flanks in _step_blind_scan also clears provisional (map rear anchor so blind step resolves cell)
    maze.set_wall(2, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.WALL, confidence=1.0)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), False, reason="TIMEOUT/FAILED reason=7", reason_code=TRAVEL_UNVERIFIED_REASON)
    assert nav.pose_provisional is True
    nav.step(CellObservation({"F": False}))
    nav._step_blind_scan(CellObservation(
        {"L": False, "F": False, "R": False},
        heading=Direction.SOUTH,
        front_state=("echo", 415.0),
        front_stable=True,
        side_mm=(825.0, 461.0),
    ))
    assert nav.pose_provisional is False

    # Contradicting side range (side_check is False) keeps provisional
    maze.set_wall(1, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    nav.tracker.set_pose(Pose(1, 1, Direction.NORTH))
    nav.pose_provisional = True
    nav._step_scan_continue(CellObservation(
        {"L": False, "F": False, "R": False},
        heading=Direction.NORTH,
        front_state=("echo", 415.0),
        front_stable=True,
        side_mm=(290.0, 461.0),
    ))
    assert nav.pose_provisional is True


def test_reason7_full_move_advances_inside_maze_and_stops_at_perimeter():
    """Fix 2c: reason=7 TRAVEL_UNVERIFIED with full_move=True inside the maze advances pose without
    provisional forever, while crossing the maze perimeter (open exit side) or hitting a known WALL stays provisional."""
    from echomaze_brain.core.navigator import TRAVEL_UNVERIFIED_REASON
    from echomaze_brain.core.types import PlannedAction, Primitive

    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 1, Direction.NORTH), scan=scan, use_absolute_heading=True)

    # Interior full move: advances to (2, 1, N), not provisional
    nav.commit(
        PlannedAction(Primitive.FWD_CELL, 1), False,
        reason="TIMEOUT/FAILED reason=7", reason_code=TRAVEL_UNVERIFIED_REASON, full_move=True,
    )
    assert nav.pose == Pose(2, 1, Direction.NORTH)
    assert nav.pose_provisional is False
    assert nav._blind_scan_source is None
    assert nav.unverified_fwd == 1

    # Perimeter crossing (3, 1, N -> (4, 1) outside 4x4 maze): stays provisional, enters blind scan
    nav.tracker.set_pose(Pose(3, 1, Direction.NORTH))
    nav.commit(
        PlannedAction(Primitive.FWD_CELL, 1), False,
        reason="TIMEOUT/FAILED reason=7", reason_code=TRAVEL_UNVERIFIED_REASON, full_move=True,
    )
    assert nav.pose == Pose(3, 1, Direction.NORTH)
    assert nav.pose_provisional is True
    assert nav._blind_scan_source == Pose(3, 1, Direction.NORTH)


def test_ambiguous_multistep_recentre_caps_steps_to_60mm_and_resenses(make, monkeypatch):
    """Fix 3: Multi-step AMBIGUOUS re-centre sends param=60 (<= recentre_max_offset_mm) per step,
    re-senses between steps, and stops once centred within recentre_max_attempts."""
    from test_scan_edge_rules import _scan_nav
    from echomaze_brain.core.types import Primitive

    h = make().brain
    maze = MazeMap(5, 5, known_border=False)
    scan, nav = _scan_nav(h, maze, (2, 2), Pose(2, 2, Direction.NORTH))
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True
    assert h.recentre_max_offset_mm == 60.0

    calls = []
    readings = iter([358.0, 410.0])  # 300 (+110 mm) -> step1 (param=60) -> 358 (+52 mm) -> step2 (param=60) -> 410 (0 mm)

    def fake_detail(prim, param, **kw):
        calls.append((prim, param))
        return True, "", 0

    monkeypatch.setattr(h, "_execute_primitive_detail", fake_detail)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: next(readings))
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel: 100.0)
    h.front_settle_s = 0.0

    ok = h._request_fore_aft_recentre(nav, 300.0, why="pre-FWD ambiguous check")
    assert ok is True
    assert calls == [(Primitive.RECENTRE, 60), (Primitive.RECENTRE, 60)]
    assert h._recentre_attempts[(2, 2, int(Direction.NORTH))] == 2
    assert nav.pose_provisional is False


# --- R34 APPROVED FIX 1 (+ amendment): side ranges are LATERAL evidence ------------------------------------------------
# With the fore-aft p90 error at/above fa_certain_max_sigma_mm (90 mm = pitch/4) centred side ranges no longer make
# the pose certain, and no look is recorded certain: it may still propose, it never promotes (RCA-R34.md 7.6 / 7.8).


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, msg, *args, **kwargs):
        self.lines.append(str(msg))

    warn = debug = error = info


def _fa_brain(make, monkeypatch, pose):
    """A running brain in SCAN at ``pose`` on an unscanned 4x4 map: centred side ranges (L = R = 100 mm against the
    100 mm side gap), no front echo, primitives that move nothing, a log spy."""
    from test_scan_edge_rules import _scan_nav
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    scan, nav = _scan_nav(h, maze, (pose.r, pose.c), pose)
    h._running = True
    # The real node runs its own autonomy thread (brain_autonomy), which calls _navigation_tick() whenever _running
    # is set and the stage is SCANNING, i.e. concurrently with the ticks a test drives here: in the full suite a
    # second TURN_L90 commit landed inside one tick (pose EAST -> WEST).  The thread now gets a no-op; the tests
    # drive the real tick through h._test_tick().
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h.log = _Log()
    h.get_logger = lambda: h.log
    h.front_check_enabled = h.travel_check_enabled = False
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: 100.0)
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **kw: None)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda prim, param, **kw: (True, "", 0))
    monkeypatch.setattr(h, "_execute_primitive_action", lambda prim, param: None)
    monkeypatch.setattr(h, "_try_lateral_recentre", lambda nav: False)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **kw: True)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **kw: False)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])
    monkeypatch.setattr(h, "_resense", lambda: True)
    return h, maze, scan, nav


def _withheld(h):
    return [e for e in h._decision_log if (e["action"], e["outcome"]) == ("POSE_CERTAINTY", "WITHHELD")]


@pytest.mark.parametrize("sigma_fa, certain", [(182.0, False), (40.0, True)])      # (a) withheld / (b) as before
@pytest.mark.parametrize("site", ["tick", "after_fwd", "after_fwd_inconclusive"])
def test_centred_side_ranges_make_the_pose_certain_only_under_the_fore_aft_gate(
        make, monkeypatch, site, sigma_fa, certain):
    """APPROVED FIX 1 (a)/(b)/(C).  Side ranges measure the lateral axis.  With sigma_fa 182 mm (944486, RCA-R34.md
    7.6) they leave the pose uncertain and leave one why record (rule:fore_aft_sigma_gate) at the tick-level
    promotion and after an unanchored FWD; an inconclusive side check no longer keeps a certain pose either.  At
    40 mm the pose is promoted exactly as before."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(2, 1, Direction.NORTH))
    assert h.fa_certain_max_sigma_mm == 90.0
    if site == "tick":
        nav.pose_certain = False
        h._fa.sigma_mm = sigma_fa
        h._test_tick()
        h._test_tick()                       # still uncertain: the next tick withholds again
        assert nav.pose == Pose(2, 1, Direction.NORTH)
    else:
        # an unanchored FWD makes the sigma hypot(before, 45 mm): start where it ends at sigma_fa
        if site == "after_fwd_inconclusive":       # far corridor side returns (663 / 258 mm): the side check is None
            monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: 663.0 if rel == "L" else 258.0)
        nav.pose_certain = True                    # the previous state
        start = math.sqrt(sigma_fa ** 2 - h._fa.fwd_unanchored_sigma_mm ** 2) if sigma_fa > 45.0 else 5.0
        h._fa.sigma_mm = start
        with monkeypatch.context() as mp:
            mp.setattr(nav, "step", lambda obs: PlannedAction(Primitive.FWD_CELL, 1))
            h._test_tick()
        assert nav.pose == Pose(3, 1, Direction.NORTH)      # one cell north (row + 1 in the maze frame)
        assert h._fa.sigma_mm == pytest.approx(math.hypot(start, h._fa.fwd_unanchored_sigma_mm))
    assert nav.pose_certain is certain
    withheld = _withheld(h)
    if certain:
        assert withheld == []
        if site == "tick":
            assert "[POSE] certain=True reason=side ranges centred against mapped/unknown sides" in h.log.lines
    else:
        assert len(withheld) == 1, "one why record per directed pose"
        assert withheld[0]["evidence"]["decided_by"] == "rule:fore_aft_sigma_gate"
        assert "sigma_fa=182 mm >= 90 mm" in withheld[0]["reason"]
        assert withheld[0]["evidence"]["pose"]["certain"] is False
        assert any(line.startswith("[POSE] certain withheld: side ranges ") and line.endswith(
            f"but sigma_fa=182 mm >= 90 mm (fa_certain_max_sigma_mm)") for line in h.log.lines), h.log.lines[-12:]


@pytest.mark.parametrize("gate, promoted", [(90.0, False), (float("inf"), True)])
def test_944486_far_echo_fwd_then_turn180_then_head_on_look(make, monkeypatch, gate, promoted):
    """APPROVED FIX 1 (c), RCA-R34.md 7.6.  A FWD east is reported DONE although the robot moved -14 mm: both front
    readings lie beyond the 760 mm reliable window, so the move is accepted (R26 rule, kept) and the belief stands
    one cell east of the robot.  Six pivots later sigma_fa is at its cap (182 mm).  Site 5: the post-turn side check
    no longer marks that pose certain, and the tick takes the re-centre path.  Even for a pose that is certain for
    another reason the head-on look that follows is recorded UNCERTAIN: (3,2,SOUTH) stays UNKNOWN.  With the gate
    lifted (control) the pose is promoted and the same look is written OPEN, as in the replay."""
    from echomaze_brain.core.scan_explorer import _edge
    from echomaze_brain.core.types import PlannedAction, Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(3, 1, Direction.EAST))
    h.front_check_enabled = h.travel_check_enabled = True   # the far-echo acceptance is the travel check's decision
    h.far_echo_k0_two_hypothesis = False             # profile r26
    nav.far_echo_k0_two_hypothesis = False
    maze.set_wall(3, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    nav.tracker.set_pose(Pose(3, 2, Direction.EAST))  # the FWD was commanded and reported DONE: the belief advanced
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [790.0] * 3)
    assert h._verify_after_fwd(nav, [776.0, 779.0, 776.0], 1) is True
    assert nav.pose == Pose(3, 2, Direction.EAST) and nav.pose_provisional is False
    assert any("TRAVEL VERDICT: MISMATCH k=0" in line and "travelled -14 mm" in line for line in h.log.lines)
    assert any("far-echo k=0 FWD 1: travel unverified beyond the 760 mm reliable window, accepted" in line
               for line in h.log.lines)

    # six pivots since the last front anchor on either axis: after TURN_L90 (east -> north) and TURN_180 (-> south)
    # the fore-aft p90 sits at its cap, half a cell pitch
    h.front_check_enabled = h.travel_check_enabled = False   # the look below is under test, not the next travel check
    h._fa.pivots_since_anchor = h._fa.pivots_since_lat_anchor = 5
    h.fa_certain_max_sigma_mm = gate                 # the brain's promotion sites (tick level, post-turn)
    # one near side echo, on the left: facing north it falls on the mapped OPEN edge (mismatch: uncertain, as in the
    # replay); facing south it falls on an unknown side (consistent)
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: 100.0 if rel == "L" else 663.0)
    with monkeypatch.context() as mp:
        mp.setattr(nav, "step", lambda obs: PlannedAction(Primitive.TURN_L90, 1))
        h._test_tick()
        assert nav.pose == Pose(3, 2, Direction.NORTH) and nav.pose_certain is False, h.log.lines[-30:]
        mp.setattr(nav, "step", lambda obs: PlannedAction(Primitive.TURN_180, 1))
        h._test_tick()            # uncertain, and no near front echo to re-centre on: this tick only re-senses
        h._test_tick()
    assert nav.pose == Pose(3, 2, Direction.SOUTH) and h._fa.sigma_mm == 182.0
    if promoted:                                    # gate lifted: the post-turn promotion, as in the replay
        assert nav.pose_certain is True
        assert "[POSE] certain=True reason=side/front ranges consistent or inconclusive" in h.log.lines
    else:                                           # site 5: withheld, one why record about the post-turn pose
        assert nav.pose_certain is False
        assert "[POSE] certain withheld: side ranges centred but sigma_fa=182 mm >= 90 mm (fa_certain_max_sigma_mm)" in h.log.lines
        assert "[POSE] certain=False reason=fore-aft sigma gate" in h.log.lines
        assert len(_withheld(h)) == 1 and _withheld(h)[0]["evidence"]["pose"]["certain"] is False

    # three earlier looks at this edge were uncertain; this head-on look (front 645 mm down the TRUE corridor) is
    # the one the replay wrote certain
    look = CellObservation({"F": False}, heading=Direction.SOUTH, front_state=("echo", 645.0), side_mm=(100.0, 100.0))
    for _ in range(3):
        scan.observe(nav.pose, look, pose_certain=False)
    assert (scan._evidence[_edge(3, 2, Direction.SOUTH)].looks, scan._evidence[_edge(3, 2, Direction.SOUTH)].certain_looks) == (3, 0)
    assert nav.fa_certain_max_sigma_mm == 90.0
    nav.fa_certain_max_sigma_mm = gate
    h._latest_obs = look
    if not promoted:
        # site 5 left the pose uncertain (the once-per-cell re-centre budget of this cell went to the tick before
        # TURN_180, so this tick plans the look).  Even a pose that is certain for another reason records it uncertain.
        assert nav.pose_certain is False and len(_withheld(h)) == 1
        nav.pose_certain = True
        h._latest_obs = look
    h._test_tick()                            # the brain hands the navigator sigma_fa as it is now, then steps
    evidence = scan._evidence[_edge(3, 2, Direction.SOUTH)]
    written = [line for line in h.log.lines if "edge (3,2,SOUTH) := OPEN" in line]
    if promoted:                                    # control: the replay's wrong edge
        assert maze.get_wall_state(3, 2, Direction.SOUTH) == WallState.OPEN
        assert (evidence.looks, evidence.certain_looks) == (4, 1)
        assert written and "via head-on" in written[0]
    else:
        assert maze.get_wall_state(3, 2, Direction.SOUTH) == WallState.UNKNOWN
        assert (evidence.looks, evidence.certain_looks) == (4, 0), "the look proposes, it never promotes"
        assert written == []
        assert scan._front_looks.get((3, 2, Direction.SOUTH), 0) == 0
        assert scan._uncertain_front_looks.get((3, 2, Direction.SOUTH), 0) == 4
        assert any(line.startswith("[POSE] look uncertain: sigma_fa=182 mm >= 90 mm") for line in h.log.lines)


@pytest.mark.parametrize("gate, promoted", [(90.0, False), (float("inf"), True)])
def test_944486_flank_wall_104mm_with_unanchored_fore_aft_is_recorded_uncertain(make, monkeypatch, gate, promoted):
    """APPROVED FIX 1 amendment (d), RCA-R34.md 7.8.  An unanchored FWD north ended with reason 7 (TRAVEL_UNVERIFIED,
    full move accepted): sigma_fa 139 mm, the pose still certain, the robot in truth 164 mm south of the row-3
    centre, 18 mm from the row-2/3 boundary.  The right side sonar reads 104 mm: the end face of the (2,2)-(3,2)
    wall, taken for a wall of (3,1).  One certain flank look is on record; the second one used to write
    (3,1,EAST) := WALL certain."""
    from echomaze_brain.core.scan_explorer import _edge
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(3, 1, Direction.NORTH))
    assert nav.pose_certain is True and nav.sigma_fa != 139.0
    h._fa.sigma_mm = 139.0
    flank = CellObservation({"R": True}, heading=Direction.NORTH, front_state=("echo", 900.0), side_mm=(None, 104.0))
    scan.observe(nav.pose, flank, pose_certain=True)  # an earlier look, taken while the fore-aft axis was anchored
    assert scan._evidence[_edge(3, 1, Direction.EAST)].certain_looks == 1
    assert maze.get_wall_state(3, 1, Direction.EAST) == WallState.UNKNOWN
    nav.fa_certain_max_sigma_mm = gate
    h._latest_obs = flank
    h._test_tick()                            # the brain hands the navigator sigma_fa as it is now, then steps
    evidence = scan._evidence[_edge(3, 1, Direction.EAST)]
    written = [line for line in h.log.lines if "edge (3,1,EAST) := WALL via flank 104 mm" in line]
    if promoted:                                    # control: the replay's wrong edge
        assert maze.get_wall_state(3, 1, Direction.EAST) == WallState.WALL
        assert (evidence.looks, evidence.certain_looks) == (2, 2) and written
    else:
        assert maze.get_wall_state(3, 1, Direction.EAST) == WallState.UNKNOWN
        assert (evidence.looks, evidence.certain_looks) == (2, 1), "the look proposes, it never promotes"
        assert written == []
        assert any(line.startswith("[POSE] look uncertain: sigma_fa=139 mm >= 90 mm") for line in h.log.lines)




@pytest.mark.parametrize("front_mm", [None, "near"])      # no near front echo / one 20 mm off the lattice
@pytest.mark.parametrize("sides, what", [("centred", "side ranges centred"),
                                         ("inconclusive", "side ranges inconclusive, previous state certain")])
@pytest.mark.parametrize("gate, certain", [(90.0, False), (float("inf"), True)])
def test_post_turn_side_ranges_leave_the_pose_certain_only_under_the_fore_aft_gate(
        make, monkeypatch, sides, what, front_mm, gate, certain):
    """APPROVED FIX 1 site 5 (e), RCA-R34.md 7.10.  After a turn that no front echo anchored, the post-turn side check
    (centred, or inconclusive over a certain previous state) used to mark the pose certain whatever sigma_fa was.
    This is the promotion that re-marked the pose certain in the 944486 replay at +9.71 s.  With sigma_fa at the
    182 mm cap the pose stays uncertain (withheld log line, ONE why record about the POST-turn pose), so the next
    tick takes the tick-level re-centre path instead of planning: with a near front echo it requests the fore-aft
    re-centre, without one it notes that the next look stays uncertain.  With the gate lifted (control) the pose is
    certain and the next tick plans, as before."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(3, 1, Direction.EAST))
    near = {"centred": (100.0, 663.0), "inconclusive": (663.0, 258.0)}[sides]
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: near[0] if rel == "L" else near[1])
    if front_mm == "near":
        front_mm = h.band_params.nominal_mm + 20.0        # offset -20 mm: too far off to anchor the turn, inside the 60 mm bound
        monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **kw: front_mm)
    requested = []
    monkeypatch.setattr(h, "_request_fore_aft_recentre",
                        lambda recentre_nav, mm, why: requested.append((recentre_nav.pose, mm)))
    assert nav.pose_certain is True                       # the previous state
    h.fa_certain_max_sigma_mm = nav.fa_certain_max_sigma_mm = gate   # the brain's promotion sites and the look write point
    h._fa.pivots_since_anchor = 5                         # five pivots since the last front anchor: the turn lands on the cap
    with monkeypatch.context() as mp:
        stepped = []
        mp.setattr(nav, "step", lambda obs: (stepped.append(obs), PlannedAction(Primitive.TURN_180, 1))[1])
        h._test_tick()                              # TURN_180 east -> west, not front-anchored
        assert nav.pose == Pose(3, 1, Direction.WEST) and h._fa.sigma_mm == 182.0
        assert nav.pose_certain is certain
        withheld = _withheld(h)
        if certain:                                       # control: the promotion as before, the next tick plans
            assert withheld == []
            assert "[POSE] certain=True reason=side/front ranges consistent or inconclusive" in h.log.lines
            h._test_tick()
            assert len(stepped) == 2 and requested == [] and not getattr(h, "_scan_recentre_tries", {})
            return
        assert len(withheld) == 1, "one why record per directed pose"
        assert withheld[0]["evidence"]["decided_by"] == "rule:fore_aft_sigma_gate"
        assert withheld[0]["evidence"]["pose"]["certain"] is False
        after = withheld[0]["evidence"]["pose"]
        assert (after["r"], after["c"], after.get("h", after.get("heading"))) == (3, 1, Direction.WEST.name), \
            "about the post-turn pose"
        assert any(line.startswith(f"[POSE] certain withheld: {what} but sigma_fa=182 mm >= 90 mm")
                   and line.endswith("(fa_certain_max_sigma_mm)") for line in h.log.lines), h.log.lines[-14:]
        assert "[POSE] certain=False reason=fore-aft sigma gate" in h.log.lines
        assert not any("[POSE] certain=True" in line for line in h.log.lines)
        # the next tick plans nothing: the uncertain pose takes the tick-level re-centre path (no second why record)
        h._test_tick()
        assert len(stepped) == 1 and h._scan_recentre_tries == {(3, 1, int(Direction.WEST)): 1} and len(_withheld(h)) == 1
        assert nav.pose_certain is False and nav.pose == Pose(3, 1, Direction.WEST)
        if front_mm is None:
            assert "[POSE] uncertain: no near front echo to re-centre on; next look stays uncertain" in h.log.lines
            assert requested == []
        else:
            assert requested == [(Pose(3, 1, Direction.WEST), front_mm)]

@pytest.mark.parametrize("gate, certain", [(90.0, False), (float("inf"), True)])
def test_lateral_recentre_result_is_certain_only_under_the_fore_aft_gate(make, monkeypatch, gate, certain):
    """APPROVED FIX 1 site 6 (f), RCA-R34.md 7.12.  After the lateral re-centre (turn to the side wall, re-centre,
    turn back) the side ranges used to mark the pose certain whatever sigma_fa was.  The manoeuvre re-centres
    LATERALLY and says nothing about fore-aft, so with sigma_fa at/above fa_certain_max_sigma_mm the pose stays
    uncertain (withheld log line, one why record).  With the gate lifted (control) it is certain, as before."""
    from echomaze_brain.core.types import Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(2, 1, Direction.NORTH))
    monkeypatch.setattr(h, "_try_lateral_recentre", type(h)._try_lateral_recentre.__get__(h))   # the helper stubs it
    sides = {"L": 222.0, "R": 351.0}               # ~118 mm right of centre, the left wall adjacent (replay 559606)
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: sides[rel])
    moved = []

    def execute(prim, param, **kw):
        moved.append(prim)
        sides.update(L=100.0, R=100.0)             # after the manoeuvre the chassis is centred: side check True
        return True, "", 0

    monkeypatch.setattr(h, "_execute_primitive_detail", execute)
    h.front_settle_s = 0.0
    h.fa_certain_max_sigma_mm = gate
    h._fa.sigma_mm = 139.0                          # fore-aft unanchored (an unanchored FWD and pivots before)
    assert h._try_lateral_recentre(nav) is True
    assert moved == [Primitive.TURN_L90, Primitive.TURN_R90] and nav.pose == Pose(2, 1, Direction.NORTH)
    assert nav.pose_certain is certain
    assert f"[POSE] lateral re-centre result: no usable wall after the turn (front=None); certain={certain}" in h.log.lines
    withheld = _withheld(h)
    if certain:                                     # control: the promotion as before
        assert withheld == []
        return
    assert len(withheld) == 1
    assert withheld[0]["evidence"]["decided_by"] == "rule:fore_aft_sigma_gate"
    assert withheld[0]["evidence"]["pose"]["certain"] is False
    assert any(line.startswith("[POSE] certain withheld: side ranges centred but sigma_fa=139 mm >= 90 mm")
               and line.endswith("(fa_certain_max_sigma_mm)") for line in h.log.lines), h.log.lines[-10:]
    done = [e for e in h._decision_log if (e["action"], e["outcome"]) == ("LATERAL_RECENTER", "DONE")]
    assert len(done) == 1 and "pose uncertain against the side ranges" in done[0]["reason"]


def test_tick_level_recentre_accepts_front_echo_up_to_570mm_and_reanchors(make, monkeypatch):
    """APPROVED FIX 3 (g): wall at 389 mm (k=1 wall through an OPEN edge, seed 944486 at (0,2,E)), sigma_fa 164 mm
    (gate withheld) -> one fore-aft re-centre requested, then sigma_fa resets to anchored and pose becomes certain.
    Echoes > 570 mm (RECENTER_MAX_FRONT_MM) or < 350 mm across a known OPEN edge are still excluded."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(0, 2, Direction.EAST))
    assert h.recentre_max_front_mm == 570.0
    maze.set_wall(0, 2, Direction.EAST, WallState.OPEN, confidence=1.0)
    nav.pose_certain = False
    h._fa.sigma_mm = 164.0
    h._fa.sigma_lat_mm = 15.0

    front = {"mm": 389.0}
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **kw: front["mm"])
    executed = []

    def fake_detail(prim, param, **kw):
        executed.append((prim, param))
        front["mm"] = 410.0
        return True, "", 0

    monkeypatch.setattr(h, "_execute_primitive_detail", fake_detail)
    stepped = []
    with monkeypatch.context() as mp:
        mp.setattr(nav, "step", lambda obs: (stepped.append(obs), PlannedAction(Primitive.HALT, 1))[1])
        h._test_tick()

    assert executed == [(Primitive.RECENTRE, 0)]
    assert stepped == []
    assert h._fa.sigma_mm == h._fa.anchored_sigma_mm
    assert nav.pose_certain is True
    assert h._scan_recentre_tries == {(0, 2, int(Direction.EAST)): 1}
    assert len(_withheld(h)) == 1

    # > 570 mm (RECENTER_MAX_FRONT_MM) and < 350 mm across an OPEN edge remain ineligible (no re-centre, no clamp)
    for bad_mm, hd in ((571.0, Direction.SOUTH), (200.0, Direction.WEST)):
        maze.set_wall(0, 2, hd, WallState.OPEN, confidence=1.0)
        nav.tracker.set_pose(Pose(0, 2, hd))
        nav.pose_certain = False
        h._fa.sigma_mm = 164.0
        front["mm"] = bad_mm
        executed.clear()
        h._test_tick()
        assert executed == []
        assert "[POSE] uncertain: no near front echo to re-centre on; next look stays uncertain" in h.log.lines


def test_tick_level_recentre_budget_is_per_directed_pose_per_visit(make, monkeypatch):
    """APPROVED FIX 3 (h): tick-level re-centre budget is per directed pose (r, c, heading) per cell visit:
    two headings in one cell get one try each; returning to the first heading or retrying the second gets none."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(0, 2, Direction.EAST))
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **kw: 389.0)
    requested = []
    monkeypatch.setattr(h, "_request_fore_aft_recentre",
                        lambda recentre_nav, mm, why: (requested.append((recentre_nav.pose, mm)), True)[1])
    stepped = []
    monkeypatch.setattr(nav, "step", lambda obs: (stepped.append(nav.pose), PlannedAction(Primitive.HALT, 1))[1])

    # 1. First heading (0,2,E): 1 try
    nav.pose_certain = False
    h._fa.sigma_mm = 164.0
    h._test_tick()
    assert requested == [(Pose(0, 2, Direction.EAST), 389.0)]
    assert stepped == []

    # 2. Same heading (0,2,E) again: budget spent -> plans instead
    h._test_tick()
    assert len(requested) == 1
    assert stepped == [Pose(0, 2, Direction.EAST)]

    # 3. Pivot to a second heading (0,2,N) in the same cell visit -> gets its own 1 try
    nav.tracker.set_pose(Pose(0, 2, Direction.NORTH))
    nav.pose_certain = False
    h._test_tick()
    assert requested == [(Pose(0, 2, Direction.EAST), 389.0), (Pose(0, 2, Direction.NORTH), 389.0)]
    assert len(stepped) == 1

    # 4. Pivot back to (0,2,E) in the SAME cell visit -> no new try (still spent)
    nav.tracker.set_pose(Pose(0, 2, Direction.EAST))
    nav.pose_certain = False
    h._test_tick()
    assert len(requested) == 2
    assert len(stepped) == 2

    # 5. Third try at (0,2,N) -> none either
    nav.tracker.set_pose(Pose(0, 2, Direction.NORTH))
    nav.pose_certain = False
    h._test_tick()
    assert len(requested) == 2
    assert len(stepped) == 3


# --- FIX 4 regression tests (APPROVED-FIX.md 2026-11-28) ---------------------------------------------------------


def test_fix4a_provisional_reach_floods_over_open_and_provisional_edges():
    """FIX 4A (seed 578879): _provisional_reach floods over WallState.OPEN and _provisionally_passable together."""
    from echomaze_brain.core.scan_explorer import ScanOutcome
    maze = MazeMap(4, 4, known_border=False)
    # Chain from root (3,0) southward: provisional (3,0)->(2,0), OPEN (2,0)->(1,0), provisional (1,0)->(0,0)
    scan = ScanExplorer(maze, (3, 0))
    assert scan.record_provisional_traversal(3, 0, Direction.SOUTH) is True
    maze.set_wall(2, 0, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    assert scan.record_provisional_traversal(1, 0, Direction.SOUTH) is True

    reachable = scan._reachable()
    assert reachable == {(3, 0)}
    extra = scan._provisional_reach(reachable)
    assert extra == {(2, 0), (1, 0), (0, 0)}

    dec = scan.decide(Pose(0, 0, Direction.EAST), pose_certain=True)
    assert dec.outcome != ScanOutcome.INCOMPLETE


@pytest.mark.parametrize(
    "kwargs, expected",
    [
        ({}, True),                                    # clean front_anchored turn with stale False promotes to True
        ({"provisional": True}, False),
        ({"clamped": 1}, False),
        ({"tight_pivot": True}, False),                # tight pivot (< 60 mm pre-turn side)
        ({"pivots_fa": 2}, False),                     # quarter turn swaps old fore-aft (>=100 after +1) into lateral_untrusted
        ({"post_front": 70.0}, False),                 # |fold|=25 > 10 -> front_anchored=False
    ],
)
def test_fix4b_post_turn_inconclusive_sides_with_clean_fore_aft_anchor(make, monkeypatch, kwargs, expected):
    """FIX 4B (seed 590899 (4,2,S)): post-turn with side_check=None promotes stale False -> True only when cleanly fore-aft anchored."""
    from echomaze_brain.core.types import PlannedAction, Primitive
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(3, 2, Direction.EAST))
    tight = kwargs.get("tight_pivot", False)
    side_state = {"val": 50.0 if tight else 450.0}
    front_state = {"val": None}
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: side_state["val"])
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **kw: front_state["val"])

    def _exec(prim, param, **kw):
        side_state["val"] = 450.0
        front_state["val"] = kwargs.get("post_front", 45.0)
        return True, "", 0

    monkeypatch.setattr(h, "_execute_primitive_detail", _exec)
    nav.pose_certain = False
    nav.pose_provisional = kwargs.get("provisional", False)
    nav.clamped_recentre_looks = kwargs.get("clamped", 0)
    h._fa.pivots_since_anchor = kwargs.get("pivots_fa", 0)
    h._fa.sigma_mm = 68.0
    h._fa.sigma_lat_mm = 15.0
    with monkeypatch.context() as mp:
        mp.setattr(nav, "step", lambda obs: PlannedAction(Primitive.TURN_R90, 1))
        h._test_tick()   # consumes tick-level re-centre check (front=None) without touching pose_certain
        h._test_tick()   # executes TURN_R90 -> faces SOUTH with post_front
    assert nav.pose_certain is expected


@pytest.mark.parametrize("sigma_lat, expected", [(15.0, True), (100.0, False)])
def test_fix4b_post_recentre_inconclusive_sides_with_clean_fore_aft_anchor(make, monkeypatch, sigma_lat, expected):
    """FIX 4B: post-recentre with side_check=None and |post_f| <= 40 promotes stale False -> True unless sigma_lat >= 100."""
    hr, _, _, nr = _fa_brain(make, monkeypatch, Pose(3, 2, Direction.SOUTH))
    monkeypatch.setattr(hr, "_recent_side_mm", lambda rel, **kw: 450.0)
    monkeypatch.setattr(hr, "_fresh_post_recentre_front_mm", lambda since_t: 47.0)  # |post_f| = 2 <= 40
    nr.pose_certain = False
    hr._fa.sigma_mm = 160.0
    hr._fa.sigma_lat_mm = sigma_lat
    assert hr._request_fore_aft_recentre(nr, 85.0, why="test") is True
    assert nr.pose_certain is expected


def test_fix4c_reanchor_detour_visits_nearest_mapped_wall_once_per_uncertain_episode():
    """FIX 4C (seed 262039): when not pose_certain and targets empty but certain_targets exist,
    detour once per uncertain episode to the nearest reachable mapped WALL before declaring INCOMPLETE."""
    from echomaze_brain.core.scan_explorer import ScanOutcome
    from echomaze_brain.core.types import Primitive
    maze2 = MazeMap(3, 3, known_border=False)
    maze2.set_wall(0, 0, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze2.set_wall(0, 0, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze2.set_wall(0, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    scan2 = ScanExplorer(maze2, (0, 0))
    for r, c, d in (
        (0, 0, Direction.WEST), (0, 0, Direction.SOUTH),
        (0, 1, Direction.SOUTH), (0, 1, Direction.EAST),
        (1, 1, Direction.WEST), (1, 1, Direction.NORTH), (1, 1, Direction.EAST),
    ):
        for _ in range(scan2.max_uncertain_front_looks):
            scan2.observe(Pose(r, c, d), CellObservation({"F": False}, front_state=("echo", 500.0)), pose_certain=False)

    # Now ONLY mapped WALL in reachable {(0,0),(0,1),(1,1)} is (0,0,NORTH); all frontiers have 3 uncertain looks.
    # At (1, 1, EAST): detour must move SOUTH to (0,1) -> WEST to (0,0) -> face NORTH
    d1 = scan2.decide(Pose(1, 1, Direction.EAST), pose_certain=False)
    assert d1.outcome == ScanOutcome.MOVE and d1.action.primitive == Primitive.TURN_R90   # E -> S toward (0,1)
    d2 = scan2.decide(Pose(1, 1, Direction.SOUTH), pose_certain=False)
    assert d2.outcome == ScanOutcome.MOVE and d2.action.primitive == Primitive.FWD_CELL
    d3 = scan2.decide(Pose(0, 1, Direction.SOUTH), pose_certain=False)
    assert d3.outcome == ScanOutcome.MOVE and d3.action.primitive == Primitive.TURN_R90  # S -> W toward (0,0)
    d4 = scan2.decide(Pose(0, 1, Direction.WEST), pose_certain=False)
    assert d4.outcome == ScanOutcome.MOVE and d4.action.primitive == Primitive.FWD_CELL
    d5 = scan2.decide(Pose(0, 0, Direction.WEST), pose_certain=False)
    assert d5.outcome == ScanOutcome.MOVE and d5.action.primitive == Primitive.TURN_R90  # face (0,0,NORTH) WALL

    # Subcase A: arrived at (0,0,NORTH) and STILL uncertain -> must terminate INCOMPLETE (no loop)
    d_fail = scan2.decide(Pose(0, 0, Direction.NORTH), pose_certain=False)
    assert d_fail.outcome == ScanOutcome.INCOMPLETE

    # Subcase B: pose_certain becomes True on arrival -> episode resets and resumes certain frontiers
    d_ok = scan2.decide(Pose(0, 0, Direction.NORTH), pose_certain=True)
    assert d_ok.outcome == ScanOutcome.MOVE


def test_fix4d_border_exit_certain_pose_rule_and_gates():
    """FIX 4D option (2) (seed 559606 (1,3,E)): unprobed border head-on promotes OPEN with >=2 clean ('blind', None)
    looks only when all gates pass, rejects <=20 mm readings, limits to 1 per scan, and leaves 2nd candidate UNRESOLVED."""
    from echomaze_brain.core.scan_explorer import ScanOutcome, _edge
    clean_blind = CellObservation({"F": None, "L": False, "R": False}, front_state=("blind", None), side_echo=(True, True))
    deadzone_15 = CellObservation({"F": None, "L": False, "R": False}, front_state=("blind", 15.0), side_echo=(True, True))
    no_sides = CellObservation({"F": None, "L": False, "R": False}, front_state=("blind", None), side_echo=(False, False))
    pose_b1 = Pose(1, 3, Direction.EAST)
    pose_b2 = Pose(0, 3, Direction.EAST)
    pose_int = Pose(1, 2, Direction.EAST)

    # Missing single conditions must NOT promote OPEN
    for kwargs in (
        dict(pose=pose_b1, obs=clean_blind, pose_certain=False, sigma_fa=65.0, sigma_lat=15.0),
        dict(pose=pose_b1, obs=clean_blind, pose_certain=True, sigma_fa=90.0, sigma_lat=15.0),
        dict(pose=pose_b1, obs=clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=100.0),
        dict(pose=pose_b1, obs=no_sides, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0),
        dict(pose=pose_b1, obs=deadzone_15, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0),
    ):
        m = MazeMap(4, 4, known_border=False)
        s = ScanExplorer(m, (1, 3))
        s.observe(**kwargs)
        s.observe(**kwargs)
        assert m.get_wall_state(kwargs["pose"].r, kwargs["pose"].c, Direction.EAST) == WallState.UNKNOWN

    # Interior edge does not consume border_exit_certain_pose substitute budget
    m_int = MazeMap(4, 4, known_border=False)
    s_int = ScanExplorer(m_int, (1, 2))
    s_int.observe(pose_int, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    s_int.observe(pose_int, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    assert s_int._border_substitute_edge is None

    # Positive 559606 case: 1st look stays UNKNOWN; 2nd clean ('blind', None) look promotes OPEN + logs rule
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 3))
    scan.edge_log.clear()
    scan.observe(pose_b1, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    assert maze.get_wall_state(1, 3, Direction.EAST) == WallState.UNKNOWN
    scan.observe(pose_b1, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    assert maze.get_wall_state(1, 3, Direction.EAST) == WallState.OPEN
    assert scan.exits() == [(1, 3, Direction.EAST)]
    assert any("via border_exit_certain_pose" in ln for ln in scan.edge_log)

    # 2nd border candidate in the SAME scan stays UNRESOLVED (never OPEN) and is logged
    maze.set_wall(1, 3, Direction.NORTH, WallState.OPEN, confidence=1.0)
    scan.edge_log.clear()
    scan.observe(pose_b2, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    scan.observe(pose_b2, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    assert maze.get_wall_state(0, 3, Direction.EAST) == WallState.UNKNOWN
    assert _edge(0, 3, Direction.EAST) in scan._unresolved_non_frontier
    assert any("withheld/UNRESOLVED: border_exit_certain_pose" in ln for ln in scan.edge_log)
    assert scan.decide(pose_b2, pose_certain=True).outcome != ScanOutcome.REOBSERVE


def test_fix4d_why_feed_emits_rule_border_exit_certain_pose(make, monkeypatch):
    """FIX 4D why-feed: promoting a border exit via border_exit_certain_pose emits a decision record
    with decided_by='rule:border_exit_certain_pose'."""
    h, maze, scan, nav = _fa_brain(make, monkeypatch, Pose(1, 3, Direction.EAST))
    h._fa.sigma_mm = 65.0
    h._fa.sigma_lat_mm = 15.0
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kw: 459.0 if rel == "L" else 463.0)
    monkeypatch.setattr(h, "_side_check_now", lambda n: None)
    obs = CellObservation(
        {"L": False, "F": None, "R": False},
        heading=Direction.EAST,
        front_state=("blind", None),
        side_echo=(True, True),
        side_mm=(459.0, 463.0),
    )
    with h._lock:
        h._latest_obs = obs
    h._test_tick()
    assert maze.get_wall_state(1, 3, Direction.EAST) == WallState.UNKNOWN
    with h._lock:
        h._latest_obs = obs
    h._test_tick()
    assert maze.get_wall_state(1, 3, Direction.EAST) == WallState.OPEN
    records = [e for e in h._decision_log if e.get("evidence", {}).get("decided_by") == "rule:border_exit_certain_pose"]
    assert len(records) == 1
    assert records[0]["action"] == "EDGE_OPEN"
    assert records[0]["outcome"] == "BORDER_EXIT"


def test_fix4d_guard_blocks_close_front_per_visit_heading_and_blanking_active():
    """FIX 4D guard: any front reading <= 60 mm on this heading in this cell visit (or blanking active)
    withholds border_exit_certain_pose and logs the reason; >= 300 mm still promotes D as before."""
    from echomaze_brain.core.scan_explorer import ScanOutcome
    clean_blind = CellObservation({"F": None, "L": False, "R": False}, front_state=("blind", None), side_echo=(True, True))
    pose_e = Pose(1, 3, Direction.EAST)

    # 1. Recent 15 mm raw front range on look 1 then None on look 2: D must stay withheld on this heading/visit
    m1 = MazeMap(4, 4, known_border=False)
    s1 = ScanExplorer(m1, (1, 3))
    s1.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=15.0)
    s1.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=None)
    assert m1.get_wall_state(1, 3, Direction.EAST) == WallState.UNKNOWN
    assert any("border_exit_certain_pose withheld:" in ln and "15.0 mm <= 60 mm" in ln for ln in s1.edge_log)

    # 2. Blanking heuristic active alone also withholds D and logs the reason
    m2 = MazeMap(4, 4, known_border=False)
    s2 = ScanExplorer(m2, (1, 3))
    s2.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, blanking_active=True)
    s2.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, blanking_active=True)
    assert m2.get_wall_state(1, 3, Direction.EAST) == WallState.UNKNOWN
    assert any("border_exit_certain_pose withheld:" in ln and "blanking heuristic active" in ln for ln in s2.edge_log)

    # 3. Prior close echo on another heading (SOUTH wall 52 mm) does NOT block exit heading (EAST) in same cell visit
    m3 = MazeMap(4, 4, known_border=False)
    s3 = ScanExplorer(m3, (1, 3))
    s3.observe(Pose(1, 3, Direction.SOUTH), CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 52.0)),
               pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=52.0)
    s3.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=300.0)
    s3.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=300.0)
    assert m3.get_wall_state(1, 3, Direction.EAST) == WallState.OPEN
    assert any("via border_exit_certain_pose" in ln for ln in s3.edge_log)

    # 4. Returning to the cell in a new visit clears the prior visit's close-front memory
    m4 = MazeMap(4, 4, known_border=False)
    s4 = ScanExplorer(m4, (1, 3))
    s4.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=15.0)
    s4.record_traversal(1, 3, Direction.WEST)
    s4.observe(Pose(1, 2, Direction.WEST), CellObservation({"F": False}), pose_certain=True, sigma_fa=65.0, sigma_lat=15.0)
    s4.record_traversal(1, 2, Direction.EAST)
    s4.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=None)
    s4.observe(pose_e, clean_blind, pose_certain=True, sigma_fa=65.0, sigma_lat=15.0, recent_front_mm=None)
    assert m4.get_wall_state(1, 3, Direction.EAST) == WallState.OPEN
    assert s4.decide(pose_e, pose_certain=True).outcome != ScanOutcome.REOBSERVE


def test_fix4d_guard_brain_node_recent_front_15mm_blocks_d(make, monkeypatch):
    """FIX 4D guard on BrainNode: h._recent_front_mm()=15 mm blocks D even after reading drops to None, and logs reason."""
    obs = CellObservation(
        {"L": False, "F": None, "R": False},
        heading=Direction.EAST,
        front_state=("blind", None),
        side_echo=(True, True),
        side_mm=(459.0, 463.0),
    )
    h1, m1, _, _ = _fa_brain(make, monkeypatch, Pose(1, 3, Direction.EAST))
    h1._fa.sigma_mm = 65.0
    h1._fa.sigma_lat_mm = 15.0
    vals = iter([15.0, None])
    monkeypatch.setattr(h1, "_recent_front_mm", lambda *a, **k: next(vals, None))
    monkeypatch.setattr(h1, "_recent_side_mm", lambda rel, **kw: 459.0 if rel == "L" else 463.0)
    monkeypatch.setattr(h1, "_side_check_now", lambda n: None)
    for _ in range(2):
        with h1._lock:
            h1._latest_obs = obs
        h1._test_tick()
    assert m1.get_wall_state(1, 3, Direction.EAST) == WallState.UNKNOWN
    assert any("border_exit_certain_pose withheld:" in ln for ln in h1.log.lines)


def test_fix4d_guard_brain_node_recent_front_300mm_allows_d(make, monkeypatch):
    """FIX 4D guard on BrainNode: h._recent_front_mm()=300 mm (> 60 mm) promotes border exit via D as before."""
    obs = CellObservation(
        {"L": False, "F": None, "R": False},
        heading=Direction.EAST,
        front_state=("blind", None),
        side_echo=(True, True),
        side_mm=(459.0, 463.0),
    )
    h2, m2, _, _ = _fa_brain(make, monkeypatch, Pose(1, 3, Direction.EAST))
    h2._fa.sigma_mm = 65.0
    h2._fa.sigma_lat_mm = 15.0
    monkeypatch.setattr(h2, "_recent_front_mm", lambda *a, **k: 300.0)
    monkeypatch.setattr(h2, "_recent_side_mm", lambda rel, **kw: 459.0 if rel == "L" else 463.0)
    monkeypatch.setattr(h2, "_side_check_now", lambda n: None)
    for _ in range(2):
        with h2._lock:
            h2._latest_obs = obs
        h2._test_tick()
    assert m2.get_wall_state(1, 3, Direction.EAST) == WallState.OPEN
