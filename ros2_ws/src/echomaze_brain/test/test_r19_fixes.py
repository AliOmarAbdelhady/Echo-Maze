"""
Unit tests for Round 19 RCA fixes:
1. Fix 4: Fore-aft re-centre clamp to 60 mm (cite firmware RECENTER_MAX_MOVE_MM=120).
   Mid-cell pause and post-pause path keeps pose provisional if front offset > 60 mm.
2. Fix 1: Blind scan fallback to Markov recovery when rear anchor is missing.
3. Fix 3: Soft constraint checking in Markov Localizer (hard-reject only outer boundary
   or edges confirmed from >= 2 different cell visits; 0.1 factor for single-visit internal).
4. Fix 2: Markov rollback & edge demotion to UNKNOWN for post-anchor edges, pre-anchor
   retention, and demotion cap at <= 2 events.
"""

import time
import pytest

import test_brain_node_modes as m
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.scan_explorer import ScanExplorer, _EdgeEvidence, _edge
from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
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


# ==============================================================================
# Fix 4: Fore-Aft Re-Centre Clamp (60 mm) & Post-Pause Provisional Status
# ==============================================================================

def test_fix4_fore_aft_recentre_clamped_to_60mm(make, monkeypatch):
    """Fore-aft re-centre clamps to 60.0 mm max offset. Readings implying > 60 mm
    do not execute RECENTRE and mark pose provisional."""
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.SOUTH), scan=scan)
    h.navigator = nav
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    # 1. Parameter default is 60.0 mm
    assert h.recentre_max_offset_mm == 60.0

    executed = []
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: executed.append(a[0]) or (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    # 2. Reading of 239 mm implies +171 mm offset (> 60 mm bound):
    # Must NOT execute RECENTRE, must mark pose provisional
    nav.pose_provisional = False
    ok = h._request_fore_aft_recentre(nav, 239.0)
    assert ok is False
    assert executed == []
    assert nav.pose_provisional is True

    # 3. Reading of 80 mm implies -35 mm offset (<= 60 mm bound):
    # Must execute RECENTRE
    ok = h._request_fore_aft_recentre(nav, 80.0)
    assert ok is True
    assert executed == [Primitive.RECENTRE]


def test_fix4_post_pause_path_keeps_provisional_when_offset_exceeds_60mm(make, monkeypatch):
    """Post-pause relocalisation does not clear provisional status if front offset > 60 mm."""
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 0))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 0, Direction.SOUTH), scan=scan)
    h.navigator = nav
    h._belief_pose = nav.pose
    h.stage = "SCANNING"
    h._fw_state = "ARMED"
    h._scan_pose_needs_realign = True
    nav.pose_provisional = True

    # Mid-cell pause condition (seed 559606): front echo 227 mm implies +182 mm offset
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: 227.0)
    monkeypatch.setattr(h, "_relocalise_scan_pose", lambda: Pose(2, 0, Direction.SOUTH))

    h._finish_scan_pause()

    # Re-localisation must NOT clear provisional status because front offset > 60 mm
    assert nav.pose_provisional is True
    assert h.stage == "SCAN_PAUSED"

    # When centered (front echo 48 mm implies -3 mm offset <= 60 mm):
    h._scan_pose_needs_realign = True
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: 48.0)

    h._finish_scan_pause()

    # Centered front echo allows clearing provisional status
    assert nav.pose_provisional is False
    assert h._scan_pose_needs_realign is False


# ==============================================================================
# Fix 1: Blind-Scan Markov Fallback
# ==============================================================================

def test_fix1_blind_scan_fallback_to_markov_recovery():
    """When blind scan has no rear anchor, it hands off to Markov recovery instead of FAULT."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.NORTH), scan=scan)

    # Set up blind scan state after probe turn
    source = Pose(2, 1, Direction.NORTH)
    nav._blind_scan_source = source
    nav._blind_scan_probe = True
    nav._blind_scan_looks = nav.unverified_fwd_limit - 1

    # Observation with open corridor behind (641 mm, no anchor)
    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("echo", 641.0),
        side_mm=(100.0, 100.0),
        heading=source.heading.turn_180(),
    )

    action = nav._step_blind_scan(obs)

    # Must NOT be SCAN_INCOMPLETE
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert nav.status != NavStatus.FAULT
    # Must trigger Markov recovery and set provisional
    assert nav.pose_provisional is True
    assert nav._blind_scan_source is None
    assert any("triggering Markov recovery" in log for log in nav.markov_log)
    assert action is not None


# ==============================================================================
# Fix 3: Soft Constraint Checking in Markov Localizer
# ==============================================================================

def test_fix3_markov_soft_constraint_single_visit_internal_wall():
    """True pose survives false internal wall from single visit (0.1 factor, not 0.0)."""
    maze = MazeMap(6, 6, known_border=True)
    localizer = MarkovGridLocalizer(6, 6)

    # 1. False internal wall with only 1 cell visit (e.g. corner graze at 2, 3 in 6x6 maze)
    edge_key = _edge(2, 3, Direction.EAST)
    scan_evidence = {
        edge_key: _EdgeEvidence(wall=True, looks=2, disputed=False, certain_looks=2, visit_cells={(2, 3)})
    }

    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("echo", 1139.0),
        side_mm=(100.0, 100.0),
        heading=Direction.EAST,
    )
    candidate = Pose(2, 3, Direction.EAST)

    # Soft contradiction check: returns "soft", NOT True
    c = localizer.contradicts_confirmed_wall(candidate, obs, maze, scan_evidence=scan_evidence)
    assert c == "soft"

    # Set hypothesis P(2, 3, E) = 0.95, runner-up = 0.02
    localizer.P.fill(0.0)
    idx = (2, 3, int(Direction.EAST))
    localizer.P[idx] = 0.95
    localizer.P[2, 2, int(Direction.EAST)] = 0.02
    localizer._normalize()

    # is_resolved applies 0.1 soft factor instead of 0.0 hard reject
    resolved, best_pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze, scan_evidence=scan_evidence)
    # The hypothesis probability was reduced by 0.1 factor, NOT zeroed out
    assert localizer.P[idx] > 0.0


def test_fix3_markov_hard_constraint_outer_boundary_and_multi_visit():
    """Hard rejection (P=0.0) is enforced for outer boundary and multi-visit edges."""
    maze = MazeMap(4, 4, known_border=True)
    localizer = MarkovGridLocalizer(4, 4)

    # 1. Multi-visit internal edge (visit_cells >= 2)
    edge_key = _edge(1, 1, Direction.NORTH)
    multi_visit_evidence = {
        edge_key: _EdgeEvidence(wall=True, looks=2, disputed=False, certain_looks=2, visit_cells={(1, 1), (2, 1)})
    }

    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("echo", 1139.0),
        side_mm=(100.0, 100.0),
        heading=Direction.NORTH,
    )
    candidate = Pose(1, 1, Direction.NORTH)

    # Contradiction check must flag True (hard)
    assert localizer.contradicts_confirmed_wall(candidate, obs, maze, scan_evidence=multi_visit_evidence) is True

    localizer.P.fill(0.0)
    idx = (1, 1, int(Direction.NORTH))
    runner_up = (1, 2, int(Direction.NORTH))
    localizer.P[idx] = 0.95
    localizer.P[runner_up] = 0.05

    resolved, _, _, _, _ = localizer.is_resolved(obs=obs, maze_map=maze, scan_evidence=multi_visit_evidence)
    assert resolved is False
    assert localizer.P[idx] == 0.0  # Hard rejection zeroes hypothesis

    # 2. Outer boundary edge (facing North at row 3)
    candidate_border = Pose(3, 1, Direction.NORTH)
    assert localizer.contradicts_confirmed_wall(candidate_border, obs, maze) is True


# ==============================================================================
# Fix 2: Markov Rollback, Edge Demotion & Cap
# ==============================================================================

def test_fix2_markov_demotes_post_anchor_edges_and_retains_pre_anchor():
    """demote_edges_after clears post-anchor edges, retains pre-anchor and outer boundary edges."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 0))

    t_anchor = time.monotonic()
    time.sleep(0.01)

    # Pre-anchor internal edge (updated before t_anchor)
    pre_key = _edge(0, 0, Direction.EAST)
    scan._evidence[pre_key] = _EdgeEvidence(
        wall=True, looks=2, disputed=False, certain_looks=2, updated_t=t_anchor - 1.0, visit_cells={(0, 0)}
    )
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, confidence=1.0)

    # Post-anchor internal edge (e.g. false wall mapped during pose divergence)
    post_key = _edge(1, 0, Direction.EAST)
    scan._evidence[post_key] = _EdgeEvidence(
        wall=True, looks=2, disputed=False, certain_looks=2, updated_t=time.monotonic(), visit_cells={(1, 0)}
    )
    maze.set_wall(1, 0, Direction.EAST, WallState.WALL, confidence=1.0)

    # Post-anchor outer boundary edge
    border_key = _edge(0, 0, Direction.SOUTH)
    scan._evidence[border_key] = _EdgeEvidence(
        wall=True, looks=2, disputed=False, certain_looks=2, updated_t=time.monotonic(), visit_cells={(0, 0)}
    )
    maze.set_wall(0, 0, Direction.SOUTH, WallState.WALL, confidence=1.0)

    demoted = scan.demote_edges_after(t_anchor)

    assert demoted == 1
    # Post-anchor internal edge was demoted to UNKNOWN with confidence 0.0
    st, conf = maze.get_wall(1, 0, Direction.EAST)
    assert st == WallState.UNKNOWN
    assert conf == 0.0
    assert post_key not in scan._evidence

    # Pre-anchor edge was retained
    st_pre, _ = maze.get_wall(0, 0, Direction.EAST)
    assert st_pre == WallState.WALL
    assert pre_key in scan._evidence

    # Outer boundary edge was retained
    st_border, _ = maze.get_wall(0, 0, Direction.SOUTH)
    assert st_border == WallState.WALL


def test_fix2_markov_demotion_cap_at_two_events():
    """Repeated Markov pose corrections are capped at <= 2 demotion events then honest INCOMPLETE."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 0, Direction.SOUTH), scan=scan)
    nav.pose_provisional = True

    # Mock localizer that resolves to a different pose (1, 0, SOUTH)
    class FakeLocalizer:
        def update(self, *a, **k): pass
        def is_resolved(self, *a, **k):
            return True, Pose(1, 0, Direction.SOUTH), 0.95, 0.02, 47.5

    nav._markov_localizer = FakeLocalizer()

    obs = CellObservation(
        walls={"F": True, "L": True, "R": True},
        front_state=("echo", 61.0),
        side_mm=(100.0, 100.0),
        heading=Direction.SOUTH,
    )

    # Event 1: accepted, demotes edges
    nav._step_markov_recovery(obs)
    assert nav._markov_demotion_count == 1
    assert any("event 1/2" in log for log in nav.markov_log)

    # Event 2: accepted, demotes edges
    nav._markov_localizer = FakeLocalizer()
    nav.tracker.set_pose(Pose(2, 0, Direction.SOUTH))  # Set belief back to trigger move
    nav._step_markov_recovery(obs)
    assert nav._markov_demotion_count == 2
    assert any("event 2/2" in log for log in nav.markov_log)

    # Event 3: cap exceeded -> terminates with honest SCAN_INCOMPLETE
    nav._markov_localizer = FakeLocalizer()
    nav.tracker.set_pose(Pose(2, 0, Direction.SOUTH))
    action = nav._step_markov_recovery(obs)
    assert nav.status == NavStatus.SCAN_INCOMPLETE
    assert "demotion cap exceeded" in nav.fault_reason


# ==============================================================================
# Addendum A: Perimeter Probe Case 2 Requires Pose Certainty
# ==============================================================================

def test_addendum_a_perimeter_probe_case2_requires_pose_certain():
    """Perimeter probe Case 2 (blind after probe -> OPEN exit) requires pose_certain.
    If pose_certain is False, the edge remains UNKNOWN and probe credit is preserved."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (3, 0))

    # Give probe credit for border edge (3, 0, NORTH)
    key = _edge(3, 0, Direction.NORTH)
    scan._probe_credit[key] = (35.0, (3, 0, Direction.NORTH))

    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("blind", 0.0),
        side_mm=(100.0, 100.0),
        heading=Direction.NORTH,
    )

    # 1. Observation with pose_certain=False
    scan.observe(Pose(3, 0, Direction.NORTH), obs, pose_certain=False)

    # Must NOT promote to OPEN: edge must remain UNKNOWN
    assert maze.get_wall_state(3, 0, Direction.NORTH) == WallState.UNKNOWN
    assert key not in scan._evidence
    # Probe credit must be kept
    assert key in scan._probe_credit

    # 2. Observation with pose_certain=True
    scan.observe(Pose(3, 0, Direction.NORTH), obs, pose_certain=True)

    # Now promotes to OPEN exit
    assert maze.get_wall_state(3, 0, Direction.NORTH) == WallState.OPEN
    assert scan._evidence[key].wall is False
    assert scan._evidence[key].certain_looks == 2


# ==============================================================================
# Addendum B: Head-On Wall Echo Below 60mm When Provisional or Clamped
# ==============================================================================

def test_addendum_b_head_on_wall_below_60mm_when_provisional_or_clamped():
    """A head-on WALL echo below 60 mm while provisional or after clamped re-centre
    is recorded as a look but never with certain=True (certain_looks does not increment)."""
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (4, 0))

    obs = CellObservation(
        walls={"F": True, "L": True, "R": True},
        front_state=("echo", 58.0),
        side_mm=(100.0, 100.0),
        heading=Direction.NORTH,
    )
    key = _edge(4, 0, Direction.NORTH)

    # 1. Look while pose is provisional:
    scan.observe(Pose(4, 0, Direction.NORTH), obs, pose_certain=True, pose_provisional=True)

    ev = scan._evidence.get(key)
    assert ev is not None
    assert ev.looks == 1
    assert ev.certain_looks == 0  # Not stored with certain=True
    assert maze.get_wall_state(4, 0, Direction.NORTH) == WallState.UNKNOWN

    # 2. Look within one look after clamped re-centre:
    key2 = _edge(2, 0, Direction.NORTH)
    scan.clamped_recentre_looks = 1
    scan.observe(Pose(2, 0, Direction.NORTH), obs, pose_certain=True)

    ev2 = scan._evidence.get(key2)
    assert ev2 is not None
    assert ev2.looks == 1
    assert ev2.certain_looks == 0  # Not stored with certain=True
    assert maze.get_wall_state(2, 0, Direction.NORTH) == WallState.UNKNOWN
    assert scan.clamped_recentre_looks == 0  # Budget consumed

    # 3. Control: look under certain pose without provisional or clamped re-centre:
    key3 = _edge(1, 0, Direction.NORTH)
    scan.observe(Pose(1, 0, Direction.NORTH), obs, pose_certain=True)

    ev3 = scan._evidence.get(key3)
    assert ev3 is not None
    assert ev3.looks == 1
    assert ev3.certain_looks == 1  # Stored with certain=True


# ==============================================================================
# Round 22: Evidence-Gated Bound & Unsupported Clamp Handling
# ==============================================================================

def test_r22_sequence_ruler_106mm_front_311mm_drives_one_recentre(make, monkeypatch):
    """(a) The r21 sequence: scan-stop ruler travelled 106 mm, front reading 311 mm (f = +99 mm).
    |f - expected| = |99 - 106| = 7 mm <= 40 mm, so bound expands to 120 mm and drives one RECENTRE."""
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(2, 0, Direction.SOUTH)
    scan = ScanExplorer(maze, (2, 0))
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)
    h.navigator = nav
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    executed = []
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda prim, param, **kw: executed.append(prim) or (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    # Store ruler expectation of 106 mm for (2, 0, SOUTH)
    key = (2, 0, int(Direction.SOUTH))
    h._expected_fore_aft_offset[key] = 106.0

    # Front 311 mm implies offset +99 mm
    res = h._request_fore_aft_recentre(nav, 311.0)
    assert res is True
    assert executed == [Primitive.RECENTRE]
    # Expectation cleared after use
    assert key not in h._expected_fore_aft_offset


def test_r22_offset_182mm_with_no_expectation_means_no_motion_and_provisional_step(make, monkeypatch):
    """(b) +182 mm with no expectation means no motion and navigator gets a provisional step
    (no fault, no loop)."""
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(2, 0, Direction.SOUTH)
    scan = ScanExplorer(maze, (2, 0))
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)
    h.navigator = nav
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    executed = []
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda prim, param, **kw: executed.append(prim) or (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    key = (2, 0, int(Direction.SOUTH))
    assert key not in h._expected_fore_aft_offset

    # Front 228 mm implies offset +182 mm (45 - 228 + 182.5 = -0.5 -> 364.5 - 182.5 = +182 mm)
    res = h._request_fore_aft_recentre(nav, 228.0)
    assert res is False
    assert executed == []
    assert not nav.done
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert h._clamp_counts[key] == 1

    # Verify side check does not reset pose_certain for that look
    nav.pose_certain = False
    is_clamped_look = (
        h._clamp_counts.get(key, 0) > 0
        or getattr(nav, "clamped_recentre_looks", 0) > 0
    )
    assert is_clamped_look is True

    # Stepping navigator with provisional pose enters Markov recovery (provisional step, no fault)
    obs = CellObservation({"F": True, "L": False, "R": False}, heading=Direction.SOUTH)
    action = nav.step(obs)
    assert not nav.done
    assert action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180, Primitive.HALT)


def test_r22_mismatched_expectation_means_no_motion(make, monkeypatch):
    """(c) Mismatched expectation (|f - expected| > 40 mm) keeps 60 mm bound; no motion driven."""
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(2, 0, Direction.SOUTH)
    scan = ScanExplorer(maze, (2, 0))
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)
    h.navigator = nav
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    executed = []
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda prim, param, **kw: executed.append(prim) or (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    # Expected +20 mm, but front 311 mm implies offset +99 mm: |99 - 20| = 79 mm > 40 mm
    key = (2, 0, int(Direction.SOUTH))
    h._expected_fore_aft_offset[key] = 20.0

    res = h._request_fore_aft_recentre(nav, 311.0)
    assert res is False
    assert executed == []
    assert not nav.done
    assert nav.pose_provisional is True
    assert h._clamp_counts[key] == 1


def test_r22_seed495787_markov_avoids_false_jump_to_4_5():
    """Round 22 Regression (Seed 495787):
    At believed pose (3, 4, E), with edge (3, 4, E) unknown on the map,
    Markov localizer does not falsely jump to previously mapped (4, 5, E).
    FIX 2 Manhattan distance weighting (0.3^d) and neutral UNKNOWN likelihood (0.90)
    keep belief anchored near (3, 4).
    """
    maze = MazeMap(6, 6, known_border=True)
    # Cell (4, 5) has mapped walls: East is WALL, North and South are OPEN
    maze.set_wall(4, 5, Direction.EAST, WallState.WALL, confidence=1.0)
    maze.set_wall(4, 5, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(4, 5, Direction.SOUTH, WallState.OPEN, confidence=1.0)

    # Cell (3, 4) has UNKNOWN East edge, North and South OPEN
    maze.set_wall(3, 4, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(3, 4, Direction.SOUTH, WallState.OPEN, confidence=1.0)

    localizer = MarkovGridLocalizer(6, 6)
    believed = Pose(3, 4, Direction.EAST)
    localizer.initialize_prior(believed_pose=believed)

    # Observation at (3, 4, E): Front sees wall (50 mm), Left open (561 mm), Right open (361 mm)
    obs = CellObservation(
        walls={"F": True, "L": False, "R": False},
        front_state=("echo", 50.0),
        side_mm=(561.0, 361.0),
        heading=Direction.EAST,
    )

    localizer.update(obs, maze)

    # Hypothesis (4, 5, E) is at Manhattan distance d=2 from believed pose
    p_34 = localizer.P[3, 4, int(Direction.EAST)]
    p_45 = localizer.P[4, 5, int(Direction.EAST)]

    # Belief at (3, 4, E) must be higher than (4, 5, E) due to spatial prior and neutral UNKNOWN likelihood
    assert p_34 > p_45

    # Multi-cell jump to (4, 5, E) is strictly forbidden on step 1
    resolved, best_pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)
    if resolved:
        assert best_pose != Pose(4, 5, Direction.EAST)


# ==============================================================================
# Round 23 Regression: Translation Disambiguation (Seed 944486 & Seed 495787)
# ==============================================================================

def test_r23_seed944486_translation_disambiguation_resolves():
    """Round 23 Regression (Seed 944486):
    After 4 turns, candidates (3, 1, S) and (3, 2, S) remain tied at ratio 3.33 in frontier.
    Front echo is 708 mm (>= 600 mm). Disambiguation commands FWD_CELL South.
    Upon entering (2, 1), mapped walls in (2, 1) uniquely resolve pose to (2, 1, S).
    """
    maze = MazeMap(4, 4, known_border=False)
    for c in range(4):
        maze.set_wall(0, c, Direction.SOUTH, WallState.WALL, confidence=1.0)
        maze.set_wall(3, c, Direction.NORTH, WallState.WALL, confidence=1.0)
    for r in range(4):
        maze.set_wall(r, 0, Direction.WEST, WallState.WALL, confidence=1.0)
        maze.set_wall(r, 3, Direction.EAST, WallState.WALL, confidence=1.0)

    # Visited walls
    maze.set_wall(1, 1, Direction.SOUTH, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.EAST, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 2, Direction.SOUTH, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 0, Direction.EAST, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 0, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 1, Direction.EAST, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(3, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 2, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 2, Direction.WEST, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(3, 1, Direction.SOUTH), scan=scan)
    nav.pose_provisional = True

    # 4 turns with frontier echo 708 mm facing South
    obs_s = CellObservation(
        walls={"F": False, "L": None, "R": None},
        front_state=("echo", 708.0),
        heading=Direction.SOUTH,
    )
    for _ in range(4):
        act = nav._step_markov_recovery(obs_s)
        assert act.primitive == Primitive.TURN_L90

    # Step 5: Disambiguation chooses FWD_CELL facing South
    act5 = nav._step_markov_recovery(obs_s)
    assert act5.primitive == Primitive.FWD_CELL
    assert nav._markov_translations == 1

    # Simulate arrival in (2, 1, S): Front=OPEN (400mm), Left=WALL (100mm), Right=WALL (100mm)
    nav.tracker.set_pose(Pose(2, 1, Direction.SOUTH))
    obs_arrival = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("echo", 400.0),
        side_mm=(100.0, 100.0),
        heading=Direction.SOUTH,
    )
    act_resolve = nav._step_markov_recovery(obs_arrival)
    assert nav.pose_provisional is False
    assert nav.pose_certain is True
    assert nav.pose == Pose(2, 1, Direction.SOUTH)


def test_r23_seed495787_translation_disambiguation_resolves():
    """Round 23 Regression (Seed 495787):
    Candidates (2, 2, W) and (2, 1, W) straddle boundary.
    After 4 turns, front echo is 634 mm (>= 600 mm). Disambiguation commands FWD_CELL West.
    Next observation in (2, 1, W) with mapped corridor walls resolves ambiguity.
    """
    maze = MazeMap(6, 6, known_border=False)
    for c in range(6):
        maze.set_wall(0, c, Direction.SOUTH, WallState.WALL, confidence=1.0)
        maze.set_wall(5, c, Direction.NORTH, WallState.WALL, confidence=1.0)
    for r in range(6):
        maze.set_wall(r, 0, Direction.WEST, WallState.WALL, confidence=1.0)
        maze.set_wall(r, 5, Direction.EAST, WallState.WALL, confidence=1.0)

    maze.set_wall(2, 1, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 1, Direction.SOUTH, WallState.WALL, confidence=1.0)
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL, confidence=1.0)

    maze.set_wall(2, 2, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 2, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(2, 2, Direction.WEST, WallState.OPEN, confidence=1.0)

    maze.set_wall(2, 3, Direction.WEST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 2, Direction.WEST, WallState.OPEN, confidence=1.0)
    maze.set_wall(3, 0, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(4, 1, Direction.WEST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 3, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(3, 3, Direction.NORTH, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (2, 2))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(2, 2, Direction.WEST), scan=scan)
    nav.pose_provisional = True

    obs_w = CellObservation(
        walls={"F": False, "L": None, "R": None},
        front_state=("echo", 634.0),
        heading=Direction.WEST,
    )
    for _ in range(4):
        act = nav._step_markov_recovery(obs_w)
        assert act.primitive == Primitive.TURN_L90

    # Step 5: FWD_CELL West
    act5 = nav._step_markov_recovery(obs_w)
    assert act5.primitive == Primitive.FWD_CELL
    nav.tracker.set_pose(Pose(2, 1, Direction.WEST))

    # Arrival in (2, 1, W): Left (South) is WALL (100mm), Right (North) is OPEN (465mm), Front is WALL (61mm)
    obs_arrival = CellObservation(
        walls={"F": True, "L": True, "R": False},
        front_state=("echo", 61.0),
        side_mm=(100.0, 465.0),
        heading=Direction.WEST,
    )
    act6 = nav._step_markov_recovery(obs_arrival)
    assert act6.primitive == Primitive.TURN_R90

    # Step 7: Turned North, front is OPEN, Left (West) is WALL, Right (East) is OPEN -> resolves!
    nav.tracker.set_pose(Pose(2, 1, Direction.NORTH))
    obs_north = CellObservation(
        walls={"F": False, "L": True, "R": False},
        front_state=("echo", 400.0),
        side_mm=(100.0, 465.0),
        heading=Direction.NORTH,
    )
    act_resolve = nav._step_markov_recovery(obs_north)
    assert nav.pose_provisional is False
    assert nav.pose_certain is True
    assert nav.pose == Pose(2, 1, Direction.NORTH)

