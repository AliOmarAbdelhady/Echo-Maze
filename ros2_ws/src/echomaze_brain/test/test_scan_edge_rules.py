import pytest
import math
import time
import test_brain_node_modes as m
from echomaze_brain.core.types import (
    CellObservation,
    Direction,
    PlannedAction,
    Pose,
    Primitive,
    WallState,
)
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.front_check import FrontBandParams
from echomaze_brain.core.scan_explorer import ScanExplorer, ScanOutcome, _EdgeEvidence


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


def test_replay_batch1_attempt1_blanking_zone_blind_does_not_promote_or_dispute():
    """Batch 1 Attempt 1 replay:
    Robot sits ~37.5 mm from south perimeter wall (in blanking zone).
    Front channel reads ("blind", None) with F=False.
    BLIND != CLEAR rule prevents front blind look from creating OPEN or disputing flank wall.
    Head-on authority: flank sonars propose, but head-on settled look confirms WALL.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 1))
    pose = Pose(0, 1, Direction.SOUTH)

    # 1. Robot facing south at (0, 1): front sonar in blanking zone reads blind
    blind_front = CellObservation({"F": False, "L": True, "R": True}, front_state=("blind", None))
    scan.observe(pose, blind_front)
    assert scan.exits() == []
    assert maze.get_wall_state(0, 1, Direction.SOUTH) == WallState.UNKNOWN
    # Blind front look must NEVER increment retries toward starvation
    assert scan._front_looks.get((0, 1, Direction.SOUTH), 0) == 0

    # 2. Flank sonar sees south wall when facing WEST (left is SOUTH) -> proposes candidate
    facing_west = Pose(0, 1, Direction.WEST)
    obs_flank = CellObservation({"F": False, "L": True, "R": False}, front_state=("echo", 350.0))
    scan.observe(facing_west, obs_flank)
    # Side sonar only proposes: edge remains UNKNOWN in map
    assert maze.get_wall_state(0, 1, Direction.SOUTH) == WallState.UNKNOWN

    # 3. Repeat blind front look facing south - must NOT dispute or reset candidate
    scan.observe(pose, blind_front)
    assert maze.get_wall_state(0, 1, Direction.SOUTH) == WallState.UNKNOWN

    # 4. Head-on re-look confirms wall
    head_on_echo = CellObservation({"F": True, "L": True, "R": True}, front_state=("echo", 77.5))
    scan.observe(pose, head_on_echo)
    assert maze.get_wall_state(0, 1, Direction.SOUTH) == WallState.WALL
    assert scan.exits() == []


def test_replay_batch1_attempt3_trusted_k0_travel_mismatch_reverts_pose_and_marks_wall(make, monkeypatch):
    """Batch 1 Attempt 3 replay:
    Robot at (2, 2) facing EAST commands FWD_CELL x1 into an unmapped wall.
    Travel check measures k=0 (pre=80 mm, post=43 mm <= 515 mm, travelled=37 mm).
    Under trusted_k0, belief pose is reverted to (2, 2), edge (2, 2, EAST) is classified as WALL.
    """
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 2, Direction.EAST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"

    action = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(action, True)
    assert nav.pose == Pose(2, 3, Direction.EAST)

    pre = [80.0, 80.0, 80.0]
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [43.0, 43.0, 43.0])

    verified = h._verify_after_fwd(nav, pre, 1)
    assert verified is True

    assert nav.pose == Pose(2, 2, Direction.EAST)
    assert h._belief_pose == Pose(2, 2, Direction.EAST)
    assert maze.get_wall_state(2, 2, Direction.EAST) == WallState.WALL
    key = (2, 2, Direction.EAST)
    assert key in scan._evidence
    assert scan._evidence[key].wall is True

    obs = CellObservation({"F": True, "L": False, "R": False}, heading=Direction.EAST)
    next_action = nav.step(obs)
    assert next_action.primitive != Primitive.FWD_CELL


def test_replay_batch1_attempt4_interior_open_requires_two_affirmative_looks():
    """Batch 1 Attempt 4 replay:
    At (0, 4) facing WEST, flank sonar glance sees right (NORTH) as clear (wall=False).
    Flank alone cannot confirm. Head-on look confirms OPEN.
    """
    maze = MazeMap(7, 7, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    pose = Pose(0, 4, Direction.WEST)

    glance = CellObservation({"F": True, "L": False, "R": False})
    scan.observe(pose, glance)
    assert maze.get_wall_state(0, 4, Direction.NORTH) == WallState.UNKNOWN

    head_on = Pose(0, 4, Direction.NORTH)
    clear_front = CellObservation({"F": False, "L": True, "R": True}, front_state=("echo", 350.0))
    scan.observe(head_on, clear_front)
    assert maze.get_wall_state(0, 4, Direction.NORTH) == WallState.OPEN


def test_replay_batch2_attempt0_blanking_backoff_and_relook_does_not_starve_retries():
    """Batch 2 Attempt 0 replay:
    Robot at (0, 2) facing SOUTH is at d=46.9 mm from the perimeter wall (blanking zone).
    Front observation is ("blind", None).
    Under §3.2:
    - Blanking must NEVER be credited as a front look against max_front_looks=4.
    - Automated 40 mm back-off places robot at d=86.9 mm.
    - Re-look provides valid echo confirming WALL, preventing SCAN_INCOMPLETE.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 2), max_front_looks=4)
    pose = Pose(0, 2, Direction.SOUTH)

    # 1. 4 consecutive blind observations at d=46.9 mm
    blind_obs = CellObservation({"F": False, "L": True, "R": True}, front_state=("blind", None))
    for _ in range(4):
        scan.observe(pose, blind_obs)

    # Front look count must NOT be incremented: retries are NOT starved
    assert scan._front_looks.get((0, 2, Direction.SOUTH), 0) == 0
    assert maze.get_wall_state(0, 2, Direction.SOUTH) == WallState.UNKNOWN

    # Cell (0, 2) remains an active target, NOT abandoned
    decision = scan.decide(pose)
    assert decision.outcome != ScanOutcome.INCOMPLETE

    # 2. Re-look after 40 mm back-off (d=86.9 mm in canonical wall band)
    relook_obs = CellObservation({"F": True, "L": True, "R": True}, front_state=("echo", 86.9))
    scan.observe(pose, relook_obs)
    scan.observe(pose, relook_obs)

    # Wall is confirmed cleanly
    assert maze.get_wall_state(0, 2, Direction.SOUTH) == WallState.WALL


def test_replay_batch2_attempt1_post_pause_cardinal_relocalisation(make, monkeypatch):
    """Batch 2 Attempt 1 replay:
    Mid-scan pause aborted TURN_R90 at ~45 degrees.
    _reconcile_scan_stop flagged pose_provisional and latched _scan_pose_needs_realign.
    Under §3.2, Resume triggers _relocalise_scan_pose() which snaps to nearest cardinal,
    matches 3-sensor profile within +-1 cell, clears pose_provisional, and resumes scan.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    # Wall on North and West of (2, 2)
    maze.set_wall(2, 2, Direction.NORTH, WallState.WALL)
    maze.set_wall(2, 2, Direction.WEST, WallState.WALL)
    maze.set_wall(2, 2, Direction.EAST, WallState.OPEN)
    maze.set_wall(2, 2, Direction.SOUTH, WallState.OPEN)

    h = make().brain
    h.maze_map = maze
    h.scan = scan
    h.cell_size = 0.365
    h._belief_pose = Pose(2, 2, Direction.NORTH)
    h.stage = "SCAN_PAUSED"
    h._fw_state = "ARMED"
    h._heading_frame_valid = True
    h._scan_pose_needs_realign = True
    h._latest_yaw = (100.0, 0.0)  # Facing North
    h.arm_heading_reference = Direction.NORTH

    # Sonar profile at (2, 2) facing North: Front=WALL (65 mm), Left=WALL (65 mm), Right=OPEN (800 mm)
    monkeypatch.setattr(h, "_recent_front_mm", lambda *a, **k: 65.0)
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel: 65.0 if rel == "L" else 800.0)

    # Calling start_navigation with SCAN should succeed via deterministic re-localisation
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    msg = h._start_navigation("SCAN", None)
    assert "SCAN started at cell (2,2)" in msg
    assert h.stage == "SCANNING"
    assert h._scan_pose_needs_realign is False
    assert h._belief_pose == Pose(2, 2, Direction.NORTH)


def test_replay_batch2_attempt2_per_fwd_longitudinal_verification_catches_drift(make, monkeypatch):
    """Batch 2 Attempt 2 replay:
    Robot at (1, 2) facing SOUTH commands FWD_CELL into the row 0 south wall.
    Pre=418 mm, Post=45 mm (k=0, post_mm <= 515 mm).
    Per-FWD verification detects physical wall stop, reverts belief pose to (1, 2),
    and records WALL, preventing the full-cell drift into row 0.
    """
    maze = MazeMap(5, 5, known_border=False)
    scan = ScanExplorer(maze, (3, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 2, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"

    action = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(action, True)
    assert nav.pose == Pose(0, 2, Direction.SOUTH)

    pre = [45.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [45.0] * 3)

    verified = h._verify_after_fwd(nav, pre, 1)
    assert verified is True

    # Belief pose MUST be reverted to (1, 2)
    assert nav.pose == Pose(1, 2, Direction.SOUTH)
    assert h._belief_pose == Pose(1, 2, Direction.SOUTH)
    assert maze.get_wall_state(1, 2, Direction.SOUTH) == WallState.WALL


def test_replay_batch2_attempt3_long_corridor_far_echo_does_not_mark_wall(make, monkeypatch):
    """Batch 2 Attempt 3 replay:
    Robot at (2, 4) facing WEST commands FWD_CELL into a 1.16 m open corridor.
    Front sonar reads pre=[1164] * 3, post=[1156] * 3 (delta=8 mm, k=0).
    Under strict k=0 gate (post_mm <= 515 mm), because post_mm=1156 > 515 mm,
    this is NOT treated as a physical wall collision.
    The edge (2, 4, WEST) is NOT marked WALL and cell (2, 4) is NOT disconnected.
    """
    maze = MazeMap(6, 6, known_border=False)
    scan = ScanExplorer(maze, (1, 4))
    scan.record_traversal(1, 4, Direction.NORTH)
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 4, Direction.WEST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"

    action = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(action, True)
    assert nav.pose == Pose(2, 3, Direction.WEST)

    pre = [1164.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [1156.0] * 3)

    verified = h._verify_after_fwd(nav, pre, 1)
    # Travel correction withheld; edge NOT marked WALL
    assert maze.get_wall_state(2, 4, Direction.WEST) != WallState.WALL
    # Pose remains at (2, 3)
    assert nav.pose == Pose(2, 3, Direction.WEST)
    # Scan root (1, 4) remains connected to (2, 4)
    assert (2, 4) in scan._reachable()


def test_replay_batch2_attempt4_long_corridor_far_echo_does_not_disconnect(make, monkeypatch):
    """Batch 2 Attempt 4 replay:
    Robot at (1, 0) facing NORTH commands FWD_CELL into a 1.31 m open corridor.
    pre=[1312] * 3, post=[1288] * 3 (delta=24 mm, k=0).
    Strict k=0 gate rejects wall marking (post=1288 > 515 mm).
    Edge (1, 0, NORTH) is NOT marked WALL.
    """
    maze = MazeMap(7, 7, known_border=False)
    scan = ScanExplorer(maze, (3, 5))
    # Confirm traversal from root to (1, 0)
    scan.record_traversal(3, 5, Direction.WEST)
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 0, Direction.NORTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"

    action = PlannedAction(Primitive.FWD_CELL, 1)
    nav.commit(action, True)

    pre = [1312.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [1288.0] * 3)

    verified = h._verify_after_fwd(nav, pre, 1)
    assert maze.get_wall_state(1, 0, Direction.NORTH) != WallState.WALL
    assert nav.pose == Pose(2, 0, Direction.NORTH)


def test_atob_and_escape_trusted_k0_bounded_revert(make, monkeypatch):
    """NEXT-FIXES §2 replay:
    Verifies that A_TO_B and ESCAPE apply trusted k=0 revert when bounded by pitch + 150 mm (515 mm).
    - Unmapped obstacle at post=43 mm <= 515 mm reverts pose and records WALL.
    - Open corridor move with distant echo at post=801 mm > 515 mm does NOT revert pose to WALL.
    """
    maze = MazeMap(4, 4, known_border=False)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(1, 1, Direction.EAST), goal_cells=[(3, 3)], use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "NAVIGATING"

    # 1. Close unmapped wall (post=43 mm <= 515 mm)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(1, 2, Direction.EAST)

    pre = [80.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [43.0] * 3)
    verified = h._verify_after_fwd(nav, pre, 1)
    assert verified is True
    # Reverted to (1, 1) and classified WALL
    assert nav.pose == Pose(1, 1, Direction.EAST)
    assert maze.get_wall_state(1, 1, Direction.EAST) == WallState.WALL

    # 2. Far corridor echo (post=801 mm > 515 mm)
    maze.set_wall(1, 1, Direction.NORTH, WallState.OPEN)
    nav.tracker.set_pose(Pose(1, 1, Direction.NORTH))
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(2, 1, Direction.NORTH)

    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [801.0] * 3)
    verified = h._verify_after_fwd(nav, [783.0] * 3, 1)
    # Does NOT classify as WALL
    assert maze.get_wall_state(1, 1, Direction.NORTH) != WallState.WALL


def test_scan_lateral_drift_triggers_turn_recenter(make, monkeypatch):
    """Verifies that in SCAN mode, when side sonar shows < 50 mm clearance before FWD_CELL,
    an in-place turn wobble/re-centre is executed, bounded to 1 per cell.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    scan.record_wall(0, 0, Direction.NORTH)
    scan.record_wall(0, 0, Direction.SOUTH)
    scan.record_wall(0, 0, Direction.WEST)
    scan.record_traversal(0, 0, Direction.EAST)
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 0, Direction.EAST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    monkeypatch.setattr(h, "_verify_after_fwd", lambda *a, **k: True)
    monkeypatch.setattr(h, "_resense", lambda: True)

    executed_primitives = []
    def fake_execute(prim, param, *, scan_motion=False):
        executed_primitives.append(prim)
        return True, "DONE"
    monkeypatch.setattr(h, "_execute_primitive_detail", fake_execute)
    monkeypatch.setattr(h, "_execute_primitive_action", lambda prim, param: (executed_primitives.append(prim), True)[1])
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **kwargs: 21.0 if rel == "R" else 150.0)

    obs = CellObservation({"F": False, "L": True, "R": True}, heading=Direction.EAST)
    h._latest_obs = obs

    h._test_tick()

    assert Primitive.TURN_L90 in executed_primitives
    assert Primitive.TURN_R90 in executed_primitives
    assert h._scan_recentered_cell == (0, 0)


def test_replay_batch3_attempt0_front_wall_at_43mm_resolves_and_makes_progress(make, monkeypatch):
    """Batch 3 Attempt 0 replay:
    Robot at (1, 3) facing EAST ended FWD with front at 43.5 mm.
    Under physical geometry:
    - FRONT_STOP_MM ~ 45-50 mm is the designed wall distance for a centred robot.
    - 43.5 mm is within the adjacent-wall band ([20, FRONT_STOP + pitch/2]).
    - It must resolve as WALL, confirming the edge and advancing the scan rather than livelocking.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 2))
    scan.record_traversal(1, 2, Direction.EAST)
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 3, Direction.EAST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    executed = []
    def fake_exec(prim, param):
        executed.append(prim)
        return True
    monkeypatch.setattr(h, "_execute_primitive_action", fake_exec)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("echo", 43.5))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 43.5)

    # 43.5 mm is recognized as head-on adjacent wall
    obs = CellObservation({"F": True, "L": False, "R": True}, front_state=("echo", 43.5), heading=Direction.EAST)
    h._latest_obs = obs
    h._test_tick()

    # Second look confirms the wall
    h._latest_obs = obs
    h._test_tick()

    assert maze.get_wall_state(1, 3, Direction.EAST) == WallState.WALL
    assert h._blanking_reobserve_count == 0
    assert h.stage == "SCANNING"
    # Action selected is a turn to survey next frontier, not a stuck HALT loop
    assert nav.last_scan_decision.outcome == ScanOutcome.MOVE
    assert nav.last_scan_decision.action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180)


def test_replay_batch3_attempt1_mid_scan_pause_relocalises_in_paused_stage(make, monkeypatch):
    """Batch 3 Attempt 1 replay:
    Robot at (2, 1) facing SOUTH paused mid-turn (TURN_180 aborted at ~145 deg).
    _reconcile_scan_stop latched _scan_pose_needs_realign = True.
    Under the fix, _finish_scan_pause() executes _relocalise_scan_pose() immediately
    upon settling in SCAN_PAUSED.
    It matches the 3-sensor profile within +-1 cell (Left=OPEN, Right=WALL at (2, 1) S),
    clears pose_provisional, sets pose_known=True, and enables Resume without recovery.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 2))
    # Map edges known at pause in Attempt 1:
    # Cell (2, 2)
    maze.set_wall(2, 2, Direction.NORTH, WallState.WALL)
    maze.set_wall(2, 2, Direction.SOUTH, WallState.OPEN)
    maze.set_wall(2, 2, Direction.EAST, WallState.WALL)
    maze.set_wall(2, 2, Direction.WEST, WallState.OPEN)
    scan.record_traversal(2, 2, Direction.WEST)
    # Cell (2, 1)
    maze.set_wall(2, 1, Direction.EAST, WallState.OPEN)
    maze.set_wall(2, 1, Direction.WEST, WallState.WALL)

    h = make().brain
    h.maze_map = maze
    h.scan = scan
    h.cell_size = 0.365
    h._belief_pose = Pose(2, 1, Direction.SOUTH)
    h._fw_state = "ARMED"
    h._heading_frame_valid = True
    h._scan_pose_needs_realign = True
    # In Attempt 1, truth yaw at pause was 2.5329 rad
    h._latest_yaw = (1795145669.0, 2.5329)
    h.arm_heading_reference = Direction.SOUTH

    nav = Navigator(maze, NavMode.SCAN, Pose(2, 1, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    nav.pose_provisional = True
    h.navigator = nav

    # Sonar evidence at rest at (2, 1) facing South:
    # Front=South (unknown / far), Left=East (open, 800 mm), Right=West (wall, 65 mm)
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 400.0)
    monkeypatch.setattr(h, "_recent_side_mm", lambda rel, **k: 800.0 if rel == "L" else 65.0)

    # Calling _finish_scan_pause settles into SCAN_PAUSED and deterministically re-localises
    h._finish_scan_pause()

    assert h.stage == "SCAN_PAUSED"
    assert h._scan_pose_needs_realign is False
    assert nav.pose_provisional is False
    assert h._belief_pose == Pose(2, 1, Direction.SOUTH)
    state = h._mode_state_fields()
    # Exactly what scan_scenario.py:143 asserts:
    assert state["pose"]["pose_known"] is True
    assert state["pose"]["pose_provisional"] is False

    # Calling _start_navigation succeeds without recovery error
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    msg = h._start_navigation("SCAN", None)
    assert "SCAN started" in msg
    assert h.stage == "SCANNING"


def test_replay_batch3_attempt2_perimeter_wall_at_43mm_resolves(make, monkeypatch):
    """Batch 3 Attempt 2 replay:
    Robot at (0, 3) facing SOUTH towards perimeter wall. Front reads 43.5 mm.
    Under physical geometry:
    - 43.5 mm is within the adjacent perimeter wall band ([20, FRONT_STOP + pitch/2]).
    - It confirms the SOUTH perimeter wall as WallState.WALL.
    - The frontier is resolved without livelocking in silent HALT loops.
    """
    maze = MazeMap(5, 5, known_border=False)
    scan = ScanExplorer(maze, (1, 3))
    scan.record_traversal(1, 3, Direction.SOUTH)
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 3, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("echo", 43.5))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 43.5)

    obs = CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 43.5), heading=Direction.SOUTH)

    # Observe twice to confirm
    h._latest_obs = obs
    h._test_tick()
    h._latest_obs = obs
    h._test_tick()

    assert maze.get_wall_state(0, 3, Direction.SOUTH) == WallState.WALL
    assert h._blanking_reobserve_count == 0
    assert h.stage == "SCANNING"
    assert nav.last_scan_decision.outcome == ScanOutcome.MOVE


def test_replay_batch3_safety_net_truly_blind_terminates_in_incomplete_without_wobble(make, monkeypatch):
    """Safety net test:
    When front sensor reads genuinely blind (<= 20 mm or sentinel blind with no echo),
    retries are bounded to 3, terminating cleanly in SCAN_INCOMPLETE without any wobble.
    """
    maze = MazeMap(5, 5, known_border=False)
    scan = ScanExplorer(maze, (1, 3))
    scan.record_traversal(1, 3, Direction.SOUTH)
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 3, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    executed = []
    def fake_exec(prim, param):
        executed.append(prim)
        return True

    monkeypatch.setattr(h, "_execute_primitive_action", fake_exec)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    # Truly blind (< 20 mm physical deadband)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 15.0)

    blind_obs = CellObservation({"F": None, "L": False, "R": False}, front_state=("blind", None), heading=Direction.SOUTH)

    for _ in range(5):
        if h.stage != "SCANNING":
            break
        h._latest_obs = blind_obs
        h._test_tick()

    assert h.stage == "SCAN_INCOMPLETE"
    assert "front blanking unresolved after retries" in nav.fault_reason
    # Zero wobble turns: pointless TURN_L90/TURN_R90 wobble is eliminated
    assert Primitive.TURN_L90 not in executed
    assert Primitive.TURN_R90 not in executed


def test_replay_batch4_a0_a1_post_turn_deadzone_backoff_and_recovery(make, monkeypatch):
    """Replay Batch 4 A0 (seed 174915) & A1 (seed 430985):
    After TURN_180 / TURN_L90 at cell centre facing SOUTH perimeter wall,
    robot turn scrub shifted chassis ~47 mm into physical HC-SR04 deadzone (< 20 mm).
    Firmware bounded reverse back-off pulls nose back ~40 mm into valid operating band (45-55 mm).
    Brain waits for fresh front sample, reads valid echo 45 mm, confirms WALL, and scan continues.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 2))
    scan.record_traversal(0, 1, Direction.EAST)
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 2, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    # Post-backoff valid front echo at 45.0 mm
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("echo", 45.0))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 45.0)

    obs = CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 45.0), heading=Direction.SOUTH)

    # Observe twice to confirm edge per scan exploration rules
    h._latest_obs = obs
    h._test_tick()
    h._latest_obs = obs
    h._test_tick()

    assert maze.get_wall_state(0, 2, Direction.SOUTH) == WallState.WALL
    assert h._blanking_reobserve_count == 0
    assert h.stage == "SCANNING"
    assert nav.last_scan_decision.outcome == ScanOutcome.MOVE


def test_replay_batch4_a2_unanchored_ruler_and_tightened_margin():
    """Replay Batch 4 A2 (seed 272866):
    pre=[990] post=[786] gave travel delta 204 mm.
    1. Far corridor echoes (> 515 mm) must return NO_DATA (unanchored).
    2. Anchored 204 mm delta must be rejected as MISMATCH by the +-60 mm ruler.
    """
    from echomaze_brain.core.front_check import TravelCheckParams, TravelVerdict, check_travel
    p = TravelCheckParams(pitch_mm=365.0, margin_mm=60.0, far_ruler_max_mm=515.0)

    # 1. Unanchored far corridor readings matching commanded distance (both > 515 mm)
    v1, k1, why1 = check_travel([1150.0] * 3, [785.0] * 3, 1, p)
    assert v1 == TravelVerdict.NO_DATA
    assert "unanchored" in why1

    # 2. 204 mm travel delta (990 -> 786 mm) rejected as MISMATCH by strict +-60 mm ruler
    v2, k2, why2 = check_travel([990.0] * 3, [786.0] * 3, 1, p)
    assert v2 == TravelVerdict.MISMATCH
    assert k2 == 1
    assert "204" in why2


def test_replay_batch5_a0_exit_gap_probe_no_echo_stays_unknown(make, monkeypatch):
    """Replay Batch 5 A0 (seed 281983):
    Robot at cell (3,2) turns to face North at the maze boundary exit gap.
    Facing outside the maze into free space, sensor returns no echo: ("blind", None).
    Firmware executes post-turn bounded back-off (40 mm) and reports ticks_traveled = 40.
    Look taken after verified sensor displacement >= 30 mm with valid side echoes (L=466 mm, R=90 mm).
    No echo is not free-space evidence: a smooth or tilted wall can also return no echo.
    Edge (3,2,N) therefore remains UNKNOWN and gets another bounded look.
    """
    maze = MazeMap(4, 4, known_border=False)
    # Seed (2,2,NORTH) as OPEN so (3,2) is reachable from (2,2)
    maze.set_wall(2, 2, Direction.NORTH, WallState.OPEN, confidence=1.0)
    scan = ScanExplorer(maze, (2, 2))
    nav = Navigator(maze, NavMode.SCAN, Pose(3, 2, Direction.NORTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    # Firmware reports 40 mm back-off displacement on the turn
    h._last_turn_backoff_mm = 40.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: None)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])

    # Observation at boundary: front is blind, sides see corridor/wall
    obs = CellObservation(
        {"F": None, "L": False, "R": True},
        front_state=("blind", None),
        side_echo=(True, True),
        heading=Direction.NORTH,
    )

    h._latest_obs = obs
    h._test_tick()

    assert maze.get_wall_state(3, 2, Direction.NORTH) == WallState.UNKNOWN
    assert (3, 2, Direction.NORTH) not in scan.exits()
    assert nav.last_scan_decision.outcome == ScanOutcome.REOBSERVE
    assert h.stage == "SCANNING"


def test_replay_b4_boundary_wall_blind_then_echo_after_probe_ends_wall(make, monkeypatch):
    """Replay B4 boundary wall deadband case:
    Robot at cell (0,2) facing South perimeter wall.
    Firmware post-turn back-off pulled nose from deadband back ~40 mm, reporting ticks_traveled = 40.
    Nose sits at 55 mm, valid echo 55 mm (<= 120 mm).
    Edge (0,2,S) resolves to WALL, NOT exit.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 2))
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 2, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    h._last_turn_backoff_mm = 40.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("echo", 55.0))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 55.0)

    obs2 = CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 55.0), heading=Direction.SOUTH)
    h._latest_obs = obs2
    h._test_tick()

    # Edge (0,2,SOUTH) resolved to WALL!
    assert maze.get_wall_state(0, 2, Direction.SOUTH) == WallState.WALL
    assert scan.exits() == []


def test_replay_batch5_a1_31mm_travel_delta_accepted_within_margin(make, monkeypatch):
    """Replay Batch 5 A1 (seed 491748):
    Commanded FWD(1). pre = 419.0 mm, post = 23.0 mm -> travelled 396 mm (31 mm delta from 365 mm).
    With travel_check_margin_mm = 60.0, the travel verdict must be CONSISTENT k=1.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(2, 0, Direction.WEST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    pre = [419.0] * 3
    post = [23.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)

    assert h.travel_params.margin_mm == 60.0
    verified = h._verify_after_fwd(nav, pre, 1)
    assert verified is True
    assert h.travel_unverified == 0
    assert h.travel_corrections == 0


def test_replay_batch5_a2_9mm_post_turn_deadzone_backoff_and_wall(make, monkeypatch):
    """Replay Batch 5 A2 (seed 789221):
    Robot turns facing south perimeter wall. After firmware back-off creep (~40 mm),
    nose sits at valid range (~46 mm). Front reads valid echo 46 mm.
    Brain marks wall, does not trigger deadband blanking.
    """
    maze = MazeMap(5, 5, known_border=False)
    scan = ScanExplorer(maze, (1, 2))
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 2, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("echo", 46.0))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: 46.0)

    obs = CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 46.0), heading=Direction.SOUTH)

    h._latest_obs = obs
    h._test_tick()
    h._latest_obs = obs
    h._test_tick()

    assert maze.get_wall_state(1, 2, Direction.SOUTH) == WallState.WALL
    assert h._blanking_reobserve_count == 0
    assert h.stage == "SCANNING"


def test_replay_batch5_a3_open_edge_stall_reverts_pose_without_advancing(make, monkeypatch):
    """Replay Batch 5 A3 (seed 848368):
    Robot at (4,5) West commanded FWD(1). Edge was previously mapped OPEN.
    Chassis scrapes sidewall and stalls after 163 mm: pre=499 mm, post=336 mm (k=0 mismatch).
    Brain must revert pose to start (4,5) instead of blindly advancing to (4,4).
    """
    maze = MazeMap(6, 6, known_border=False)
    maze.set_wall(4, 5, Direction.WEST, WallState.OPEN, confidence=1.0)
    scan = ScanExplorer(maze, (4, 5))
    nav = Navigator(maze, NavMode.SCAN, Pose(4, 4, Direction.WEST), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    pre = [499.0] * 3
    post = [336.0] * 3
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: post)
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)

    verified = h._verify_after_fwd(nav, pre, 1)
    assert verified is True
    # Pose reverted to source cell (4,5) facing West
    assert (nav.pose.r, nav.pose.c, nav.pose.heading) == (4, 5, Direction.WEST)
    assert h.travel_corrections == 1


def test_turn_backoff_failed_or_zero_reports_leaves_edge_unknown(make, monkeypatch):
    """Review requirement (a): when turn back-off fails/aborts/reports 0 -> edge stays UNKNOWN/UNRESOLVED, never OPEN."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 2))
    nav = Navigator(maze, NavMode.SCAN, Pose(3, 2, Direction.NORTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    # Firmware reports NO back-off displacement on the turn (0 ticks)
    h._last_turn_backoff_mm = 0.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: None)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])

    obs = CellObservation(
        {"F": None, "L": False, "R": True},
        front_state=("blind", None),
        side_echo=(True, True),
        heading=Direction.NORTH,
    )

    h._latest_obs = obs
    h._test_tick()

    # Edge MUST remain UNKNOWN, never OPEN!
    assert maze.get_wall_state(3, 2, Direction.NORTH) == WallState.UNKNOWN
    assert scan.exits() == []


def test_b4_deadzone_wall_without_firmware_backoff_report_never_open(make, monkeypatch):
    """Review requirement (b): B4 dead-zone wall with no firmware back-off report -> never OPEN."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 2))
    nav = Navigator(maze, NavMode.SCAN, Pose(0, 2, Direction.SOUTH), scan=scan, use_absolute_heading=True)
    h = make().brain
    h.navigator = nav
    h.stage = "SCANNING"
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True

    # Firmware reports NO back-off on the turn (ticks_traveled = 0)
    h._last_turn_backoff_mm = 0.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)

    # Two blind looks at boundary
    obs_blind = CellObservation({"F": None, "L": False, "R": False}, front_state=("blind", None), heading=Direction.SOUTH)

    scan.observe(Pose(0, 2, Direction.SOUTH), obs_blind)
    scan.observe(Pose(0, 2, Direction.SOUTH), obs_blind)

    # Edge MUST remain UNKNOWN, never OPEN!
    assert maze.get_wall_state(0, 2, Direction.SOUTH) == WallState.UNKNOWN
    assert scan.exits() == []


# ---------------------------------------------------------------------------------------------------------------------
# Batch 6 RCA (P2/P3): bounded k=0 stalls and unverified far-echo runs in SCAN
# ---------------------------------------------------------------------------------------------------------------------
def _scan_nav(h, maze, root, pose):
    scan = ScanExplorer(maze, root)
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)
    h.navigator = nav
    h.stage = "SCANNING"
    return scan, nav


def test_replay_batch6_a1_repeated_trusted_k0_stall_on_open_edge_is_bounded(make, monkeypatch):
    """Batch 6 A1: (3,1) facing W, edge believed OPEN, front reads 360/361 (nose in the wall of the next cell): the
    brain re-issued FWD_CELL 100x until the deadline. After scan_k0_stall_limit (2) stalls the edge is blocked: pose
    reverted, edge UNKNOWN (never WALL), not a frontier, never re-promoted, and the scan ends INCOMPLETE with the reason."""
    maze = MazeMap(4, 4, known_border=False)
    start = Pose(3, 1, Direction.WEST)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (3, 1), start)
    maze.set_wall(3, 1, Direction.WEST, WallState.OPEN, confidence=1.0)
    # the root cell's other three edges are walls: once the west edge is blocked nothing else is a frontier
    for d in (Direction.NORTH, Direction.EAST, Direction.SOUTH):
        maze.set_wall(3, 1, d, WallState.WALL, confidence=1.0)
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [361.0] * 3)

    for n in (1, 2):
        nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
        assert nav.pose == Pose(3, 0, Direction.WEST)
        assert h._verify_after_fwd(nav, [360.0] * 3, 1) is True
        assert nav.pose == start, "k=0 trusted stall must revert the belief"
        assert maze.get_wall_state(3, 1, Direction.WEST) != WallState.WALL, "never invent a wall from a stall on an OPEN edge"
        assert scan.is_blocked(3, 1, Direction.WEST) == (n == 2)

    assert maze.get_wall_state(3, 1, Direction.WEST) == WallState.UNKNOWN
    # more looks must not re-promote the blocked edge
    for _ in range(3):
        scan.observe(start, CellObservation({"F": False, "L": True, "R": True}, front_state=("echo", 404.0)))
    assert maze.get_wall_state(3, 1, Direction.WEST) == WallState.UNKNOWN
    decision = scan.decide(start)
    assert decision.outcome == ScanOutcome.INCOMPLETE and "blocked" in decision.reason and "(3,1)" in decision.reason
    assert not scan.complete


def test_trusted_k0_stall_on_unknown_edge_still_records_wall_and_is_not_counted(make, monkeypatch):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 2), Pose(2, 2, Direction.EAST))
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [43.0] * 3)
    assert h._verify_after_fwd(nav, [80.0] * 3, 1) is True
    assert maze.get_wall_state(2, 2, Direction.EAST) == WallState.WALL
    assert not h._scan_k0_stalls and not scan.is_blocked(2, 2, Direction.EAST)


def test_consistent_traversal_clears_the_stall_count(make, monkeypatch):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (1, 1), Pose(1, 1, Direction.EAST))
    maze.set_wall(1, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [361.0] * 3)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    h._verify_after_fwd(nav, [360.0] * 3, 1)
    assert h._scan_k0_stalls == {(1, 1, int(Direction.EAST)): 1}
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)                      # a later, verified one-cell move
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [45.0] * 3)
    assert h._verify_after_fwd(nav, [410.0] * 3, 1) is True
    assert h._scan_k0_stalls == {}


def test_replay_batch6_a0_far_echo_k0_completed_fwds_are_accepted_not_faulted(make, monkeypatch):
    """Batch 6 A0: pre=728 post=725 (travelled 3 mm) beyond the 515 mm trusted bound. R5 (design decision,
    2026-11-20 replay RCA) RETIRED the P2 fault: in a long open corridor the far echo is a side-wall graze inside
    the beam cone (a wall 100 mm lateral enters the 15 deg cone at ~760 mm) that does not shorten with travel, so
    the ruler reads k=0 for moves that really happened (replay A3: truth moved 373 mm; the fault killed two legit
    one-cell moves). A COMPLETED FWD with far-echo k=0 is TRAVEL_UNVERIFIED-but-accepted: the pose stands,
    sigma_fa grows, the run is still counted, and a verified traversal resets it. POSITIVE stall evidence
    (near-range k=0, firmware TIMEOUT) keeps its own fault paths."""
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [725.0] * 3)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    sigma_before = h._fa.sigma_mm
    assert h._verify_after_fwd(nav, [728.0] * 3, 1) is True
    assert h._scan_far_k0_run == 1 and nav.status != NavStatus.SCAN_INCOMPLETE
    assert nav.pose_provisional is True and nav.pose_certain is False
    assert maze.get_wall_state(2, 1, Direction.SOUTH) != WallState.WALL
    assert h._fa.sigma_mm > sigma_before, "unverified travel grows the dead-reckoned sigma"

    # R5: the SECOND consecutive far-echo k=0 is accepted too (the old P2 fault killed replay A3's legit move)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert h._verify_after_fwd(nav, [728.0] * 3, 1) is True
    assert h._scan_far_k0_run == 2 and not nav.done
    assert nav.status != NavStatus.SCAN_INCOMPLETE


def test_far_echo_k0_run_resets_after_a_verified_move(make, monkeypatch):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [725.0] * 3)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    h._verify_after_fwd(nav, [728.0] * 3, 1)
    assert h._scan_far_k0_run == 1
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [45.0] * 3)
    assert h._verify_after_fwd(nav, [410.0] * 3, 1) is True
    assert h._scan_far_k0_run == 0


def test_r26_495787_far_echo_k0_in_window_sets_provisional_and_two_hypothesis_marker(make, monkeypatch):
    """R26 495787 numbers: pre=791, post=724, travel=67 mm (< 0.5*pitch). Post <= 760 mm is inside reliable window
    and > 120 mm.
    Rule: do NOT revert and do NOT hold. Keep advanced pose, set provisional, and record two-hypothesis marker.
    A later Markov recovery initialises prior with BOTH cells at equal weight (d=0 for both).
    Clear the marker when front anchor or resolution happens."""
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [724.0] * 3)

    # Navigator commits FWD_CELL 1 -> advances belief to (1, 1, SOUTH)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(1, 1, Direction.SOUTH)

    # Verification with pre=791.0 mm, post=724.0 mm:
    unverified_before = nav.unverified_fwd
    assert h._verify_after_fwd(nav, [791.0] * 3, 1) is True

    # Advanced pose stands:
    assert nav.pose == Pose(1, 1, Direction.SOUTH)
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert nav.unverified_fwd == unverified_before + 1
    assert nav.two_hypothesis_marker == {(2, 1), (1, 1)}

    # A later Markov recovery initializes prior with BOTH cells at equal weight (d=0 for both):
    from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
    localizer = MarkovGridLocalizer(4, 4)
    localizer.initialize_prior(believed_pose=nav.pose, hypothesis_cells=nav.two_hypothesis_marker)
    h_south = int(Direction.SOUTH)
    p_start = localizer.P[2, 1, h_south]
    p_adv = localizer.P[1, 1, h_south]
    assert math.isclose(p_start, p_adv, rel_tol=1e-6)
    assert p_start == max(localizer.P[r, c, h] for r in range(4) for c in range(4) for h in range(4))

    # Clear marker when front anchor happens:
    nav.mark_anchor()
    assert nav.two_hypothesis_marker is None
    assert nav.pose_certain is True


def test_far_echo_k0_truly_unverifiable_advances_pose_r26_restored(make, monkeypatch):
    """When both pre and post > 760 mm (truly unverifiable corridor graze, e.g. r27b 262039: 1118 mm -> 1105 mm):
    R26 behavior restored: pose stands (advances), NO pose_provisional (pose_certain stays True),
    no two-hypothesis marker, and unverified_fwd is incremented."""
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [1105.0] * 3)

    # Navigator commits FWD_CELL 1 -> advances belief to (1, 1, SOUTH)
    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    advanced_pose = nav.pose
    assert advanced_pose == Pose(1, 1, Direction.SOUTH)

    unverified_before = nav.unverified_fwd
    far_run_before = h._scan_far_k0_run
    assert h._verify_after_fwd(nav, [1118.0] * 3, 1) is True

    # Pose stands at advanced pose:
    assert nav.pose == advanced_pose
    assert nav.pose_provisional is False
    assert nav.pose_certain is True
    assert nav.two_hypothesis_marker is None
    assert nav.unverified_fwd == unverified_before + 1
    assert h._scan_far_k0_run == far_run_before + 1


def test_close_front_uncertain_reobserve_livelock_parks_unresolved_within_n_ticks():
    """Fix 2: Repeated close-front uncertain looks (e.g. echo < 60 mm with provisional / clamped recentre)
    terminate within N ticks (max_total_looks bound), parking the edge UNRESOLVED in
    _unresolved_non_frontier, never marking it OPEN or WALL."""
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(2, 2, known_border=False)
    pose = Pose(0, 0, Direction.NORTH)
    scan = ScanExplorer(maze, (0, 0), max_front_looks=4, max_uncertain_front_looks=3, max_total_looks=6)

    # Pre-map surrounding edges so only NORTH is a frontier
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.SOUTH, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.WEST, WallState.WALL, 1.0)

    # Observation simulating close front echo (<60mm) under provisional/clamped-recentre pose
    obs = CellObservation({"F": True}, front_state=("echo", 50.0))
    scan.pose_provisional = True

    ticks = 0
    decision = None
    for _ in range(20):
        ticks += 1
        scan.observe(pose, obs, pose_certain=True)
        decision = scan.decide(pose, pose_certain=True)
        if decision.outcome != ScanOutcome.REOBSERVE:
            break

    # Must terminate within N ticks (at max_total_looks = 6 ticks):
    assert ticks == 6
    assert decision is not None
    assert decision.outcome == ScanOutcome.COMPLETE
    assert scan.partial_complete
    assert "unresolved edge" in decision.reason

    # The edge must be parked in _unresolved_non_frontier:
    assert _edge(0, 0, Direction.NORTH) in scan._unresolved_non_frontier

    # The edge in the map must remain UNKNOWN - NEVER promoted to OPEN or WALL:
    assert maze.get_wall_state(0, 0, Direction.NORTH) == WallState.UNKNOWN


def test_blocked_edge_unit_rules():
    maze = MazeMap(3, 3, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    scan.record_traversal(1, 1, Direction.EAST)
    scan.block_edge(1, 1, Direction.EAST, "stalled")
    assert scan.is_blocked(1, 1, Direction.EAST) and scan.is_blocked(1, 2, Direction.WEST)   # one undirected edge
    assert maze.get_wall_state(1, 1, Direction.EAST) == WallState.UNKNOWN
    assert Direction.EAST not in scan._frontiers({(1, 1)}).get((1, 1), [])
    scan.reset_retries()                                                                       # explicit Resume: fresh chance
    assert not scan.is_blocked(1, 1, Direction.EAST)


# ---------------------------------------------------------------------------------------------------------------------
# Batch 6 RCA (P5): pre-FWD contradiction guard and the CELL_OBS / primitive-done race
# ---------------------------------------------------------------------------------------------------------------------
def test_pre_fwd_wall_range_on_a_mapped_open_edge_refuses_the_move_and_demotes_the_edge(make):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    scan._evidence[(1, 1, Direction.NORTH)] = _EdgeEvidence(False, 2, False)       # the edge (2,1,S) as the explorer stores it

    assert h._scan_fwd_contradicts_map(nav, [47.0, 47.0, 48.0]) is True
    assert maze.get_wall_state(2, 1, Direction.SOUTH) == WallState.UNKNOWN          # demoted, NOT a wall
    assert (1, 1, Direction.NORTH) not in scan._evidence                              # evidence dropped: two fresh looks needed


def test_pre_fwd_guard_leaves_legitimate_moves_alone(make):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    assert h._scan_fwd_contradicts_map(nav, [410.0, 411.0, 412.0]) is False          # next cell's wall: normal
    assert h._scan_fwd_contradicts_map(nav, [728.0, 728.0, 728.0]) is False          # far echo: not this guard's business
    assert h._scan_fwd_contradicts_map(nav, [47.0, 300.0, 47.0]) is False           # unstable: no statement
    assert h._scan_fwd_contradicts_map(nav, []) is False                              # silent telemetry: no statement
    assert maze.get_wall_state(2, 1, Direction.SOUTH) == WallState.OPEN
    maze.set_wall(2, 1, Direction.SOUTH, WallState.UNKNOWN, confidence=0.0)
    assert h._scan_fwd_contradicts_map(nav, [47.0, 47.0, 47.0]) is False             # edge not believed open: nothing to contradict


def test_cell_obs_waits_for_the_in_flight_primitive_to_be_stamped_done(make):
    """The firmware's CELL_OBS can be handled before the worker thread stamped _last_done_t; `since` was then the
    previous primitive's end. The handler must wait (bounded) until the primitive returned."""
    import threading
    import time
    from echomaze_interfaces.msg import CellObs
    h = make()
    brain = h.brain
    brain._motion_active = True
    old_done = brain._last_done_t

    def finish():
        time.sleep(0.15)
        brain._last_done_t = time.monotonic()
        brain._motion_active = False

    t0 = time.monotonic()
    threading.Thread(target=finish, daemon=True).start()
    msg = CellObs()
    msg.walls = 0
    brain._on_cell_obs(msg)
    assert time.monotonic() - t0 >= 0.14, "CELL_OBS was processed while the primitive was still in flight"
    assert brain._last_done_t > old_done
    assert brain._wait_motion_settled(0.0) is True


def test_wait_motion_settled_is_bounded_when_the_primitive_never_returns(make):
    import time
    brain = make().brain
    brain._motion_active = True
    t0 = time.monotonic()
    assert brain._wait_motion_settled(0.05) is False
    assert time.monotonic() - t0 < 0.5


# ---------------------------------------------------------------------------------------------------------------------
# Batch 7 RCA (design decisions Q1-Q7): probe closure for interior edges, hard blind-look bound, INCOMPLETE on
# unresolved edges, pose-ambiguous front band, brain-requested re-centre, close-then-invalid, far-echo guard.
# NOT RUN by the builder (EchoMaze convention): the tester runs them; commands are in RCA-batch7-IMPLEMENTATION-AND-TESTER-COMMANDS.md.
# ---------------------------------------------------------------------------------------------------------------------
def _walled_maze(h=4, w=4, keep=None):
    """A maze whose every edge is a WALL except the ``keep`` edges ((r, c, Direction)), which stay UNKNOWN."""
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(h, w, known_border=False)
    keep_edges = {_edge(r, c, d) for (r, c, d) in (keep or [])}
    for r in range(h):
        for c in range(w):
            for d in Direction:
                if _edge(r, c, d) not in keep_edges:
                    maze.set_wall(r, c, d, WallState.WALL, confidence=1.0)
    return maze


def _blind_obs(heading, left=True, right=True, sides=(True, True)):
    return CellObservation({"F": None, "L": left, "R": right}, front_state=("blind", None), side_echo=sides, heading=heading)


def test_replay_batch7_a0_interior_no_echo_after_backoff_stays_unknown():
    """A0 (seed 944486): robot (1,1) facing N, column open to the exit, back-off fired (40 mm), front legitimately no echo.
    A back-off does not turn a missing echo into free-space evidence. The edge stays UNKNOWN
    and the bounded survey eventually reports partial completion."""
    maze = _walled_maze(keep=[(1, 1, Direction.NORTH)])
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    scan.record_probe(1, 1, Direction.NORTH, displaced_mm=40.0)
    obs = _blind_obs(Direction.NORTH)
    scan.observe(pose, obs)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN          # one blind look is not enough
    assert scan.decide(pose).outcome == ScanOutcome.REOBSERVE
    decision = None
    for _ in range(3):
        scan.observe(pose, obs)
        decision = scan.decide(pose)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN
    assert decision is not None and decision.outcome == ScanOutcome.COMPLETE
    assert scan.partial_complete


def test_replay_batch7_a1_interior_no_echo_after_backoff_stays_unknown():
    """A1 (seed 559606): robot (1,2) facing E, exit (1,3,E), L=71 R=484."""
    maze = _walled_maze(keep=[(1, 2, Direction.EAST)])
    scan = ScanExplorer(maze, (1, 2))
    pose = Pose(1, 2, Direction.EAST)
    scan.record_probe(1, 2, Direction.EAST, displaced_mm=36.4)
    obs = CellObservation({"F": None, "L": True, "R": False}, front_state=("blind", None),
                          side_states=(("echo", 71.0), ("echo", 484.0)), side_echo=(True, True), heading=Direction.EAST)
    scan.observe(pose, obs)
    assert scan.decide(pose).outcome == ScanOutcome.REOBSERVE
    decision = None
    for _ in range(3):
        scan.observe(pose, obs)
        decision = scan.decide(pose)
    assert maze.get_wall_state(1, 2, Direction.EAST) == WallState.UNKNOWN
    assert decision is not None and decision.outcome == ScanOutcome.COMPLETE
    assert scan.partial_complete


def test_blind_looks_without_probe_credit_are_bounded_unknown_partial_complete():
    """No back-off credit: border blind never becomes OPEN; after max_blind_looks (3) REOBSERVEs the edge is parked UNRESOLVED and,
    with nothing else to scan, the bounded survey completes explicitly as partial, never fabricating a state."""
    maze = _walled_maze(keep=[(3, 1, Direction.NORTH)])
    scan = ScanExplorer(maze, (3, 1))
    pose = Pose(3, 1, Direction.NORTH)
    obs = _blind_obs(Direction.NORTH)
    reobserves = 0
    decision = None
    for _ in range(8):
        scan.observe(pose, obs)
        decision = scan.decide(pose)
        if decision.outcome != ScanOutcome.REOBSERVE:
            break
        reobserves += 1
    assert reobserves == 3                                                           # bounded, not 150
    assert decision.outcome == ScanOutcome.COMPLETE
    assert "unresolved" in decision.reason
    assert maze.get_wall_state(3, 1, Direction.NORTH) == WallState.UNKNOWN
    assert (3, 1, Direction.NORTH) in scan._unresolved_non_frontier
    assert scan.complete and scan.partial_complete


def test_unresolved_edge_does_not_stop_the_scan_from_visiting_other_frontiers():
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (3, 1))
    pose = Pose(3, 1, Direction.NORTH)
    obs = _blind_obs(Direction.NORTH)
    for _ in range(5):
        scan.observe(pose, obs)
    decision = scan.decide(pose)
    assert decision.outcome == ScanOutcome.MOVE                                      # parked (3,1,N); other edges still unknown
    assert (3, 1, Direction.NORTH) in scan._unresolved_non_frontier


def test_unresolved_edge_cleared_by_later_wall_or_traversal_evidence():
    maze = _walled_maze(1, 1, keep=[(0, 0, Direction.NORTH)])
    scan = ScanExplorer(maze, (0, 0))
    scan.mark_unresolved(0, 0, Direction.NORTH, "test")
    assert scan.decide(Pose(0, 0, Direction.NORTH)).outcome == ScanOutcome.COMPLETE
    assert scan.partial_complete
    scan.record_wall(0, 0, Direction.NORTH)
    assert not scan._open_unresolved()
    assert scan.decide(Pose(0, 0, Direction.NORTH)).outcome == ScanOutcome.COMPLETE


def test_b4_interior_deadzone_wall_with_credit_never_becomes_open():
    """The B4 twin on an interior edge: a nose in the dead zone that backed off sees the wall (55 mm echo) -> WALL."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    scan.record_probe(1, 1, Direction.NORTH, displaced_mm=40.0)
    wall_obs = CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 55.0), side_echo=(True, True),
                               heading=Direction.NORTH)
    scan.observe(pose, wall_obs)
    scan.observe(pose, wall_obs)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL


def test_b4_interior_blind_then_valid_echo_resets_the_blind_chain_and_ends_wall():
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    scan.record_probe(1, 1, Direction.NORTH, displaced_mm=40.0)
    scan.observe(pose, _blind_obs(Direction.NORTH))
    wall_obs = CellObservation({"F": True, "L": False, "R": False}, front_state=("echo", 55.0), side_echo=(True, True),
                               heading=Direction.NORTH)
    scan.observe(pose, wall_obs)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN          # blind + 1 wall look: not OPEN
    scan.observe(pose, _blind_obs(Direction.NORTH))                                  # chain was reset: this is blind #1 again
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN
    scan.observe(pose, wall_obs)
    scan.observe(pose, wall_obs)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL


def test_interior_blind_with_credit_needs_valid_sides_and_a_real_no_echo():
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    scan.record_probe(1, 1, Direction.NORTH, displaced_mm=40.0)
    for _ in range(3):
        scan.observe(pose, _blind_obs(Direction.NORTH, sides=(False, False)))      # both side sonars silent: no corroboration
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN
    scan2 = ScanExplorer(MazeMap(4, 4, known_border=False), (1, 1))
    scan2.record_probe(1, 1, Direction.NORTH, displaced_mm=40.0)
    deadzone = CellObservation({"F": None, "L": False, "R": True}, front_state=("echo", 15.0), side_echo=(True, True), heading=Direction.NORTH)
    for _ in range(3):
        scan2.observe(pose, deadzone)                                                # <= 20 mm AFTER the reverse: it did not move
    assert scan2.map.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN


def test_probe_credit_survives_the_first_look_and_dies_with_the_pose():
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    scan.record_probe(1, 1, Direction.NORTH, displaced_mm=40.0)
    scan.observe(pose, _blind_obs(Direction.NORTH))
    assert scan.probe_credit_mm(1, 1, Direction.NORTH) == 40.0                      # not consumed by look #1
    scan.observe(Pose(1, 1, Direction.EAST), _blind_obs(Direction.EAST))
    assert scan.probe_credit_mm(1, 1, Direction.NORTH) == 0.0                       # heading changed: credit gone


def test_replay_batch7_a0_brain_loop_bounds_no_echo_and_keeps_unknown(make, monkeypatch):
    """The brain loop bounds repeated no-echo looks and completes partially with UNKNOWN intact."""
    # (2, 1)'s north edge is unreachable while (1, 1)N remains UNKNOWN, so the bounded
    # survey completes partially once the first edge exhausts its look budget.
    maze = _walled_maze(keep=[(1, 1, Direction.NORTH), (2, 1, Direction.NORTH)])
    h = make().brain
    scan, nav = _scan_nav(h, maze, (1, 1), Pose(1, 1, Direction.NORTH))
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    h._last_turn_backoff_mm = 40.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: None)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])
    obs = _blind_obs(Direction.NORTH)
    outcomes = []
    for _ in range(4):
        h._latest_obs = obs
        h._test_tick()
        outcomes.append(nav.last_scan_decision.outcome)
        if nav.last_scan_decision.outcome != ScanOutcome.REOBSERVE:
            break
    assert outcomes == [ScanOutcome.REOBSERVE] * 3 + [ScanOutcome.COMPLETE]
    assert scan.partial_complete
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN


def test_brain_loop_without_credit_completes_partial_after_a_bounded_number_of_ticks(make, monkeypatch):
    maze = _walled_maze(keep=[(3, 1, Direction.NORTH)])
    h = make().brain
    scan, nav = _scan_nav(h, maze, (3, 1), Pose(3, 1, Direction.NORTH))
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    h._last_turn_backoff_mm = 0.0
    h._fa.sigma_mm = 95.0  # outside FIX 4D (< 90 mm): uncredited border blind stays unresolved
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: None)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])
    ticks = 0
    for _ in range(10):
        if h.stage != "SCANNING":
            break
        h._latest_obs = _blind_obs(Direction.NORTH)
        h._test_tick()
        ticks += 1
    assert ticks <= 5                                                                  # 4 blind looks, never 150
    assert h.stage == "SCAN_COMPLETE"
    assert scan.partial_complete
    assert "unresolved" in nav.fault_reason
    assert maze.get_wall_state(3, 1, Direction.NORTH) == WallState.UNKNOWN


def test_repeated_border_no_echo_never_promotes_a_wall_to_open(make, monkeypatch):
    """Regression for stress seed 604: even a certain pose plus valid sides cannot make
    repeated no-echo readings prove an opening; a specular border wall must stay UNKNOWN."""
    maze = _walled_maze(keep=[(3, 1, Direction.NORTH)])
    h = make().brain
    scan, nav = _scan_nav(h, maze, (3, 1), Pose(3, 1, Direction.NORTH))
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    h._last_turn_backoff_mm = 0.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: None)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])
    for _ in range(6):
        if h.stage != "SCANNING":
            break
        h._latest_obs = _blind_obs(Direction.NORTH)
        h._test_tick()
    assert h.stage == "SCAN_COMPLETE"
    assert scan.partial_complete
    assert maze.get_wall_state(3, 1, Direction.NORTH) == WallState.UNKNOWN
    assert not any(e.get("evidence", {}).get("decided_by") == "rule:border_exit_certain_pose" for e in h._decision_log)


def test_two_border_no_echo_candidates_stay_unknown_and_complete_partial(make, monkeypatch):
    """Multiple blind border candidates remain UNKNOWN and terminate as an explicit partial survey."""
    maze = _walled_maze(keep=[(3, 3, Direction.NORTH), (3, 3, Direction.EAST)])
    h = make().brain
    scan, nav = _scan_nav(h, maze, (3, 3), Pose(3, 3, Direction.NORTH))
    monkeypatch.setattr(h, "_test_tick", h._navigation_tick, raising=False)
    monkeypatch.setattr(h, "_navigation_tick", lambda: time.sleep(0.02))
    h._running = True
    h._last_turn_backoff_mm = 0.0
    monkeypatch.setattr(h, "_execute_primitive_action", lambda *a, **k: True)
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: (True, "", 0))
    monkeypatch.setattr(h, "_wait_fresh_obs", lambda *a, **k: True)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    monkeypatch.setattr(h, "_recent_front_state", lambda **k: ("blind", None))
    monkeypatch.setattr(h, "_recent_front_mm", lambda **k: None)
    monkeypatch.setattr(h, "_recent_side_mm", lambda *a, **k: None)
    monkeypatch.setattr(h, "_pre_fwd_samples", lambda: [])
    ticks = 0
    for _ in range(10):
        if h.stage != "SCANNING":
            break
        h._latest_obs = _blind_obs(nav.pose.heading, left=None, right=None)
        h._test_tick()
        ticks += 1
    assert ticks <= 8
    assert h.stage == "SCAN_COMPLETE"
    assert scan.partial_complete
    assert maze.get_wall_state(3, 3, Direction.NORTH) == WallState.UNKNOWN
    assert maze.get_wall_state(3, 3, Direction.EAST) == WallState.UNKNOWN
    assert (3, 3, Direction.EAST) in scan._unresolved_non_frontier
    assert not any(e.get("evidence", {}).get("decided_by") == "rule:border_exit_certain_pose" for e in h._decision_log)


def test_interior_blind_looks_without_probe_credit_remain_unknown():
    """Regression for stress seed 107: repeated dropout/no-echo must not erase a real interior wall."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    obs = _blind_obs(Direction.NORTH)

    # First blind look: edge remains UNKNOWN, requests REOBSERVE
    scan.observe(pose, obs, pose_certain=True)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN
    dec1 = scan.decide(pose, pose_certain=True)
    assert dec1.outcome == ScanOutcome.REOBSERVE

    # Repeated blind looks still carry no occupancy evidence.
    for _ in range(3):
        scan.observe(pose, obs, pose_certain=True)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN

    # If pose_certain is False, interior blind looks must NOT resolve OPEN
    maze2 = MazeMap(4, 4, known_border=False)
    scan2 = ScanExplorer(maze2, (1, 1))
    for _ in range(3):
        scan2.observe(pose, obs, pose_certain=False)
    assert maze2.get_wall_state(1, 1, Direction.NORTH) == WallState.UNKNOWN


def _cell_obs_msg(walls=0):
    from echomaze_interfaces.msg import CellObs
    msg = CellObs()
    msg.walls = walls
    return msg


def _feed_front(h, readings):
    import time
    now = time.monotonic()
    h._last_done_t = now - 0.5
    h._motion_active = False
    with h._range_lock:
        h._front_samples = [(now - 0.05 * (len(readings) - i), v) for i, v in enumerate(readings)]


@pytest.mark.parametrize("reading, firmware_walls, expected", [
    (45.0, 0x02, True),          # adjacent wall at a centred pose
    (80.0, 0x02, True),
    (105.0, 0x02, True),         # band edge
    (239.0, 0x00, None),         # A2: neither wall nor open - the pose is off by +171 mm
    (287.0, 0x00, None),
    (150.0, 0x02, None),         # the firmware's wall bit does not rescue an ambiguous reading
    (349.0, 0x00, None),         # last ambiguous value: open_min = 45 + 365 - 60 = 350 is INCLUSIVE (>= 350 is open)
    (350.0, 0x00, False),
    (410.0, 0x00, False),        # the next wall: the edge is open
    (650.0, 0x00, False),
])
def test_cell_obs_front_classification_uses_the_pose_ambiguous_band(make, reading, firmware_walls, expected):
    h = make().brain
    # The band pitch follows the maze (metadata cell_pitch, "metadata is authoritative"). Since R6 the
    # no-metadata default is cell_pitch_m = 0.365 (the standard world), so the node already carries the
    # 105..350 band; the explicit pin stays as documentation of WHICH pitch these values assume.
    h.band_params = FrontBandParams(pitch_mm=365.0)
    _feed_front(h, [reading] * 5)
    h._on_cell_obs(_cell_obs_msg(firmware_walls))
    assert h._latest_obs.walls["F"] is expected


def test_cell_obs_unknown_front_bit_resolves_from_the_band_not_the_old_232_threshold(make):
    h = make().brain
    _feed_front(h, [239.0] * 5)
    h._on_cell_obs(_cell_obs_msg(0x10))
    assert h._latest_obs.walls["F"] is None                                          # 239 was "open" (232.5) in A2
    _feed_front(h, [60.0] * 5)
    h._on_cell_obs(_cell_obs_msg(0x10))
    assert h._latest_obs.walls["F"] is True


def test_scan_fwd_on_an_ambiguous_front_is_refused_and_recentres_boundedly(make, monkeypatch):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    h.recentre_max_offset_mm = 190.0  # Batch 7 A2 test numbers (239 mm -> +171 mm offset)
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True
    executed = []

    def fake_detail(prim, param, **kw):
        executed.append(prim)
        return True, "", 0

    monkeypatch.setattr(h, "_execute_primitive_detail", fake_detail)
    monkeypatch.setattr(h, "_wait_fresh_front_sample", lambda *a, **k: True)
    assert h._scan_fwd_contradicts_map(nav, [239.0, 240.0, 239.0]) is True           # A2 numbers
    assert h._scan_fwd_contradicts_map(nav, [239.0, 240.0, 239.0]) is True
    # R4 (design decision, 2026-11-20 replay RCA): the bound is THREE attempts per directed pose
    # (the replay's 2 undershooting attempts ended 16 mm short of the open band and faulted a recoverable pose).
    assert executed == [Primitive.RECENTRE, Primitive.RECENTRE]
    assert maze.get_wall_state(2, 1, Direction.SOUTH) == WallState.OPEN               # an ambiguous reading never demotes the edge
    assert h._scan_fwd_contradicts_map(nav, [239.0, 240.0, 239.0]) is True           # third attempt runs
    assert executed == [Primitive.RECENTRE] * 3
    # fourth attempt on the same directed pose: bounded, ends in a position-uncertain fault (no pose guess, no endless loop)
    assert h._scan_fwd_contradicts_map(nav, [239.0, 240.0, 239.0]) is True
    assert executed == [Primitive.RECENTRE] * 3
    assert nav.done and "re-centre failed" in nav.fault_reason


def test_recentre_beyond_the_offset_bound_is_provisional_not_a_motion(make, monkeypatch):
    """Review 11-22 (r20): beyond the clamp = never drive; the pose goes provisional (Markov path) and only the
    bounded per-pose attempt counter can still end the scan."""
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    monkeypatch.setattr(h, "_navigation_tick", lambda: None)
    h._running = True
    executed = []
    monkeypatch.setattr(h, "_execute_primitive_detail", lambda *a, **k: executed.append(a[0]) or (True, "", 0))
    h.recentre_max_offset_mm = 100.0                                                   # 239 mm implies +171 mm
    assert h._request_fore_aft_recentre(nav, 239.0) is False
    assert executed == []
    assert not nav.done
    assert nav.pose_provisional is True and nav.pose_certain is False
    for _ in range(h.recentre_max_attempts):
        assert h._request_fore_aft_recentre(nav, 239.0) is False
    assert executed == []
    assert not nav.done
    assert nav.pose_provisional is True


def test_scan_fwd_guard_keeps_the_batch6_behaviour_for_wall_and_open_readings(make):
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    maze.set_wall(2, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    assert h._scan_fwd_contradicts_map(nav, [410.0, 411.0, 412.0]) is False
    assert h._scan_fwd_contradicts_map(nav, [360.0, 360.0, 361.0]) is False
    assert h._scan_fwd_contradicts_map(nav, [47.0, 47.0, 48.0]) is True
    assert maze.get_wall_state(2, 1, Direction.SOUTH) == WallState.UNKNOWN


def test_front_verdict_close_then_invalid_is_too_close_not_pose_loss(make):
    """A3: the nose closed in 207,175,132,106,73,45 then went blind (15 mm / -2 = invalid) and the map says wall ahead."""
    import time
    from echomaze_brain.core.front_check import FrontVerdict
    h = make().brain
    maze = MazeMap(4, 4, known_border=False)
    scan, nav = _scan_nav(h, maze, (4 - 1, 3), Pose(3, 3, Direction.WEST))
    nav.expected_front_wall = lambda: True
    now = time.monotonic()
    with h._range_lock:
        h._front_samples = [(now - 1.0 + 0.1 * i, v) for i, v in enumerate([207.0, 175.0, 132.0, 106.0, 73.0, 45.0, None, None, None])]
    verdict, detail = h._front_verdict(nav, [None, None, None])
    assert verdict == FrontVerdict.TOO_CLOSE
    # a robot that never saw a close wall is still inconsistent (a lost pose reads far or random)
    with h._range_lock:
        h._front_samples = [(now - 0.3 + 0.1 * i, v) for i, v in enumerate([415.0, None, None])]
    verdict, detail = h._front_verdict(nav, [None, None, None])
    assert verdict == FrontVerdict.INCONSISTENT


def test_turn_sigma_grows_per_pivot_and_resets_on_anchor():
    from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty
    fa = ForeAftUncertainty()
    values = [fa.on_pivot() for _ in range(4)]
    assert values == sorted(values) and not (values[0] >= fa.reanchor_sigma_mm)
    assert fa.needs_reanchor   # R2: 4 un-anchored pivots -> measured per-visit p90 100+32 mm >= 55
    fa.on_front_anchor()
    assert not fa.needs_reanchor
    assert fa.on_fwd(anchored=False) > fa.anchored_sigma_mm
    assert fa.on_fwd(anchored=True) == fa.anchored_sigma_mm


def test_sigma_fa_matches_the_measured_per_visit_p90_and_reanchors_before_ambiguity():
    """R2: the RSS-of-sd model reached only 33-43 mm while replay robots had drifted 134-190 mm.
    The measured per-cell-visit p90 (RCA-batch7.md section 10: 1/2/3 turns -> 47/68/100 mm)
    IS the model: the re-anchor demand fires after 2 pivots in one visit, below the 60 mm
    ambiguity tolerance of the pose-ambiguous band."""
    from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty
    fa = ForeAftUncertainty()
    assert fa.on_pivot() == 47.0                    # measured p90, 1 pivot
    assert not fa.needs_reanchor                    # 47 < 55: one look-pivot is tolerated
    assert fa.on_pivot() == 68.0                    # measured p90, 2 pivots
    assert fa.needs_reanchor                        # 68 >= 55: re-anchor before the next fore-aft-sensitive decision
    assert fa.on_pivot() == 100.0                   # measured p90, 3 pivots
    assert fa.on_pivot() == 132.0                   # linear extrapolation beyond the table (100 + 32)
    fa.on_front_anchor()
    assert fa.sigma_mm == fa.anchored_sigma_mm and fa.pivots_since_anchor == 0
    assert fa.on_pivot() == 47.0                    # a fresh visit starts the table again


def test_sigma_lat_grows_with_pivots_and_resets_on_a_valid_side_echo():
    """R2 lateral half: the side sonars measure the lateral offset directly (sd 26 mm lateral is
    the LARGER scrub axis), so any valid side echo inside the corridor band re-anchors sigma_lat."""
    from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty
    fa = ForeAftUncertainty()
    fa.on_pivot(); fa.on_pivot()
    assert fa.sigma_lat_mm == 68.0 and fa.needs_reanchor_lat
    fa.on_side_echo(True)
    assert fa.sigma_lat_mm == fa.side_echo_sigma_mm and not fa.needs_reanchor_lat
    assert fa.needs_reanchor                       # the FORE-AFT axis is untouched by a side echo
    fa.on_side_echo(False)
    assert fa.sigma_lat_mm == fa.side_echo_sigma_mm  # an invalid/far echo neither resets nor grows


def test_partial_complete_preserves_every_unresolved_edge_as_unknown():
    """A bounded survey can finish with unresolved interior or border edges, but it must expose
    that it is partial and preserve UNKNOWN (including normalized SOUTH/WEST border edges)."""
    for (r, c, d) in [(1, 1, Direction.NORTH), (0, 2, Direction.SOUTH), (2, 0, Direction.WEST), (3, 1, Direction.NORTH), (1, 3, Direction.EAST)]:
        maze = _walled_maze(keep=[(r, c, d)])
        scan = ScanExplorer(maze, (r, c))
        scan.mark_unresolved(r, c, d, "test")                                        # must not raise for border edges
        decision = scan.decide(Pose(r, c, d))
        assert decision.outcome == ScanOutcome.COMPLETE, (r, c, d, decision)
        assert "unresolved" in (decision.reason or "")
        assert scan.complete and scan.partial_complete
        assert maze.get_wall_state(r, c, d) == WallState.UNKNOWN
    # Control: the same map with the edge RESOLVED (and nothing unresolved) is a legitimate COMPLETE.
    maze = _walled_maze(2, 1, keep=[(0, 0, Direction.NORTH)])
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN, confidence=1.0)
    assert ScanExplorer(maze, (0, 0)).decide(Pose(0, 0, Direction.NORTH)).outcome == ScanOutcome.COMPLETE


def _mid_cell_stop_case(make, monkeypatch, travelled_mm, *, block_ahead=False, band_none=False):
    """Run one ruler reconciliation against a known one-cell-ahead front band."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (0, 0))
    pose = Pose(1, 1, Direction.NORTH)
    # The source-to-next-cell edge is open unless this case explicitly blocks it.
    maze.set_wall(1, 1, Direction.NORTH, WallState.WALL if block_ahead else WallState.OPEN)
    # A known wall one cell ahead anchors the front-distance band (about 415 mm),
    # unless this case deliberately tests ruler-only reconciliation.
    if not band_none:
        maze.set_wall(2, 1, Direction.NORTH, WallState.WALL)
    h = make().brain
    h.maze_map = maze
    h.scan = scan
    h.cell_size = 0.365
    h._belief_pose = pose
    h.stage = 'SCANNING'
    h._fw_state = 'ARMED'
    h._heading_frame_valid = True
    h._scan_pose_needs_realign = False
    nav = Navigator(maze, NavMode.SCAN, pose, scan=scan, use_absolute_heading=True)
    h.navigator = nav
    action = PlannedAction(Primitive.FWD_CELL, 1)
    pre = 420.0
    post = pre - travelled_mm
    h._reconcile_scan_stop(nav, action, pre, post, None)
    return h, nav


def test_scan_stop_mid_cell_ruler_advances_when_post_distance_shows_next_cell(make, monkeypatch):
    h, nav = _mid_cell_stop_case(make, monkeypatch, 309.0)
    assert nav.pose == Pose(2, 1, Direction.NORTH)
    assert nav.pose_provisional is False
    assert h._scan_pose_needs_realign is False


def test_scan_stop_mid_cell_ruler_keeps_source_cell_for_short_travel(make, monkeypatch):
    h, nav = _mid_cell_stop_case(make, monkeypatch, 100.0)
    assert nav.pose == Pose(1, 1, Direction.NORTH)
    assert nav.pose_provisional is False
    assert h._scan_pose_needs_realign is False


def test_scan_stop_mid_cell_ruler_recovers_near_half_cell_boundary(make, monkeypatch):
    h, nav = _mid_cell_stop_case(make, monkeypatch, 182.5)
    assert nav.pose == Pose(1, 1, Direction.NORTH)
    assert nav.pose_provisional is True
    assert h._scan_pose_needs_realign is True


def test_scan_stop_mid_cell_ruler_does_not_advance_through_known_wall(make, monkeypatch):
    h, nav = _mid_cell_stop_case(make, monkeypatch, 309.0, block_ahead=True)
    assert nav.pose == Pose(1, 1, Direction.NORTH)
    assert nav.pose_provisional is True
    assert h._scan_pose_needs_realign is True


def test_scan_stop_ruler_without_known_front_band_advances_at_230mm(make, monkeypatch):
    h, nav = _mid_cell_stop_case(make, monkeypatch, 230.0, band_none=True)
    assert nav._front_wall_band(nav.pose, 365.0, 3) is None
    assert nav.pose == Pose(2, 1, Direction.NORTH)
    assert nav.pose_provisional is False
    assert h._scan_pose_needs_realign is False


def test_scan_stop_ruler_without_known_front_band_recovers_at_half_cell(make, monkeypatch):
    h, nav = _mid_cell_stop_case(make, monkeypatch, 182.0, band_none=True)
    assert nav._front_wall_band(nav.pose, 365.0, 3) is None
    assert nav.pose == Pose(1, 1, Direction.NORTH)
    assert nav.pose_provisional is True
    assert h._scan_pose_needs_realign is True


# ---------------------------------------------------------------------------------------------------------------------
# R29 Builder Tests: FIX A (completion gate), FIX B (no direct OPEN->WALL flip, traversed edge invariant),
# and FIX C (lateral verification on blind reanchor, broadened Addendum B post-turn close front).
# ---------------------------------------------------------------------------------------------------------------------

def test_r29_fix_b_no_direct_open_to_wall_flip():
    """FIX B: an edge that is OPEN with >= 2 certain looks must never go straight to WALL.
    A contradicting WALL look moves it to UNKNOWN (conf 0) and requires >= 2 fresh
    certain head-on looks from a verified pose before becoming WALL."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)

    # 2 certain looks confirm OPEN
    scan.observe(pose, CellObservation({"F": False}))
    scan.observe(pose, CellObservation({"F": False}))
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN

    # 1st contradicting WALL look -> moves to UNKNOWN (conf 0.0), not WALL
    scan.observe(pose, CellObservation({"F": True}))
    state, conf = maze.get_wall(1, 1, Direction.NORTH)
    assert state == WallState.UNKNOWN
    assert conf == 0.0

    # 2nd certain WALL look -> now confirmed WALL (2 fresh certain head-on looks)
    scan.observe(pose, CellObservation({"F": True}))
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL


def test_r29_fix_b_traversed_edge_cannot_become_wall_and_sets_pose_provisional():
    """FIX B: A traversed edge can never become WALL. Physical traversal is definitive evidence.
    If a wall look arrives on a traversed edge, log conflict and set pose provisional."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)

    scan.record_traversal(1, 1, Direction.NORTH)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN
    assert scan.pose_provisional is False

    # A contradicting wall look arrives
    scan.observe(pose, CellObservation({"F": True}))
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN
    assert scan.pose_provisional is True


def test_single_flank_flip_cannot_make_a_traversed_edge_question_the_pose():
    """A 2% side-class flip is weaker than the definitive evidence that the robot crossed the edge."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    scan.record_traversal(1, 1, Direction.NORTH)

    # Facing east, the left sonar looks north across the physically traversed edge.
    scan.observe(
        Pose(1, 1, Direction.EAST),
        CellObservation({"L": True}, side_mm=(100.0, None), side_echo=(True, False)),
    )

    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN
    assert scan.pose_provisional is False
    assert any("one flank WALL look" in entry for entry in scan.edge_log)


def test_r29_fix_a_551644_partitioned_maze_ends_incomplete_not_complete():
    """FIX A: In 551644, false wall looks sealed off the rest of the 4x4 maze.
    The sealing edge (3, 1, W) originally held OPEN evidence before flipping to WALL.
    Under refined FIX A, COMPLETE with unreachable cells is allowed ONLY when every
    sealing edge never held OPEN/DISPUTED and has >= 2 certain looks.
    Because (3, 1, W) held OPEN evidence, the scan must end INCOMPLETE."""
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (3, 1))

    # (3, 1, WEST) originally observed OPEN with 2 certain looks
    pose = Pose(3, 1, Direction.WEST)
    scan.observe(pose, CellObservation({"F": False}))
    scan.observe(pose, CellObservation({"F": False}))
    assert scan.map.get_wall_state(3, 1, Direction.WEST) == WallState.OPEN

    # Later, it receives contradicting wall looks and becomes WALL
    scan.observe(pose, CellObservation({"F": True}))
    scan.observe(pose, CellObservation({"F": True}))
    assert scan.map.get_wall_state(3, 1, Direction.WEST) == WallState.WALL

    # Other edges around (3, 1) are confirmed WALLs
    for d in (Direction.NORTH, Direction.SOUTH, Direction.EAST):
        scan.record_wall(3, 1, d)

    decision = scan.decide(pose)
    assert decision.outcome == ScanOutcome.INCOMPLETE
    assert "weak sealing edge(s)" in (decision.reason or "")
    assert "(3,1,WEST)" in decision.reason and "held OPEN evidence" in decision.reason
    assert scan.complete is False


def test_r29_fix_c_post_turn_close_front_uncertainty_and_blind_reanchor_lateral():
    """FIX C: Any head-on look within 2 looks after a TURN with post-turn front < 60 mm
    counts as uncertain. Navigator reanchor_blind_step must NOT clear pose_provisional from
    a 1D rear-echo match alone without lateral verification."""
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.EAST, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (3, 1))
    nav = Navigator(maze, NavMode.SCAN, Pose(3, 1, Direction.WEST), scan=scan, use_absolute_heading=True)

    # 4th TURN_180 with post-turn front 28.5 mm (551644 scenario)
    turn_action = PlannedAction(Primitive.TURN_180)
    nav.commit(turn_action, True, post_front_mm=28.5)
    assert nav.post_turn_close_front_looks == 2
    assert scan.post_turn_close_front_looks == 2

    # Subsequent head-on looks count as uncertain (Addendum B broadening)
    pose = Pose(3, 1, Direction.WEST)
    scan.observe(pose, CellObservation({"F": True}))
    ev = scan._evidence.get(_edge(3, 1, Direction.WEST))
    assert ev.certain_looks == 0

    # Blind reanchor without lateral verification leaves pose provisional
    nav.pose_provisional = True
    nav._blind_scan_source = Pose(1, 1, Direction.SOUTH)
    nav._blind_scan_probe = True
    obs_no_side = CellObservation({"F": True}, heading=Direction.NORTH, front_state=("echo", 43.0), side_mm=(None, None))
    nav._step_blind_scan(obs_no_side)
    assert nav.pose_provisional is True

    # Blind reanchor WITH lateral verification clears pose provisional
    nav.pose_provisional = True
    nav._blind_scan_source = Pose(1, 1, Direction.SOUTH)
    nav._blind_scan_probe = True
    obs_with_side = CellObservation({"F": True}, heading=Direction.NORTH, front_state=("echo", 43.0), side_mm=(100.0, 100.0))
    nav._step_blind_scan(obs_with_side)
    assert nav.pose_provisional is False


# =====================================================================================================================
# R30 A/B Testing Parameter Tests: One test per flag proving OFF restores R26 behavior
# =====================================================================================================================

def test_r30_flag_far_echo_k0_two_hypothesis_off_restores_r26(make, monkeypatch):
    """Flag 1: far_echo_k0_two_hypothesis=False restores R26 two-hypothesis behavior.
    In R27b with flag ON: in-window post echo > 120 mm with travel < 0.5 pitch sets pose_provisional=True,
    pose_certain=False, and records two_hypothesis_marker.
    With flag OFF: two_hypothesis_marker is None, MarkovGridLocalizer ignores hypothesis_cells,
    and ScanExplorer does not mark looks uncertain on the marker.
    R30b carve-out (applies to ALL profiles, flag or no flag): a withheld MISMATCH correction
    (travelled 67 of 365 mm, post in the reliable window, no anchor) still latches the
    provisional mechanism until re-anchor - the flag only removes the two-hypothesis marker,
    not the hardware-honest uncertainty."""
    from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(4, 4, known_border=False)
    h = make().brain
    h.far_echo_k0_two_hypothesis = False
    scan, nav = _scan_nav(h, maze, (2, 1), Pose(2, 1, Direction.SOUTH))
    nav.far_echo_k0_two_hypothesis = False
    scan.far_echo_k0_two_hypothesis = False
    monkeypatch.setattr(h, "_post_fwd_samples", lambda: [724.0] * 3)

    nav.commit(PlannedAction(Primitive.FWD_CELL, 1), True)
    assert nav.pose == Pose(1, 1, Direction.SOUTH)

    # Verification with pre=791.0 mm, post=724.0 mm:
    unverified_before = nav.unverified_fwd
    assert h._verify_after_fwd(nav, [791.0] * 3, 1) is True

    # R26 behavior restored (marker mechanism off) under the R30b honesty gate:
    assert nav.pose == Pose(1, 1, Direction.SOUTH)
    assert nav.pose_provisional is True      # R30b: withheld MISMATCH -> provisional until re-anchored
    assert nav.pose_certain is False
    assert nav.two_hypothesis_marker is None
    assert nav.unverified_fwd == unverified_before + 1

    # MarkovGridLocalizer with flag OFF ignores hypothesis_cells:
    localizer = MarkovGridLocalizer(4, 4, far_echo_k0_two_hypothesis=False)
    localizer.initialize_prior(believed_pose=nav.pose, hypothesis_cells={(2, 1), (1, 1)})
    h_south = int(Direction.SOUTH)
    p_start = localizer.P[2, 1, h_south]
    p_adv = localizer.P[1, 1, h_south]
    # (1, 1) is believed_pose (d=0), (2, 1) is d=1: p_start < p_adv
    assert p_start < p_adv

    # ScanExplorer with flag OFF does not make looks uncertain on two_hypothesis_marker
    # (re-anchor first so only the marker effect is under test):
    scan.pose_provisional = False
    scan.observe(nav.pose, CellObservation({"F": True}), two_hypothesis_marker=True)
    ev = scan._evidence.get(_edge(1, 1, Direction.SOUTH))
    assert ev.certain_looks == 1


def test_r30_flag_total_look_bound_off_restores_r26():
    """Flag 2: total_look_bound=False restores R26 behavior.
    In R28 with flag ON: total looks >= max_total_looks parks edge as UNRESOLVED and ends INCOMPLETE.
    With flag OFF: total_looks bound is disabled, decision continues to return REOBSERVE."""
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(2, 2, known_border=False)
    pose = Pose(0, 0, Direction.NORTH)
    scan = ScanExplorer(
        maze, (0, 0),
        max_front_looks=4,
        max_uncertain_front_looks=3,
        max_total_looks=6,
        total_look_bound=False,
    )

    # Pre-map surrounding edges so only NORTH is a candidate frontier
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.SOUTH, WallState.WALL, 1.0)
    maze.set_wall(0, 0, Direction.WEST, WallState.WALL, 1.0)

    # Observation simulating close front echo (<60mm) under provisional pose
    obs = CellObservation({"F": True}, front_state=("echo", 50.0))
    scan.pose_provisional = True

    for _ in range(6):
        scan.observe(pose, obs, pose_certain=True)
        decision = scan.decide(pose, pose_certain=True)
        assert decision.outcome == ScanOutcome.REOBSERVE

    # On the 7th tick (exceeding max_total_looks = 6):
    scan.observe(pose, obs, pose_certain=True)
    decision = scan.decide(pose, pose_certain=True)
    # With flag OFF, it does NOT park as UNRESOLVED; decide continues returning REOBSERVE:
    assert decision.outcome == ScanOutcome.REOBSERVE
    assert _edge(0, 0, Direction.NORTH) not in scan._unresolved_non_frontier


def test_r30_flag_completion_seal_gate_off_restores_r26():
    """Flag 3: completion_seal_gate=False restores R26 behavior.
    In R29 with flag ON: partitioned maze with reachable cells scanned ends INCOMPLETE
    if any sealing edge held OPEN evidence or lacks 2 certain looks.
    With flag OFF: seal gate is bypassed and scan returns COMPLETE once reachable frontiers are cleared."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (3, 1), completion_seal_gate=False)
    pose = Pose(3, 1, Direction.WEST)

    # (3, 1, WEST) originally observed OPEN with 2 certain looks
    scan.observe(pose, CellObservation({"F": False}))
    scan.observe(pose, CellObservation({"F": False}))
    assert scan.map.get_wall_state(3, 1, Direction.WEST) == WallState.OPEN

    # Contradicting wall looks flip it to WALL
    scan.observe(pose, CellObservation({"F": True}))
    scan.observe(pose, CellObservation({"F": True}))
    assert scan.map.get_wall_state(3, 1, Direction.WEST) == WallState.WALL

    # Other edges around (3, 1) are confirmed WALLs
    for d in (Direction.NORTH, Direction.SOUTH, Direction.EAST):
        scan.record_wall(3, 1, d)

    # With flag OFF, returns COMPLETE instead of INCOMPLETE:
    decision = scan.decide(pose)
    assert decision.outcome == ScanOutcome.COMPLETE
    assert scan.complete is True


def test_r30_flag_no_direct_open_to_wall_off_restores_r26():
    """Flag 4: no_direct_open_to_wall=False restores R26 behavior.
    In R29 with flag ON:
      - Traversed edge observed as WALL is protected (kept OPEN, pose marked provisional).
    With flag OFF:
      - Traversed edge is not protected: pose_provisional is not set, and wall looks flip it to WALL."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (1, 1), no_direct_open_to_wall=False)
    pose = Pose(1, 1, Direction.NORTH)

    scan.record_traversal(1, 1, Direction.NORTH)
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.OPEN
    assert scan.pose_provisional is False

    # 1st wall look arrives: pose_provisional is NOT set (traversed protection disabled)
    scan.observe(pose, CellObservation({"F": True}))
    assert scan.pose_provisional is False

    # 2nd wall look arrives: traversed edge flips to WALL (restoring R26 behavior)
    scan.observe(pose, CellObservation({"F": True}))
    assert maze.get_wall_state(1, 1, Direction.NORTH) == WallState.WALL
    assert scan.pose_provisional is False


def test_r30_flag_reanchor_lateral_verify_off_restores_r26():
    """Flag 5: reanchor_lateral_verify=False (plus post_turn_close_front) restores R26 behavior.
    In R29 with flag ON:
      - Post-turn front < 60 mm sets post_turn_close_front_looks=2 (uncertain looks).
      - Rear-echo blind reanchor requires lateral verification before clearing pose_provisional.
    With flag OFF:
      - Post-turn front < 60 mm does not set post_turn_close_front_looks.
      - Rear-echo blind reanchor clears pose_provisional immediately without lateral check."""
    from echomaze_brain.core.scan_explorer import _edge
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(1, 1, Direction.SOUTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 1, Direction.EAST, WallState.WALL, confidence=1.0)

    scan = ScanExplorer(maze, (3, 1), reanchor_lateral_verify=False)
    nav = Navigator(
        maze,
        NavMode.SCAN,
        Pose(3, 1, Direction.WEST),
        scan=scan,
        use_absolute_heading=True,
        reanchor_lateral_verify=False,
    )

    # 1. Post-turn close front: 4th TURN_180 with post-turn front 28.5 mm
    turn_action = PlannedAction(Primitive.TURN_180)
    nav.commit(turn_action, True, post_front_mm=28.5)
    assert nav.post_turn_close_front_looks == 0
    assert scan.post_turn_close_front_looks == 0

    # 2. Subsequent head-on look is CERTAIN (not uncertain)
    pose = Pose(3, 1, Direction.WEST)
    scan.observe(pose, CellObservation({"F": True}))
    ev = scan._evidence.get(_edge(3, 1, Direction.WEST))
    assert ev.certain_looks == 1

    # 3. Blind reanchor WITHOUT lateral verification clears pose_provisional in R26
    nav.pose_provisional = True
    nav._blind_scan_source = Pose(1, 1, Direction.SOUTH)
    nav._blind_scan_probe = True
    obs_no_side = CellObservation({"F": True}, heading=Direction.NORTH, front_state=("echo", 43.0), side_mm=(None, None))
    nav._step_blind_scan(obs_no_side)
    assert nav.pose_provisional is False


def test_r30_brain_profile_r26_env_switch(make, monkeypatch):
    """ECHOMAZE_BRAIN_PROFILE=r26 defaults all 5 flags to False."""
    monkeypatch.setenv("ECHOMAZE_BRAIN_PROFILE", "r26")
    h = make()
    assert h.brain.far_echo_k0_two_hypothesis is False
    assert h.brain.total_look_bound is False
    assert h.brain.completion_seal_gate is False
    assert h.brain.no_direct_open_to_wall is False
    assert h.brain.reanchor_lateral_verify is False
    assert h.brain.post_turn_close_front is False


def test_r30_brain_profile_current_env_switch(make, monkeypatch):
    """ECHOMAZE_BRAIN_PROFILE=current (or unset) defaults all 5 flags to True."""
    monkeypatch.setenv("ECHOMAZE_BRAIN_PROFILE", "current")
    h = make()
    assert h.brain.far_echo_k0_two_hypothesis is True
    assert h.brain.total_look_bound is True
    assert h.brain.completion_seal_gate is True
    assert h.brain.no_direct_open_to_wall is True
    assert h.brain.reanchor_lateral_verify is True
    assert h.brain.post_turn_close_front is True
