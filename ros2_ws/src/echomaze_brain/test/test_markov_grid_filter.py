"""
Unit tests for Discrete Grid Markov Localiser (core/markov_localizer.py).
Tests:
1. unique corridor resolves
2. symmetric corridors stay unresolved and 1 turn resolves them
3. UNKNOWN edges don't penalize
4. rejection on contradicting confirmed wall
5. 3-step termination
"""

import pytest
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.markov_localizer import MarkovGridLocalizer
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus
from echomaze_brain.core.scan_explorer import ScanExplorer, _EdgeEvidence, _edge
from echomaze_brain.core.types import (
    CellObservation,
    Direction,
    PlannedAction,
    Pose,
    Primitive,
    WallState,
)


def test_unique_corridor_resolves():
    """A cell with a distinctive wall signature resolves with p1 >= 0.90, p2 <= 0.05, ratio >= 18."""
    # 3x3 maze with outer border known
    maze = MazeMap(3, 3, known_border=True)
    # Cell (0, 0) facing NORTH: Left is border (WALL), South is border (WALL),
    # East is WALL as well (dead-end opening North)
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, confidence=1.0)
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN, confidence=1.0)
    # Surrounding explored cells have non-deadend wall topology (contradicting Left/Right wall)
    maze.set_wall(0, 1, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(0, 2, Direction.WEST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 0, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 2, Direction.WEST, WallState.OPEN, confidence=1.0)

    localizer = MarkovGridLocalizer(3, 3)
    localizer.initialize_uniform()

    # Observation at (0, 0) facing NORTH: Front open (1000 mm), Left wall (100 mm), Right wall (100 mm)
    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        side_mm=(100.0, 100.0),
        front_state=("echo", 1000.0),
        heading=Direction.NORTH,
    )

    localizer.update(obs, maze)
    localizer.update(obs, maze)
    resolved, best_pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)

    assert resolved is True
    assert best_pose == Pose(0, 0, Direction.NORTH)
    assert p1 >= 0.90
    assert p2 <= 0.05
    assert ratio >= 18.0


def test_symmetric_corridors_stay_unresolved_and_one_turn_resolves():
    """Symmetric corridors have multi-modal distribution and 1 turn breaks symmetry."""
    # 3x3 maze: two symmetric vertical corridors at col 0 and col 2
    maze = MazeMap(3, 3, known_border=True)
    # Column 0: (0,0) open North, East is WALL
    maze.set_wall(0, 0, Direction.EAST, WallState.WALL, confidence=1.0)
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN, confidence=1.0)

    # Column 2: (0,2) open North, West is WALL
    maze.set_wall(0, 2, Direction.WEST, WallState.WALL, confidence=1.0)
    maze.set_wall(0, 2, Direction.NORTH, WallState.OPEN, confidence=1.0)

    # Surrounding explored cells: (0,1) has North WALL, row 1 has OPEN East/West
    maze.set_wall(0, 1, Direction.NORTH, WallState.WALL, confidence=1.0)
    maze.set_wall(1, 0, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 1, Direction.EAST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 2, Direction.WEST, WallState.OPEN, confidence=1.0)

    # Both (0,0) and (0,2) facing North have Left=WALL, Right=WALL, Front=OPEN
    localizer = MarkovGridLocalizer(3, 3)
    localizer.initialize_uniform()

    obs_sym = CellObservation(
        walls={"F": False, "L": True, "R": True},
        side_mm=(100.0, 100.0),
        front_state=("echo", 1000.0),
        heading=Direction.NORTH,
    )
    localizer.update(obs_sym, maze)

    # Both (0,0,N) and (0,2,N) are equally probable
    resolved, best_pose, p1, p2, ratio = localizer.is_resolved(obs=obs_sym, maze_map=maze)
    assert resolved is False
    assert p2 > 0.05  # Multi-modal: cannot resolve
    assert ratio < 18.0

    # Request disambiguation action
    action = localizer.plan_disambiguation_action(Pose(0, 0, Direction.NORTH), maze)
    assert action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90)

    # Apply motion predict for TURN_L90 -> new heading WEST
    localizer.predict(action)

    # After turning left:
    # At (0,0) facing West: Front is outer border (WALL at 61 mm), Left is border (South, WALL)
    # At (0,2) facing West: Front is (0,2)->(0,1) edge which is WALL
    # But wait, let's make (0,2) West OPEN:
    maze.set_wall(0, 2, Direction.WEST, WallState.OPEN, confidence=1.0)
    # Now at (0,0) facing West: Front is WALL (border)
    # At (0,2) facing West: Front is OPEN!
    obs_turn = CellObservation(
        walls={"F": True, "L": True, "R": False},
        front_state=("echo", 61.0),
        side_mm=(100.0, 465.0),
        heading=Direction.WEST,
    )
    localizer.update(obs_turn, maze)

    resolved, best_pose, p1, p2, ratio = localizer.is_resolved(obs=obs_turn, maze_map=maze)
    assert resolved is True
    assert best_pose == Pose(0, 0, Direction.WEST)
    assert p1 >= 0.90
    assert p2 <= 0.05
    assert ratio >= 18.0


def test_unknown_edges_do_not_penalize():
    """UNKNOWN edges return flat 0.90 likelihood (neutral relative to matching confirmed edges)."""
    maze = MazeMap(3, 3, known_border=False)  # All edges start UNKNOWN
    localizer = MarkovGridLocalizer(3, 3)
    localizer.initialize_uniform()

    # Even with various observations, UNKNOWN edges give neutral likelihood 0.90
    for ch in ("F", "L", "R"):
        l_unknown_near = localizer._channel_likelihood(
            ch, 1, 1, Direction.NORTH, 61.0, maze, scan_evidence=None
        )
        l_unknown_far = localizer._channel_likelihood(
            ch, 1, 1, Direction.NORTH, 1139.0, maze, scan_evidence=None
        )
        l_unknown_none = localizer._channel_likelihood(
            ch, 1, 1, Direction.NORTH, None, maze, scan_evidence=None
        )
        assert l_unknown_near == 0.90
        assert l_unknown_far == 0.90
        assert l_unknown_none == 0.90

    # Confirmed WALL contradicted by far echo gets severe penalty (1e-4)
    maze.set_wall(1, 1, Direction.NORTH, WallState.WALL, confidence=1.0)
    l_wall_contradicted = localizer._channel_likelihood(
        "F", 1, 1, Direction.NORTH, 1139.0, maze, scan_evidence=None
    )
    assert l_wall_contradicted <= 1e-4


def test_rejection_on_contradicting_confirmed_wall():
    """Recovery rejects candidate pose that contradicts a confirmed wall (certain_looks >= 2)."""
    maze = MazeMap(3, 3, known_border=True)
    localizer = MarkovGridLocalizer(3, 3)

    # Edge (1, 1, NORTH) is confirmed WALL with certain_looks >= 2 from >= 2 different cell visits
    scan_evidence = {
        _edge(1, 1, Direction.NORTH): _EdgeEvidence(wall=True, looks=2, disputed=False, certain_looks=2, visit_cells={(1, 1), (2, 1)})
    }

    # Observation sees open corridor ahead (1139 mm)
    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("echo", 1139.0),
        side_mm=(100.0, 100.0),
        heading=Direction.NORTH,
    )

    candidate = Pose(1, 1, Direction.NORTH)
    # Contradiction check must flag True
    assert localizer.contradicts_confirmed_wall(candidate, obs, maze, scan_evidence=scan_evidence) is True

    # Artificially set P(1, 1, NORTH) to 1.0
    localizer.P.fill(0.0)
    localizer.P[1, 1, int(Direction.NORTH)] = 1.0

    # is_resolved must reject and return False
    resolved, pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze, scan_evidence=scan_evidence)
    assert resolved is False


def test_four_step_termination_for_turns_only():
    """Markov recovery allows up to 4 recovery steps when steps are turns only, then terminates with SCAN_INCOMPLETE."""
    maze = MazeMap(3, 3, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(1, 1, Direction.NORTH), scan=scan)
    nav.pose_provisional = True

    # Synthetic ambiguous observation: all UNKNOWN, uninformative
    obs = CellObservation(
        walls={"F": None, "L": None, "R": None},
        heading=Direction.NORTH,
    )

    # Step 1: plans disambiguation action 1
    act1 = nav._step_markov_recovery(obs)
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert act1.primitive == Primitive.TURN_L90
    assert nav._markov_recovery_steps == 1

    # Step 2: plans disambiguation action 2
    act2 = nav._step_markov_recovery(obs)
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert act2.primitive == Primitive.TURN_L90
    assert nav._markov_recovery_steps == 2

    # Step 3: plans disambiguation action 3
    act3 = nav._step_markov_recovery(obs)
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert act3.primitive == Primitive.TURN_L90
    assert nav._markov_recovery_steps == 3

    # Step 4: plans disambiguation action 4 (turns only allows 4 steps)
    act4 = nav._step_markov_recovery(obs)
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert act4.primitive == Primitive.TURN_L90
    assert nav._markov_recovery_steps == 4

    # Step 5 (after 4 steps exhausted):
    # Under Part 2(c), if belief is candidate #1 and uncontradicted, exhaustion fallback continues scan provisional
    act5 = nav._step_markov_recovery(obs)
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert nav._exhaustion_fallback_active is True

    # When belief IS contradicted, step exhaustion terminates honestly with SCAN_INCOMPLETE
    nav2 = Navigator(maze, NavMode.SCAN, start_pose=Pose(1, 1, Direction.NORTH), scan=ScanExplorer(maze, (1, 1)))
    nav2.pose_provisional = True
    for _ in range(4):
        nav2._step_markov_recovery(obs)
    assert nav2._markov_localizer is not None
    nav2._markov_localizer._belief_contradicted = True
    act5_term = nav2._step_markov_recovery(obs)
    assert nav2.status == NavStatus.SCAN_INCOMPLETE
    assert nav2.fault_reason == "Markov recovery unresolved after 4 steps"
    assert act5_term.primitive == Primitive.HALT


def test_fix2_motion_prior_manhattan_distance_weighting():
    """FIX 2.1: Candidates are weighted by Manhattan distance d from pre-recovery belief (0.3^d)."""
    localizer = MarkovGridLocalizer(4, 4)
    believed = Pose(1, 1, Direction.NORTH)
    localizer.initialize_prior(believed_pose=believed)

    # At (1, 1), d=0 -> prior unnormalized weight ~ 1.0 * 1.0 = 1.0
    # At (1, 2), d=1 -> prior unnormalized weight ~ 0.3 * 1.0 = 0.3
    # At (2, 2), d=2 -> prior unnormalized weight ~ 0.09 * 1.0 = 0.09
    p_d0 = localizer.P[1, 1, int(Direction.NORTH)]
    p_d1 = localizer.P[1, 2, int(Direction.NORTH)]
    p_d2 = localizer.P[2, 2, int(Direction.NORTH)]

    assert p_d0 > p_d1 > p_d2
    assert abs((p_d1 / p_d0) - 0.3) < 0.01
    assert abs((p_d2 / p_d0) - 0.09) < 0.01


def test_fix2_multicell_jump_requires_two_steps():
    """FIX 2.2: A candidate > 1 cell away from belief cannot resolve on update step 1; requires >= 2 update steps."""
    maze = MazeMap(4, 4, known_border=True)
    localizer = MarkovGridLocalizer(4, 4)
    # Believed pose at (0, 0, N)
    believed = Pose(0, 0, Direction.NORTH)
    localizer.initialize_prior(believed_pose=believed)

    # Artificially set candidate at (2, 2, N) (Manhattan distance d=4 > 1) with high probability
    localizer.P.fill(0.0)
    localizer.P[2, 2, int(Direction.NORTH)] = 0.95
    localizer.P[0, 0, int(Direction.NORTH)] = 0.03
    localizer._normalize()

    # Step 1 update
    obs = CellObservation(
        walls={"F": False, "L": True, "R": True},
        front_state=("echo", 1000.0),
        side_mm=(100.0, 100.0),
        heading=Direction.NORTH,
    )
    localizer.update(obs, maze)
    assert localizer._update_steps == 1

    # On step 1, even if p1 >= 0.90, multi-cell jump is blocked!
    resolved, pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)
    assert resolved is False

    # Step 2 update
    localizer.update(obs, maze)
    assert localizer._update_steps == 2

    # On step 2, multi-cell jump is now permitted to resolve
    resolved2, pose2, p1_2, p2_2, ratio2 = localizer.is_resolved(obs=obs, maze_map=maze)
    assert resolved2 is True
    assert pose2 == Pose(2, 2, Direction.NORTH)


def test_fix3_disambiguation_sweeps_all_headings():
    """FIX 3.1: Disambiguation planner sweeps headings using consecutive TURN_L90."""
    localizer = MarkovGridLocalizer(3, 3)
    maze = MazeMap(3, 3)
    pose = Pose(1, 1, Direction.NORTH)

    for i in range(4):
        act = localizer.plan_disambiguation_action(pose, maze)
        assert act.primitive == Primitive.TURN_L90


def test_translation_bounds_recovery_at_six_steps_and_two_translations():
    """PART 2: Bound total recovery at 6 steps, with at most 2 translations."""
    maze = MazeMap(7, 7, known_border=False)
    scan = ScanExplorer(maze, (2, 2))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(2, 2, Direction.NORTH), scan=scan)
    nav.pose_provisional = True

    # Ambiguous observation with front echo >= 600mm
    obs = CellObservation(
        walls={"F": False, "L": None, "R": None},
        front_state=("echo", 700.0),
        heading=Direction.NORTH,
    )

    # Steps 1 to 4: turns
    for i in range(1, 5):
        act = nav._step_markov_recovery(obs)
        assert act.primitive == Primitive.TURN_L90
        assert nav._markov_recovery_steps == i

    # Step 5: translation 1 (FWD_CELL)
    act5 = nav._step_markov_recovery(obs)
    assert act5.primitive == Primitive.FWD_CELL
    assert nav._markov_translations == 1
    assert nav._markov_recovery_steps == 5

    # Step 6: translation 2 (FWD_CELL)
    act6 = nav._step_markov_recovery(obs)
    assert act6.primitive == Primitive.FWD_CELL
    assert nav._markov_translations == 2
    assert nav._markov_recovery_steps == 6

    # Step 7 (after 6 steps exhausted / 2 translations reached):
    # Under Part 2(c), if belief is candidate #1 and uncontradicted, exhaustion fallback continues scan provisional
    act7 = nav._step_markov_recovery(obs)
    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert nav._exhaustion_fallback_active is True

    # When belief IS contradicted, step exhaustion terminates honestly with SCAN_INCOMPLETE
    nav2 = Navigator(maze, NavMode.SCAN, start_pose=Pose(2, 2, Direction.NORTH), scan=ScanExplorer(maze, (2, 2)))
    nav2.pose_provisional = True
    for _ in range(4):
        nav2._step_markov_recovery(obs)
    nav2._step_markov_recovery(obs)  # translation 1
    nav2._step_markov_recovery(obs)  # translation 2
    assert nav2._markov_localizer is not None
    nav2._markov_localizer._belief_contradicted = True
    act7_term = nav2._step_markov_recovery(obs)
    assert nav2.status == NavStatus.SCAN_INCOMPLETE
    assert "Markov recovery unresolved after 6 steps" in nav2.fault_reason
    assert act7_term.primitive == Primitive.HALT


def test_exhaustion_accepts_strong_translated_belief_despite_stale_old_pose_contradiction():
    """Stress seed 261: a contradiction attached to the pose before a recovery FWD
    must not veto a strong, currently consistent posterior at the translated tracker pose."""
    maze = MazeMap(3, 3, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    pose = Pose(1, 1, Direction.NORTH)
    nav = Navigator(maze, NavMode.SCAN, start_pose=pose, scan=scan)
    nav.pose_provisional = True
    nav._markov_recovery_steps = 6
    nav._markov_translations = 1

    class StrongTranslatedBelief:
        _believed_pose = pose
        _belief_contradicted = True  # sticky contradiction from the old pose
        markov_log = []

        def update(self, *_args, **_kwargs):
            return None

        def is_resolved(self, *_args, **_kwargs):
            return False, None, 0.88, 0.079, 11.1

        def best_hypothesis(self):
            return pose, 0.88, 0.079, 11.1

        def contradicts_confirmed_wall(self, *_args, **_kwargs):
            return False  # fresh observation agrees at the translated pose

    nav._markov_localizer = StrongTranslatedBelief()
    obs = CellObservation(walls={"F": None, "L": None, "R": None}, heading=Direction.NORTH)

    nav._step_markov_recovery(obs)

    assert nav.status != NavStatus.SCAN_INCOMPLETE
    assert nav.pose_provisional
    assert nav._exhaustion_fallback_active
    gave_up = [event for event in nav.why_events if event["event"] == "MARKOV_GAVE_UP"][-1]
    assert gave_up["outcome"] == "CONTINUE_PROVISIONAL"
    assert gave_up["recovered_after_translation"] is True


def test_disambiguation_selects_translation_after_four_turns():
    """PART 2: After 4 turns, plan_disambiguation_action selects FWD_CELL when edge ahead is echo-far >= 600 mm."""
    localizer = MarkovGridLocalizer(4, 4)
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(2, 1, Direction.SOUTH)

    # Run 4 turn steps
    for _ in range(4):
        act = localizer.plan_disambiguation_action(pose, maze)
        assert act.primitive == Primitive.TURN_L90

    # Step 5: Provide observation with front echo 708 mm (Round 23 Seed 944486)
    obs = CellObservation(
        walls={"F": False, "L": None, "R": None},
        front_state=("echo", 708.0),
        heading=Direction.SOUTH,
    )
    # Both (2, 1, S) and (2, 2, S) have South inside maze and front echo >= 600 mm
    localizer.P.fill(0.0)
    localizer.P[2, 1, int(Direction.SOUTH)] = 0.70
    localizer.P[2, 2, int(Direction.SOUTH)] = 0.30

    act5 = localizer.plan_disambiguation_action(pose, maze, obs=obs)
    assert act5 is not None
    assert act5.primitive == Primitive.FWD_CELL
    assert act5.count == 1


def test_disambiguation_pivots_to_confirmed_open_heading_after_four_turns():
    """PART 2: When current heading is blocked but another heading is OPEN for all top candidates, pivot toward it."""
    localizer = MarkovGridLocalizer(4, 4)
    maze = MazeMap(4, 4, known_border=False)
    pose = Pose(1, 1, Direction.NORTH)

    # 4 turns
    for _ in range(4):
        localizer.plan_disambiguation_action(pose, maze)

    # Current heading NORTH has close wall (61 mm)
    obs = CellObservation(
        walls={"F": True, "L": False, "R": None},
        front_state=("echo", 61.0),
        heading=Direction.NORTH,
    )
    # Set candidates at (1, 1) and (1, 2)
    localizer.P.fill(0.0)
    localizer.P[1, 1, int(Direction.NORTH)] = 0.60
    localizer.P[1, 2, int(Direction.NORTH)] = 0.40

    # Make WEST confirmed OPEN for both (1, 1) and (1, 2)
    maze.set_wall(1, 1, Direction.WEST, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 2, Direction.WEST, WallState.OPEN, confidence=1.0)

    # North is blocked (echo 61 mm), but WEST is confirmed OPEN for both!
    # Robot facing NORTH must turn LEFT (TURN_L90) toward WEST.
    act = localizer.plan_disambiguation_action(pose, maze, obs=obs)
    assert act is not None
    assert act.primitive == Primitive.TURN_L90


def test_predict_fwd_cell_drops_candidates_facing_confirmed_walls():
    """PART 2: predict(FWD_CELL) drops candidates whose edge ahead is a confirmed wall or boundary."""
    localizer = MarkovGridLocalizer(4, 4)
    maze = MazeMap(4, 4, known_border=False)

    # Candidate A at (0, 0, NORTH): edge (0, 0, N) is confirmed OPEN
    # Candidate B at (3, 3, NORTH): edge (3, 3, N) is outer border WALL (boundary)
    # Candidate C at (1, 2, NORTH): edge (1, 2, N) is confirmed WALL
    maze.set_wall(0, 0, Direction.NORTH, WallState.OPEN, confidence=1.0)
    maze.set_wall(1, 2, Direction.NORTH, WallState.WALL, confidence=1.0)

    localizer.P.fill(0.0)
    localizer.P[0, 0, int(Direction.NORTH)] = 0.40
    localizer.P[3, 3, int(Direction.NORTH)] = 0.30
    localizer.P[1, 2, int(Direction.NORTH)] = 0.30

    act = PlannedAction(Primitive.FWD_CELL, 1)
    localizer.predict(act, maze_map=maze)

    # Candidates B (boundary wall) and C (confirmed wall) must be DROPPED (P = 0.0)
    assert localizer.P[3, 3, int(Direction.NORTH)] == 0.0
    assert localizer.P[1, 2, int(Direction.NORTH)] == 0.0
    assert localizer.P[2, 2, int(Direction.NORTH)] == 0.0

    # Candidate A advanced to (1, 0, NORTH) and survived with 100% of remaining probability
    p_survived = localizer.P[1, 0, int(Direction.NORTH)] + localizer.P[0, 0, int(Direction.NORTH)] + localizer.P[2, 0, int(Direction.NORTH)]
    assert p_survived > 0.95


def test_r25_belief_confirmation_acceptance():
    """PART 2(a): If candidate #1 is pre-recovery belief, p1 >= 0.60, ratio >= 4.0, and uncontradicted,
    accept it (belief confirmation). If candidate #1 is NOT pre-recovery belief, require strict
    p1 >= 0.90, p2 <= 0.05, ratio >= 18.0."""
    localizer = MarkovGridLocalizer(4, 4)
    maze = MazeMap(4, 4, known_border=False)
    believed = Pose(1, 1, Direction.NORTH)
    localizer.initialize_prior(believed_pose=believed)

    obs = CellObservation(
        walls={"F": False, "L": True, "R": False},
        heading=Direction.NORTH,
    )

    # Case 1: Candidate #1 is believed pose, p1=0.65 >= 0.60, p2=0.15 (ratio 4.33 >= 4.0), uncontradicted
    localizer.P.fill(0.0)
    localizer.P[1, 1, int(Direction.NORTH)] = 0.65
    localizer.P[1, 2, int(Direction.NORTH)] = 0.15
    localizer.P[2, 1, int(Direction.NORTH)] = 0.10
    localizer.P[0, 0, int(Direction.NORTH)] = 0.10
    localizer._belief_contradicted = False

    resolved, pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)
    assert resolved is True
    assert pose == believed
    assert p1 == 0.65
    assert ratio >= 4.0

    # Case 2: Candidate #1 is NOT believed pose (pose-moving resolution)
    # p1=0.65, ratio=4.33 must NOT resolve (must satisfy strict p1 >= 0.90, p2 <= 0.05, ratio >= 18.0)
    other = Pose(2, 2, Direction.SOUTH)
    localizer.P.fill(0.0)
    localizer.P[2, 2, int(Direction.SOUTH)] = 0.65
    localizer.P[1, 2, int(Direction.NORTH)] = 0.15
    localizer.P[2, 1, int(Direction.NORTH)] = 0.10
    localizer.P[0, 0, int(Direction.NORTH)] = 0.10
    resolved, pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)
    assert resolved is False

    # Strict rule satisfied for pose-moving resolution: p1=0.92, p2=0.04 (ratio 23.0 >= 18.0)
    # With _update_steps >= 2, multi-cell jump protection is satisfied
    localizer._update_steps = 2
    localizer.P.fill(0.0)
    localizer.P[2, 2, int(Direction.SOUTH)] = 0.92
    localizer.P[1, 2, int(Direction.NORTH)] = 0.04
    localizer.P[2, 1, int(Direction.NORTH)] = 0.04
    resolved, pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)
    assert resolved is True
    assert pose == other

    # Case 3: Candidate #1 is believed pose, but belief was contradicted during recovery
    localizer.P.fill(0.0)
    localizer.P[1, 1, int(Direction.NORTH)] = 0.65
    localizer.P[1, 2, int(Direction.NORTH)] = 0.15
    localizer.P[2, 1, int(Direction.NORTH)] = 0.10
    localizer.P[0, 0, int(Direction.NORTH)] = 0.10
    localizer._belief_contradicted = True
    resolved, pose, p1, p2, ratio = localizer.is_resolved(obs=obs, maze_map=maze)
    assert resolved is False


def test_r25_exhaustion_fallback_recovers_to_certain_at_front_anchor():
    """PART 2(c): Step exhaustion fallback continues scan provisional, and mark_anchor restores certain."""
    maze = MazeMap(3, 3, known_border=False)
    scan = ScanExplorer(maze, (1, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(1, 1, Direction.NORTH), scan=scan)
    nav.pose_provisional = True

    obs = CellObservation(
        walls={"F": None, "L": None, "R": None},
        heading=Direction.NORTH,
    )
    for _ in range(4):
        nav._step_markov_recovery(obs)

    # 5th step triggers fallback
    act5 = nav._step_markov_recovery(obs)
    assert nav.pose_provisional is True
    assert nav.pose_certain is False
    assert nav._exhaustion_fallback_active is True

    # Next front anchor clears provisional and restores certain
    nav.mark_anchor()
    assert nav.pose_provisional is False
    assert nav.pose_certain is True
    assert nav._exhaustion_fallback_active is False


def test_r25_disambiguation_action_accepts_echo_300mm_and_candidate_at_border():
    """PART 2(d): plan_disambiguation_action accepts front echo >= 300 mm (Seed 262039: 477 mm)
    even when a lower-probability candidate is against the border."""
    localizer = MarkovGridLocalizer(5, 5)
    maze = MazeMap(5, 5, known_border=False)
    pose = Pose(0, 3, Direction.EAST)

    # Exhaust 4 turns
    for _ in range(4):
        localizer.plan_disambiguation_action(pose, maze)

    # Candidate #1 is (0, 3, E), candidate #2 is (0, 4, E) which borders East edge
    localizer.P.fill(0.0)
    localizer.P[0, 3, int(Direction.EAST)] = 0.70
    localizer.P[0, 4, int(Direction.EAST)] = 0.30

    obs = CellObservation(
        walls={"F": None, "L": None, "R": None},
        front_state=("echo", 477.0),
        heading=Direction.EAST,
    )
    act = localizer.plan_disambiguation_action(pose, maze, obs=obs)
    assert act is not None
    assert act.primitive == Primitive.FWD_CELL


def test_r25_fwd_refusal_reverts_prediction_and_updates_wall():
    """R24 finding: If a planned FWD_CELL is refused before motion, nav.on_fwd_refused
    reverts the unexecuted predict step and translation counter instead of wasting a step.
    If refused due to a near wall (<= 105 mm), updates wall evidence at the current pose."""
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(2, 1, Direction.SOUTH), scan=scan)
    nav.pose_provisional = True

    # Ambiguous observation with front echo >= 300 mm
    obs = CellObservation(
        walls={"F": False, "L": None, "R": None},
        front_state=("echo", 500.0),
        heading=Direction.SOUTH,
    )
    # Perform 4 turn steps
    for _ in range(4):
        nav._step_markov_recovery(obs)

    # Step 5: plans FWD_CELL
    act5 = nav._step_markov_recovery(obs)
    assert act5.primitive == Primitive.FWD_CELL
    assert nav._markov_translations == 1
    assert nav._markov_recovery_steps == 5

    # Case A: FWD refused due to ambiguous reading (e.g. 293 mm)
    # Reverts predict, steps, and translations without counting as wasted step
    nav.on_fwd_refused(front_mm=293.0)
    assert nav._markov_translations == 0
    assert nav._markov_recovery_steps == 4
    assert nav._markov_localizer._believed_pose == Pose(2, 1, Direction.SOUTH)
    assert Direction.SOUTH in nav._markov_refused_headings

    # Step 5 again: refused heading SOUTH is excluded from translation, so it turns
    act5_again = nav._step_markov_recovery(obs)
    assert act5_again.primitive == Primitive.TURN_L90
    assert act5_again.primitive != Primitive.FWD_CELL

    # Case B: FWD planned and refused due to confirmed wall ahead (e.g. 60 mm)
    nav._markov_refused_headings.clear()
    nav._markov_refusals = 0
    localizer = nav._markov_localizer
    localizer.P.fill(0.0)
    curr_h = nav.pose.heading
    localizer.P[2, 1, int(curr_h)] = 0.70
    localizer.P[2, 2, int(curr_h)] = 0.30
    localizer._disambiguation_step = 4
    act_fwd = nav._step_markov_recovery(obs)
    # Reverts translation, updates wall evidence at current pose
    nav.on_fwd_refused(front_mm=60.0)
    assert nav._markov_translations == 0
    assert localizer._believed_pose.r == 2 and localizer._believed_pose.c == 1


def test_refusal_loop_terminates_within_bound_and_does_not_rechoose_refused_heading():
    """R26 requirements (a)-(d):
    (a) _markov_refusals per recovery is capped at 2. After the cap, refusals count as normal steps.
    (b) Exclude a refused heading from translation selection for the rest of that recovery.
    (c) Never write to MazeMap from refusal (localizer update only).
    (d) Reset all of these when recovery ends.
    """
    maze = MazeMap(4, 4, known_border=False)
    scan = ScanExplorer(maze, (2, 1))
    nav = Navigator(maze, NavMode.SCAN, start_pose=Pose(2, 1, Direction.SOUTH), scan=scan)
    nav.pose_provisional = True

    obs = CellObservation(
        walls={"F": False, "L": None, "R": None},
        front_state=("echo", 500.0),
        heading=Direction.SOUTH,
    )
    # Run 4 initial sweep turns
    for _ in range(4):
        nav._step_markov_recovery(obs)

    # Step 5: plans FWD_CELL heading South
    act5 = nav._step_markov_recovery(obs)
    assert act5.primitive == Primitive.FWD_CELL
    assert nav._markov_recovery_steps == 5

    # Refusal 1: refused heading South
    nav.on_fwd_refused(front_mm=293.0, heading=Direction.SOUTH)
    assert nav._markov_refusals == 1
    assert Direction.SOUTH in nav._markov_refused_headings
    assert nav._markov_recovery_steps == 4  # decremented (under cap 2)

    # Next action must NOT re-choose refused heading South
    act_next = nav._step_markov_recovery(obs)
    assert act_next.primitive != Primitive.FWD_CELL  # Refused heading South is not re-chosen
    assert nav._markov_recovery_steps == 5

    # Refusal 2:
    nav._markov_refused_headings.clear()  # simulate another FWD attempt
    nav._markov_localizer._disambiguation_step = 4
    act = nav._step_markov_recovery(obs)
    assert act.primitive == Primitive.FWD_CELL
    assert nav._markov_recovery_steps == 6
    nav.on_fwd_refused(front_mm=293.0, heading=Direction.SOUTH)
    assert nav._markov_refusals == 2
    assert nav._markov_recovery_steps == 5  # decremented (2nd refusal: 6 -> 5)

    # Refusal 3 (beyond cap of 2): must count as a normal step (NO decrement)
    nav._markov_refused_headings.clear()
    nav._markov_localizer._disambiguation_step = 4
    act = nav._step_markov_recovery(obs)
    assert act.primitive == Primitive.FWD_CELL
    assert nav._markov_recovery_steps == 6
    nav.on_fwd_refused(front_mm=293.0, heading=Direction.SOUTH)
    # Steps NOT decremented after cap of 2
    assert nav._markov_refusals == 2  # capped at 2
    assert nav._markov_recovery_steps == 6  # preserved, counting as normal step

    # Verify requirement (c): MazeMap was never written to
    st, conf = maze.get_wall(2, 1, Direction.SOUTH)
    assert st == WallState.UNKNOWN
    assert conf == 0.0

    # Exhaust remaining steps: step 6 is already reached, so next step triggers termination
    act_term = nav._step_markov_recovery(obs)

    # Recovery has finished (provisional continuation fallback or incomplete)
    # Verify requirement (d): All refusal state is reset when recovery ends
    assert nav._markov_localizer is None
    assert nav._markov_refusals == 0
    assert len(nav._markov_refused_headings) == 0




