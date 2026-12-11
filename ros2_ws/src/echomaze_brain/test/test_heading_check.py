"""Sonar heading check after a turn (core/heading_check.py): the owner's rule, map evidence, and no guessing."""
from echomaze_brain.core.heading_check import check_heading_after_turn, quarter_turns_cw
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import Direction, WallState

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST


def _cell_map():
    """(1,1): wall to the West, open North and East, all confirmed."""
    m = MazeMap(4, 4, known_border=False)
    m.set_wall(1, 1, W, WallState.WALL, confidence=1.0)
    m.set_wall(1, 1, N, WallState.OPEN, confidence=1.0)
    m.set_wall(1, 1, E, WallState.OPEN, confidence=1.0)
    return m


def test_a_good_left_turn_is_consistent_new_front_reads_the_old_left():
    pre = (500.0, 100.0, 480.0)            # facing N: front open-ish, wall left, right far-ish
    post = (105.0, 130.0, 495.0)           # facing W: front = old left, right = old front
    r = check_heading_after_turn(pre, post, quarter_turns_cw("TURN_L90"), W)
    assert r.verdict == "CONSISTENT" and r.offset == 0
    assert r.scores[0].matches == 2 and r.scores[0].contradictions == 0


def test_a_180_swaps_the_sides():
    pre = (300.0, 90.0, 110.0)
    post = (None, 112.0, 92.0)
    r = check_heading_after_turn(pre, post, quarter_turns_cw("TURN_180"), S)
    assert r.verdict == "CONSISTENT"


def test_the_gyro_says_left_but_the_car_still_faces_north_is_corrected():
    """The web shows the car facing West while it still faces North: the ranges are unchanged, the map agrees."""
    pre = (500.0, 100.0, 480.0)
    post = (505.0, 98.0, 470.0)            # nothing rotated
    r = check_heading_after_turn(pre, post, quarter_turns_cw("TURN_L90"), W, maze_map=_cell_map(), cell=(1, 1))
    assert r.verdict == "MISMATCH"
    assert (int(W) + r.offset) % 4 == int(N)


def test_a_symmetric_corridor_never_guesses():
    """Both sides at the same distance and nothing near ahead: every heading fits, so nothing changes."""
    pre = (None, 100.0, 100.0)
    post = (None, 100.0, 100.0)
    r = check_heading_after_turn(pre, post, quarter_turns_cw("TURN_180"), S)
    assert r.verdict in ("CONSISTENT", "INCONCLUSIVE") and r.offset == 0


def test_far_and_missing_echoes_are_not_evidence():
    pre = (2500.0, None, 3300.0)
    post = (None, 3100.0, 2400.0)
    r = check_heading_after_turn(pre, post, quarter_turns_cw("TURN_L90"), W)
    assert r.verdict == "INCONCLUSIVE" and r.offset == 0
    assert all(s.matches == 0 and s.contradictions == 0 for s in r.scores.values())


def test_real_car_ambiguous_180_is_inconclusive_not_corrected():
    """Real car 2026-12-09 run 2: TURN_180 pre F=661 L=104 R=98, post F=None L=62 R=763 (the sensors swung out of the
    cell). One side agrees, one does not: too weak to rotate the frame."""
    r = check_heading_after_turn((661.0, 104.0, 98.0), (None, 62.0, 763.0), quarter_turns_cw("TURN_180"), S)
    assert r.verdict == "INCONCLUSIVE" and r.offset == 0


def test_a_single_contradiction_does_not_rotate_the_frame():
    pre = (500.0, 100.0, 480.0)
    post = (100.0, 130.0, 300.0)           # front fits the left turn, right is off (another wall)
    r = check_heading_after_turn(pre, post, quarter_turns_cw("TURN_L90"), W)
    assert r.verdict != "MISMATCH" and r.offset == 0


def test_quarter_turns_cw_mapping():
    assert quarter_turns_cw("TURN_R90") == 1
    assert quarter_turns_cw("TURN_L90") == -1
    assert quarter_turns_cw("TURN_180") == 2
    assert quarter_turns_cw("FWD_CELL") is None


def test_the_node_correction_rotates_the_pose_and_the_frame_together():
    """After a correction the next CELL_OBS heading (arm_reference - k) must agree with the corrected pose, otherwise
    the navigator's absolute-heading rule would undo it on the next look."""
    import rclpy
    from std_msgs.msg import String
    from echomaze_brain.brain_node import EchoMazeBrainNode
    from echomaze_brain.core.heading_check import HeadingCheckResult
    from echomaze_brain.core.navigator import Navigator, NavMode
    from echomaze_brain.core.scan_explorer import ScanExplorer
    from echomaze_brain.core.types import Pose, heading_from_arm_reference
    rclpy.init()
    try:
        brain = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
        try:
            for state in ("DISARMED", "ARMED"):
                brain._on_robot_state(String(data=state))
            maze = MazeMap(4, 4, known_border=False)
            nav = Navigator(maze, NavMode.SCAN, Pose(1, 1, W), scan=ScanExplorer(maze, (1, 1)))
            k = 1                                              # firmware: one left turn since ARM -> W
            assert heading_from_arm_reference(brain.arm_heading_reference, k) == W
            with brain._lock:
                brain._apply_heading_correction(nav, HeadingCheckResult("MISMATCH", 1, {}, "test"))
            assert nav.pose == Pose(1, 1, N) and nav.pose_certain is False
            assert heading_from_arm_reference(brain.arm_heading_reference, k) == N
            assert brain.heading_corrections == 1
        finally:
            brain.destroy_node()
    finally:
        rclpy.shutdown()
