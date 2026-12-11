"""Sensor roles: the gyro executes and measures rotations; the ultrasonic ranges position the car.

Before: whenever the gyro's cardinal disagreed with the believed heading, the navigator took the gyro's
("gyro-absolute heading wins") and the ranges had no say. Now the at-rest ranges arbitrate against the cell's
confirmed map edges (core.heading_check.arbitrate_gyro_heading)."""
from echomaze_brain.core.heading_check import arbitrate_gyro_heading
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import CellObservation, Direction, Pose, WallState

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST


def _corner_map():
    """(1,1): walls North and West, open East and South, all confirmed."""
    m = MazeMap(4, 4, known_border=False)
    m.set_wall(1, 1, N, WallState.WALL, confidence=1.0)
    m.set_wall(1, 1, W, WallState.WALL, confidence=1.0)
    m.set_wall(1, 1, E, WallState.OPEN, confidence=1.0)
    m.set_wall(1, 1, S, WallState.OPEN, confidence=1.0)
    return m


def test_sonar_rejects_a_drifted_gyro_cardinal_and_keeps_the_belief():
    # Car really faces N: front wall (N), left wall (W), right open (E). The gyro claims W.
    r = arbitrate_gyro_heading((60.0, 100.0, 470.0), N, W, _corner_map(), (1, 1))
    assert r.sonar_overrode_gyro and r.heading == N


def test_sonar_confirms_the_gyro_when_the_turn_really_happened():
    # Belief N (DONE was lost), the gyro says E and the ranges fit E: front open (E), left wall (N), right open (S).
    r = arbitrate_gyro_heading((470.0, 100.0, 480.0), N, E, _corner_map(), (1, 1))
    assert not r.sonar_overrode_gyro and r.heading == E


def test_no_map_evidence_leaves_the_gyro_rotation_standing():
    r = arbitrate_gyro_heading((60.0, 100.0, 470.0), N, W, MazeMap(4, 4, known_border=False), (1, 1))
    assert not r.sonar_overrode_gyro and r.heading == W


def test_agreement_is_a_no_op():
    r = arbitrate_gyro_heading((60.0, 100.0, 470.0), N, N, _corner_map(), (1, 1))
    assert not r.sonar_overrode_gyro and r.heading == N


def test_the_node_reanchors_the_frame_when_sonar_rejects_the_gyro():
    """Fails before the arbiter: the look kept the gyro's W and the navigator then overwrote the true N."""
    import rclpy
    from std_msgs.msg import String
    from echomaze_brain.brain_node import EchoMazeBrainNode
    from echomaze_brain.core.navigator import Navigator, NavMode
    from echomaze_brain.core.scan_explorer import ScanExplorer
    from echomaze_brain.core.types import heading_from_arm_reference
    rclpy.init()
    try:
        brain = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
        try:
            for state in ("DISARMED", "ARMED"):
                brain._on_robot_state(String(data=state))
            maze = _corner_map()
            brain.navigator = Navigator(maze, NavMode.SCAN, Pose(1, 1, N), scan=ScanExplorer(maze, (1, 1)))
            k = 1                                                   # gyro: one quarter turn CCW since ARM -> W
            obs = CellObservation(walls={"L": True, "F": True, "R": False}, pose=None, confidence=1.0,
                                  heading=heading_from_arm_reference(brain.arm_heading_reference, k),
                                  side_mm=(100.0, 470.0), front_state=("echo", 60.0))
            assert obs.heading == W
            brain._arbitrate_look_heading(obs)
            assert obs.heading == N
            assert heading_from_arm_reference(brain.arm_heading_reference, k) == N   # later looks agree
            assert brain.heading_corrections == 1
        finally:
            brain.destroy_node()
    finally:
        rclpy.shutdown()
