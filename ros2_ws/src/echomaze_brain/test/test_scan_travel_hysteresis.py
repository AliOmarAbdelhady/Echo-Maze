from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import CellObservation, Direction, Pose, Primitive, WallState


def test_equal_distance_frontiers_do_not_flip_travel_heading():
    maze = MazeMap(1, 3, known_border=False)
    for c in range(3):
        maze.set_wall(0, c, Direction.NORTH, WallState.WALL)
        maze.set_wall(0, c, Direction.SOUTH, WallState.WALL)
    maze.set_wall(0, 1, Direction.EAST, WallState.OPEN)
    maze.set_wall(0, 1, Direction.WEST, WallState.OPEN)
    scan = ScanExplorer(maze, (0, 1))
    pose = Pose(0, 1, Direction.NORTH)
    turns = 0

    for _ in range(8):
        decision = scan.decide(pose)
        action = decision.action.primitive
        if action == Primitive.TURN_180:
            turns += 1
            pose = pose.turn_180()
        elif action == Primitive.TURN_L90:
            pose = pose.turn_left()
        elif action == Primitive.TURN_R90:
            pose = pose.turn_right()
        elif action == Primitive.FWD_CELL:
            assert turns <= 1
            return
        else:
            break
        # Same observed walls after each simulated pivot.
        scan.observe(pose, CellObservation({"F": True}))
    assert turns <= 1
