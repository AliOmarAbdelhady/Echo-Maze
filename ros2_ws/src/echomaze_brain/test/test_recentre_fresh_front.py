"""The SCAN fore-aft re-centre measures the offset only from front echoes taken after the last primitive ended.

Regression: the re-centre read the median of the last 1.2 s, which still held echoes from before the preceding
turn. Their median with the settled ones (426 mm and 61 mm -> 243 mm) implied a +167 mm offset and clamped a
centred robot, so the same scan decided differently depending on scheduling.
"""
import time

import pytest
import rclpy
from std_msgs.msg import String

from echomaze_brain.brain_node import EchoMazeBrainNode
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.navigator import Navigator, NavMode
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.types import Direction, Pose, WallState


@pytest.fixture
def brain():
    rclpy.init()
    node = EchoMazeBrainNode(maze_width=4, maze_height=4, start_heading=0)
    for state in ("DISARMED", "ARMED"):
        node._on_robot_state(String(data=state))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_the_scan_recentre_ignores_front_echoes_from_before_the_last_primitive(brain, monkeypatch):
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(1, 0, Direction.NORTH, WallState.WALL)            # the wall the robot re-centres against
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 0, Direction.NORTH), scan=ScanExplorer(maze, (1, 0)))
    nav.pose_certain, nav.pose_provisional = False, False
    brain.navigator, brain.maze_map, brain._running = nav, maze, True
    monkeypatch.setattr(brain, "_side_check_now", lambda nav: False)          # sides do not confirm the centring
    monkeypatch.setattr(brain, "_try_lateral_recentre", lambda nav: False)
    asked = []
    monkeypatch.setattr(brain, "_request_fore_aft_recentre",
                        lambda nav, front_mm, why="": asked.append(front_mm) or True)

    now = time.monotonic()
    brain._last_done_t = now - 0.3                                   # the turn ended 300 ms ago
    brain._front_samples = ([(now - 0.6 + 0.05 * i, 426.0) for i in range(3)]      # facing the old way
                            + [(now - 0.2 + 0.05 * i, 61.0) for i in range(2)])   # settled, facing the wall
    brain._navigation_tick()

    assert asked == [61.0]


# ------------------------------------------------- pre-FWD side ranges: this cell only (flaky noisy-telemetry run)
# Regression: the at-rest side ranges taken before a FWD were the median of the last 1.2 s, which still held the
# PREVIOUS cell's echoes (R 465 mm one cell back, 100 mm here). Whether side-post evidence could verify the move -
# and so whether A_TO_B arrived or refused arrival - depended on how many of each the window happened to hold.

class _Stop(Exception):
    pass


def _stale_and_fresh_sides(brain):
    now = time.monotonic()
    brain._last_done_t = now - 0.3                                      # the previous FWD ended 300 ms ago
    old = [(now - 0.9 + 0.05 * i, 465.0) for i in range(8)]             # one cell back: right side open
    new = [(now - 0.2 + 0.05 * i, 100.0) for i in range(3)]             # this cell: right side wall
    brain._side_samples = {"L": [(t, 100.0) for t, _ in old + new], "R": old + new}


def test_the_tick_takes_pre_fwd_side_ranges_from_this_cell_only(brain, monkeypatch):
    from echomaze_brain.core.types import PlannedAction, Primitive
    maze = MazeMap(4, 4)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(2, 0, Direction.NORTH), goal_cells=[(3, 0)])
    brain.navigator, brain.maze_map, brain._running = nav, maze, True
    monkeypatch.setattr(nav, "step", lambda obs: PlannedAction(Primitive.FWD_CELL))
    monkeypatch.setattr(brain, "_pre_fwd_samples", lambda: _stale_and_fresh_sides(brain) or [61.0, 61.0, 61.0])
    seen = []

    def dispatch(prim, param, **kw):
        seen.append(prim)
        raise _Stop                                                    # pre_side is taken; nothing moves
    monkeypatch.setattr(brain, "_execute_primitive_detail", dispatch)
    real = brain._recent_side_mm
    sides = []
    monkeypatch.setattr(brain, "_recent_side_mm",
                        lambda rel, *a, **k: sides.append((rel, real(rel, *a, **k))) or sides[-1][1])
    with pytest.raises(_Stop):
        brain._navigation_tick()
    assert seen == [Primitive.FWD_CELL]
    assert ("R", 100.0) in sides and ("R", 465.0) not in sides


def test_an_agent_fwd_takes_pre_fwd_side_ranges_from_this_cell_only(brain, monkeypatch):
    from echomaze_brain.brain_node import _AgentRequest
    maze = MazeMap(4, 4)
    nav = Navigator(maze, NavMode.A_TO_B, Pose(2, 0, Direction.NORTH), goal_cells=[(3, 0)])
    monkeypatch.setattr(brain, "_agent_pre_fwd_samples",
                        lambda: _stale_and_fresh_sides(brain) or [61.0, 61.0, 61.0])
    monkeypatch.setattr(brain, "_agent_preempted", lambda req: False)
    monkeypatch.setattr(brain, "_agent_dispatch", lambda prim, param, req: (True, "", 0, False))
    got = []
    monkeypatch.setattr(brain, "_agent_fwd_verified",
                        lambda nav, cells, pre_front, pre_side, yaw, req: got.append(pre_side) or (True, False, ""))
    brain._agent_fwd_run(nav, 1, _AgentRequest(nav.pose, maze, True, 0, brain._request_id))
    assert got == [(100.0, 100.0)]


# ------------------------------------------------- lateral re-centre: readings since each turn only
# Regression: after turning toward the side wall the lateral re-centre took the front median of the last 1.2 s, which
# still held echoes taken facing the previous way (another wall); after turning back it judged centring from side
# samples that included ones taken while turned sideways (measuring the front/back walls).

def _lateral_setup(brain, monkeypatch, after_turn):
    import echomaze_brain.brain_node as bn
    from echomaze_brain.core.types import Primitive
    maze = MazeMap(4, 4, known_border=False)
    maze.set_wall(1, 1, Direction.WEST, WallState.WALL)
    maze.set_wall(1, 1, Direction.EAST, WallState.WALL)
    nav = Navigator(maze, NavMode.SCAN, Pose(1, 1, Direction.NORTH), scan=ScanExplorer(maze, (1, 1)))
    monkeypatch.setattr(bn, "lateral_offset_mm", lambda *a, **k: (40.0, "L"))
    monkeypatch.setattr(brain, "_fa_allows_certain", lambda: True)
    brain.front_settle_s = 0.0
    prims = []

    def dispatch(prim, param, **kw):
        prims.append(prim)
        now = time.monotonic()
        brain._last_done_t = now
        after_turn(brain, prim, now, len(prims))
        return (True, "", 0)
    monkeypatch.setattr(brain, "_execute_primitive_detail", dispatch)
    return nav, prims, Primitive


def test_the_lateral_recentre_measures_the_side_wall_only_after_the_turn(brain, monkeypatch):
    def after_turn(brain, prim, now, n):
        if n == 1:                                                       # turned toward the side wall
            brain._front_samples = ([(now - 0.8 + 0.1 * i, 700.0) for i in range(5)]   # facing the old way
                                    + [(now + 0.001, 61.0)])                          # settled on the side wall
    nav, prims, Primitive = _lateral_setup(brain, monkeypatch, after_turn)
    assert brain._try_lateral_recentre(nav) is True
    assert Primitive.RECENTRE in prims


def test_the_lateral_recentre_judges_centring_only_from_side_ranges_after_turning_back(brain, monkeypatch):
    def after_turn(brain, prim, now, n):
        brain._front_samples = [(now + 0.001, 61.0)]
        if prim in (Primitive.TURN_L90, Primitive.TURN_R90) and n > 1:   # turned back to the original heading
            sideways = [(now - 0.8 + 0.1 * i, v) for i, v in enumerate((30.0, 30.0, 30.0, 30.0, 30.0))]
            brain._side_samples = {"L": sideways + [(now + 0.001, 100.0)],
                                   "R": [(t, 300.0) for t, _ in sideways] + [(now + 0.001, 100.0)]}
    nav, prims, Primitive = _lateral_setup(brain, monkeypatch, after_turn)
    nav.pose_certain = False
    assert brain._try_lateral_recentre(nav) is True
    assert nav.pose_certain is True
