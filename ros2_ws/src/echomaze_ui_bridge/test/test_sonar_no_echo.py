"""Real-car regression (2026-12-08): side sonars froze their last value on 'no echo' and the
gateway started with made-up distances (350/420/380 mm) before any sonar frame arrived."""
import math

from echomaze_ui_bridge import server


def test_valid_range_is_reported_in_mm():
    assert server.sonar_mm(0.215, 4.0) == 215


def test_no_echo_is_zero_not_a_frozen_value():
    assert server.sonar_mm(math.inf, 4.0) == 0
    assert server.sonar_mm(4.0, 4.0) == 0
    assert server.sonar_mm(math.nan, 4.0) == 0
    assert server.sonar_mm(0.0, 4.0) == 0


def test_no_fake_distances_before_the_first_frame():
    fresh = server.BridgeState()
    assert (fresh.front_range_mm, fresh.left_range_mm, fresh.right_range_mm) == (0, 0, 0)


def test_node_uses_the_same_rule_for_all_three_sonars():
    import pathlib
    src = (pathlib.Path(server.__file__).with_name("ui_bridge_node.py")).read_text()
    for side in ("front", "left", "right"):
        assert f"state.{side}_range_mm = sonar_mm(msg.range, msg.max_range)" in src
