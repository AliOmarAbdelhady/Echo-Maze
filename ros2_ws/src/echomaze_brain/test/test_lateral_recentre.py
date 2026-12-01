from echomaze_brain.core.pose_uncertainty import lateral_offset_mm


def test_replay_559606_one_side_open_is_explained_correctly():
    # L=222 (adjacent left wall), R=351 (right side open, wall one pitch away): ~120 mm RIGHT of centre.
    d, side = lateral_offset_mm(222, 351, 100)
    assert 110 <= d <= 125
    assert side == "L"


def test_both_adjacent_walls_offset():
    d, side = lateral_offset_mm(160, 40, 100, left_wall=True, right_wall=True)
    assert d == 60.0 and side == "L"   # F1 (REVIEW-SCAN-FIXES): turn toward the wall with more clearance


def test_small_offset_is_not_actionable():
    assert lateral_offset_mm(100, 101, 100) is None


def test_single_mapped_wall_estimates_offset():
    d, side = lateral_offset_mm(None, 180, 100, right_wall=True)
    assert d == -80.0 and side == "R"
    # 300 mm would put the centre 200 mm off, i.e. in the neighbour cell: not an explanation of this pose.
    assert lateral_offset_mm(None, 300, 100, right_wall=True) is None


def test_single_unmapped_echo_is_not_trusted():
    assert lateral_offset_mm(None, 300, 100) is None


def test_far_echoes_are_not_usable():
    assert lateral_offset_mm(451, 900, 100, left_wall=True, right_wall=True) is None


def test_map_open_side_forces_far_explanation():
    # The map says LEFT is OPEN, so L=222 cannot be an adjacent wall -> no consistent pair with R=351.
    assert lateral_offset_mm(222, 351, 100, left_wall=False) is None
