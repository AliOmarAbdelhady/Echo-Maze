"""Brain-side graze gate (fix 3, 2026-11-17): a side WALL bit whose raw side range is above
side_graze_max_mm (default 170 mm, matching the firmware's SIDE_GRAZE_UNKNOWN_MM) is a
corner-post graze from beyond this cell's edge and must record NO evidence (browser soak
s11: wrong WALL at H(3,0) with lateral slip x=0.185 m; ref: sensor-aiming/graze practice
https://micromouseonline.com/2011/01/10/pointing-the-sensors)."""
import time

import pytest

import test_brain_node_modes as m
from echomaze_brain.core.maze_generator import generate_perfect_maze
from echomaze_interfaces.msg import CellObs


@pytest.fixture
def make():
    hs = []

    def _make():
        gt = generate_perfect_maze(4, 4, seed=5)
        h = m.Harness(gt, 4, 4)
        hs.append(h)
        return h
    yield _make
    for h in hs:
        h.close()


def _obs(h, walls_bits):
    msg = CellObs()
    msg.walls = walls_bits
    h.brain._latest_obs = None
    h.brain._on_cell_obs(msg)
    return h.brain._latest_obs


def _seed_side(h, rel, mm, n=3, age_s=0.0):
    now = time.monotonic() - age_s
    with h.brain._range_lock:
        h.brain._side_samples[rel] = [(now, float(mm))] * n


def test_graze_side_wall_bit_with_far_raw_range_is_ignored(make):
    h = make()
    _seed_side(h, "L", 205.0)        # corner-post graze geometry: a 180-220 mm echo
    o = _obs(h, 0b001)               # firmware bit says WALL on the left
    assert o.walls["L"] is None      # downgraded to UNKNOWN: no evidence
    assert h.brain.graze_downgrades == 1


def test_real_side_wall_bit_with_close_raw_range_is_kept(make):
    h = make()
    _seed_side(h, "L", 100.0)        # a flank wall of THIS cell: nominal ~100 mm
    _seed_side(h, "R", 165.0)        # heavy lateral slip, still this cell's wall
    o = _obs(h, 0b101)
    assert o.walls["L"] is True and o.walls["R"] is True
    assert h.brain.graze_downgrades == 0


def test_no_side_telemetry_keeps_the_wall_bit(make):
    """No /range/left, /range/right at all (old bridge / benches): the gate must no-op."""
    h = make()
    o = _obs(h, 0b001)
    assert o.walls["L"] is True and h.brain.graze_downgrades == 0


def test_stale_side_samples_do_not_gate(make):
    """Samples older than the 1.2 s window say nothing about this observation: keep the bit."""
    h = make()
    _seed_side(h, "L", 205.0, age_s=5.0)
    o = _obs(h, 0b001)
    assert o.walls["L"] is True and h.brain.graze_downgrades == 0


def test_gate_uses_the_median_of_the_window(make):
    h = make()
    now = time.monotonic()
    with h.brain._range_lock:
        h.brain._side_samples["L"] = [(now, 205.0), (now, 100.0), (now, 205.0), (now, 205.0)]
    o = _obs(h, 0b001)               # median 205 > 170: a graze despite one clean sample
    assert o.walls["L"] is None


def test_gate_threshold_boundary_and_disable(make):
    h = make()
    _seed_side(h, "R", 170.0)        # exactly at the threshold: still this cell's wall
    assert _obs(h, 0b100).walls["R"] is True
    _seed_side(h, "R", 171.0)        # just above: a graze
    assert _obs(h, 0b100).walls["R"] is None
    h.brain.side_graze_max_mm = 0.0  # explicit opt-out
    assert _obs(h, 0b100).walls["R"] is True


def test_graze_downgrades_surfaced_in_maze_state(make):
    h = make()
    _seed_side(h, "L", 205.0)
    _obs(h, 0b001)
    time.sleep(0.8)                  # the state timer publishes at 2 Hz
    assert any(s.get("graze_downgrades") == 1 for s in h.states)
