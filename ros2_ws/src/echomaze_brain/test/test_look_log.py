"""P4: every scan look is logged with its raw evidence."""
from echomaze_brain.core.look_log import format_look
from echomaze_brain.core.types import CellObservation


def test_look_line_carries_walls_front_state_and_window():
    obs = CellObservation(walls={"L": True, "F": False, "R": None}, front_state=("echo", 728.0),
                          side_states=(("echo", 93.0), ("blind", None)))
    line = format_look(0x02 | 0x01, obs, since_age_s=0.414, front_samples=7, front_valid=6)
    assert line == ("[SCAN LOOK] fw_walls=0x03 walls L=W F=o R=? front=echo:728mm left=echo:93mm right=blind "
                    "since_age=0.41s front_samples=7 (valid 6)")


def test_look_line_without_sonar_states():
    line = format_look(0, CellObservation(walls={"F": True}), since_age_s=0.0, front_samples=0, front_valid=0)
    assert "front=none" in line and "F=W" in line and "L=?" in line
