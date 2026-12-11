"""The real-car stack must report source=REAL_HARDWARE, never the SIMULATION default."""
from echomaze_ui_bridge import server


def test_default_source_is_simulation(monkeypatch):
    monkeypatch.delenv("ECHOMAZE_SOURCE", raising=False)
    assert server.initial_source() == "SIMULATION"


def test_car_stack_env_labels_real_hardware(monkeypatch):
    monkeypatch.setenv("ECHOMAZE_SOURCE", "REAL_HARDWARE")
    assert server.initial_source() == "REAL_HARDWARE"
    assert server.BridgeState().source == "REAL_HARDWARE"


def test_unknown_value_falls_back_to_simulation(monkeypatch):
    monkeypatch.setenv("ECHOMAZE_SOURCE", "bogus")
    assert server.initial_source() == "SIMULATION"
