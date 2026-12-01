"""Static obstacle handling of the Gazebo runners (offline): commanded pose is authoritative, one-time gz-model read-back, contact metric."""
import inspect
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'diagnostics'))
sys.path.insert(0, str(HERE.parents[2] / 'protocol'))
os.environ.setdefault('ECHOMAZE_OUT_DIR', '/tmp/echomaze_static_obst_test')

REAL_SLEEP = time.sleep
import run_suite_bc_final as bc  # noqa: E402
import run_suite_reval_v2 as rv  # noqa: E402

GZ_MODEL_OUT = """Requesting state for world [echomaze_world]...

Model: [9]
  - Name: obstacle_box
  - Pose:
    [1.46 3.5 0.1]
    [0 -0 0]
"""


@pytest.fixture(autouse=True)
def clean(monkeypatch):
    bc.COMMANDED.clear()
    yield
    bc.COMMANDED.clear()


def fake_dex(model_out=GZ_MODEL_OUT, delay=0.0, ok=True):
    def dex(cmd, timeout=20):
        if 'set_pose' in cmd:
            REAL_SLEEP(delay)
            return 'data: true' if ok else ''
        if 'gz model' in cmd:
            return model_out
        raise AssertionError(cmd)
    return dex


def test_parse_model_pose_variants():
    assert bc.parse_model_pose(GZ_MODEL_OUT) == (1.46, 3.5, 0.1)
    assert bc.parse_model_pose("Model: [1]\n  - Name: x\n  - Pose:\n    [-0.5, 2, 1e-1]\n    [0 0 0]\n") == (-0.5, 2.0, 0.1)
    assert bc.parse_model_pose('Model not found') is None


def test_set_pose_records_the_commanded_pose_and_ack_time(monkeypatch):
    monkeypatch.setattr(bc, 'dex', fake_dex(delay=0.05))
    t0 = time.monotonic()
    bc.set_pose('obstacle_box', 1.46, 1.97, 0.10, 0.0)
    c = bc.commanded_pose('obstacle_box')
    assert (c['x'], c['y'], c['z']) == (1.46, 1.97, 0.10) and c['t_send'] >= t0 and c['t'] - c['t_send'] >= 0.05


def test_failed_set_pose_raises_and_records_nothing(monkeypatch):
    monkeypatch.setattr(bc, 'dex', fake_dex(ok=False))
    monkeypatch.setattr(time, 'sleep', lambda s: None)
    with pytest.raises(RuntimeError):
        bc.set_pose('obstacle_box', 1.46, 1.97, 0.10, 0.0)
    assert bc.commanded_pose('obstacle_box') is None


def make_observer():
    o = object.__new__(bc.Observer)
    o.lock = threading.Lock(); o.robot = deque(); o.obst = deque()
    return o


def test_observer_obstacle_queries_come_from_the_commanded_pose_not_the_dynamic_stream(monkeypatch):
    monkeypatch.setattr(bc, 'dex', fake_dex())
    o = make_observer()                                   # the dynamic stream never contains the static model
    with pytest.raises(RuntimeError):
        o.latest('obst')
    bc.set_pose('obstacle_box', 1.46, 1.97, 0.10, 0.0)
    t_ack = bc.commanded_pose('obstacle_box')['t']
    assert o.latest('obst')['y'] == 1.97 and o.at('obst', 0.0)['y'] == 1.97
    assert [p['y'] for p in o.window('obst', t_ack - 1, t_ack + 1)] == [1.97]
    assert o.window('obst', t_ack + 1, t_ack + 2) == []   # appearance time = ack time, outside the window -> not seen yet
    bc.set_pose('obstacle_box', 100.0, 100.0, -10.0, 0.0)  # parked: latest follows the last command
    assert o.latest('obst')['y'] == 100.0


def test_spawn_latency_uses_the_commanded_pose_and_measures_the_call(monkeypatch):
    monkeypatch.setattr(bc, 'dex', fake_dex(delay=0.12))
    monkeypatch.setattr(time, 'sleep', lambda s: REAL_SLEEP(min(s, 0.01)))   # shorten the harness's 0.8 s settle waits
    lat = bc.spawn_latency(make_observer(), n=2)
    assert len(lat) == 2 and all(0.1 <= x <= 0.5 for x in lat), lat


def test_verify_commanded_reports_verified_unverified_and_raises_on_mismatch(monkeypatch):
    monkeypatch.setattr(bc, 'dex', fake_dex())
    r = bc.verify_commanded('obstacle_box')
    assert r['verified'] is True and r['max_err_mm'] <= 1.0 and r['readback'] == [1.46, 3.5, 0.1]
    assert bc.commanded_pose('obstacle_box')['y'] == 100.0            # parked again afterwards
    monkeypatch.setattr(bc, 'dex', fake_dex(model_out='no such model'))
    assert bc.verify_commanded('obstacle_box')['verified'] is None    # reported, commanded pose stays the authority
    monkeypatch.setattr(bc, 'dex', fake_dex(model_out=GZ_MODEL_OUT.replace('3.5', '3.7')))
    with pytest.raises(RuntimeError):
        bc.verify_commanded('obstacle_box')


def test_contact_metric_is_clearance_only():
    assert bc.contact_from_clearance(0.0) and bc.contact_from_clearance(0.5) and bc.contact_from_clearance(-3.0)
    assert not bc.contact_from_clearance(0.6) and not bc.contact_from_clearance(40.0)
    for mod in (bc, rv):
        src = inspect.getsource(mod)
        assert 'pushed' not in src.replace('cannot be pushed', ''), mod.__name__
    assert 'contact_from_clearance' in inspect.getsource(rv.sudden_trial) and 'contact_from_clearance' in inspect.getsource(bc.sudden_obstacle)
