"""Canonical-artifact guards for sim validation scripts (native_sim 442ab93f, model e8511723; model was 1166bfc5 until batch-6 P1)."""
import hashlib, os
from pathlib import Path

# Override for a different build under test: ECHOMAZE_NATIVE_BIN (path) + ECHOMAZE_NATIVE_SHA (full hash or >=12-char prefix).
NATIVE_WANT = os.environ.get('ECHOMAZE_NATIVE_SHA', '442ab93f88e3d7c76ee8081d07cec90522500dac8187262802dd493ab279fd24')
# Re-pinned 2026-11-20 (batch-6 RCA P1: sonar <min> 0.001, 3 mm origin inset, visibility mask). Previous pin: 1166bfc53051b4a1...
MODEL_WANT = 'e8511723a8855aa5ef0921aa91ca6569fea983e1443ecd4e7c6fc9ba785b3224'
HERE = Path(__file__).resolve().parent
DEFAULT_BIN = str(HERE / 'artifacts' / 'native_sim-442ab93f')
DEFAULT_OUT = str(HERE / 'raw' / 'canonical_442ab93f')
MODEL = HERE.parent / 'models' / 'echomaze_robot' / 'model.sdf'

def native_bin():
    return os.environ.get('ECHOMAZE_NATIVE_BIN', DEFAULT_BIN)

def out_dir():
    p = Path(os.environ.get('ECHOMAZE_OUT_DIR', DEFAULT_OUT))
    p.mkdir(parents=True, exist_ok=True)
    return p

def _sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()

def assert_native_pid(pid):
    got = _sha(f'/proc/{pid}/exe')
    print(f'[canon] native_sim PID {pid} /proc/exe sha256 {got}')
    if len(NATIVE_WANT) < 12 or not got.startswith(NATIVE_WANT):
        raise SystemExit(f'[canon] REFUSING: native_sim exe hash {got} != expected {NATIVE_WANT}')

def assert_model():
    got = _sha(MODEL)
    print(f'[canon] model.sdf sha256 {got}')
    if got != MODEL_WANT:
        raise SystemExit(f'[canon] REFUSING: model hash {got} != {MODEL_WANT}')
