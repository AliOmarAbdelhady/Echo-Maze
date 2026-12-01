"""Per-run firmware-link capture: every decoded frame (telemetry incl. the front-sonar wire value, ERROR with names, primitive
results, CELL_OBS, LOG, decode failures) and every command sent (seq, id, fields so ERROR.ref_seq can be resolved), as JSONL
with host monotonic + epoch time, plus helpers to cut a time window into a per-trial summary and to read the adapter-side
sonar trace (raw / post-fault / valid / HAL median / generation per measurement; written by sim_adapter when its parameter
`sonar_trace_path` is set, firmware-timed model only).

Disable with ECHOMAZE_FW_CAPTURE=0.  Files: <ECHOMAZE_OUT_DIR>/fwlog_<label>.jsonl and sonar_trace_<label>.jsonl.
"""
from __future__ import annotations

import json
import os
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Dict, List, Optional

from echomaze_proto.constants import ErrorCode, FaultFlag, MsgId, PrimitiveFailReason, PrimitiveType, RobotState

INVALID_WIRE = (0xFFFF, 65535, -1)
_INSTANCES: Dict[str, 'FwCapture'] = {}
ADAPTER_TRACE: Optional[str] = None   # set by set_adapter_trace(); read by the runners' per-trial summaries


def default_label() -> str:
    import sys
    return Path(sys.argv[0]).stem or 'run'


def _name(enum_cls, value) -> str:
    try:
        return enum_cls(value).name
    except Exception:
        return f'?{value}'


def fault_names(flags: int) -> List[str]:
    return [f.name for f in FaultFlag if flags & int(f)]


def _msg_fields(msg) -> Dict[str, Any]:
    return {k: v for k, v in vars(msg).items() if not k.startswith('_') and isinstance(v, (int, float, str, bool))}


def describe_frame(mid: int, msg) -> Dict[str, Any]:
    """Pure function (unit-tested): decoded frame -> JSON-able record with symbolic names."""
    rec: Dict[str, Any] = {'id': _name(MsgId, mid)}
    if msg is None:
        rec['unknown_message'] = True      # unregistered msg id: keep the fact, never crash the run
        return rec
    if mid == MsgId.TELEMETRY:
        rec.update(t_ms=msg.t_ms, front=msg.front_range_mm, left=msg.left_range_mm, right=msg.right_range_mm,
                   front_valid=msg.front_range_mm not in INVALID_WIRE, state=_name(RobotState, msg.state),
                   faults=fault_names(msg.fault_flags), yaw=msg.yaw, gyro_z=msg.gyro_z, battery_mv=msg.battery_mv)
    elif mid == MsgId.ERROR:
        rec.update(ref_msg=_name(MsgId, msg.ref_msg_id), ref_seq=msg.ref_seq, code=_name(ErrorCode, msg.error_code))
    elif mid == MsgId.PRIMITIVE_FAILED:
        rec.update(request_id=msg.request_id, primitive=_name(PrimitiveType, msg.primitive_type), reason=_name(PrimitiveFailReason, msg.reason))
    elif mid == MsgId.PRIMITIVE_DONE:
        rec.update(request_id=msg.request_id, primitive=_name(PrimitiveType, msg.primitive_type), ticks=msg.ticks_traveled)
    elif mid == MsgId.CELL_OBS:
        rec.update(_msg_fields(msg))
    elif mid == MsgId.LOG:
        rec.update(level=msg.level, text=msg.text)
    elif mid == MsgId.HELLO_ACK:
        rec.update(_msg_fields(msg))
    return rec


class FwCapture:
    def __init__(self, label: str, out_dir: Optional[Path] = None):
        self.label = label
        self.enabled = os.environ.get('ECHOMAZE_FW_CAPTURE', '1') != '0'
        self.lock = threading.Lock()
        self.rows: deque = deque(maxlen=2_000_000)
        self.file = None
        self.conn_counter = 0
        if self.enabled and out_dir is not None:
            out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
            self.file = open(out_dir / f'fwlog_{label}.jsonl', 'a', buffering=1)

    def new_conn(self) -> int:
        with self.lock:
            self.conn_counter += 1
            return self.conn_counter

    def _emit(self, rec: Dict[str, Any]) -> None:
        rec['tm'] = round(time.monotonic(), 4)
        rec['te'] = round(time.time(), 4)
        with self.lock:
            self.rows.append(rec)
            if self.file:
                self.file.write(json.dumps(rec, separators=(',', ':')) + '\n')

    def on_frame(self, mid: int, msg, conn: int = 0) -> None:
        if self.enabled:
            try:
                rec = describe_frame(int(mid), msg)
            except Exception as e:     # capture must never break a validation run
                rec = {'id': _name(MsgId, mid), 'describe_error': repr(e)}
            rec['dir'] = 'rx'; rec['conn'] = conn
            self._emit(rec)

    def on_decode_error(self, err: BaseException, frame: bytes = b'', conn: int = 0) -> None:
        if self.enabled:
            self._emit({'dir': 'rx', 'id': 'DECODE_ERROR', 'error': repr(err), 'frame_hex': bytes(frame)[:48].hex(), 'conn': conn})

    def on_send(self, seq: int, msg, conn: int = 0) -> None:
        if self.enabled:
            mid = getattr(msg, 'MSG_ID', None)
            rec = {'dir': 'tx', 'id': _name(MsgId, mid) if mid is not None else type(msg).__name__, 'seq': seq, 'conn': conn}
            if mid in (MsgId.CMD_PRIMITIVE, MsgId.CMD_WHEELS, MsgId.ARM):
                rec['fields'] = _msg_fields(msg)
            if mid == MsgId.CMD_PRIMITIVE:
                rec['primitive'] = _name(PrimitiveType, msg.primitive_type)
            if mid != MsgId.HEARTBEAT:     # heartbeats would dominate the file; their absence/presence is implied by the rx stream
                self._emit(rec)

    # ---- windows ------------------------------------------------------------------------------------------
    def window(self, t0: float, t1: float) -> List[Dict[str, Any]]:
        with self.lock:
            return [r for r in self.rows if t0 <= r['tm'] <= t1]

    def summary(self, t0: float, t1: float) -> Dict[str, Any]:
        rows = self.window(t0, t1)
        tel = [r for r in rows if r.get('id') == 'TELEMETRY']
        sent = {r['seq']: r for r in rows if r.get('dir') == 'tx'}
        errors = []
        for r in rows:
            if r.get('id') == 'ERROR':
                e = {k: r[k] for k in ('ref_msg', 'ref_seq', 'code')}; e['t_rel'] = round(r['tm'] - t0, 3)
                if r['ref_seq'] in sent: e['sent'] = {k: sent[r['ref_seq']].get(k) for k in ('id', 'primitive', 'fields')}
                errors.append(e)
        prims = [{'t_rel': round(r['tm'] - t0, 3), **{k: r[k] for k in r if k in ('id', 'request_id', 'primitive', 'reason', 'ticks')}}
                 for r in rows if r.get('id') in ('PRIMITIVE_DONE', 'PRIMITIVE_FAILED')]
        faults = sorted({f for r in tel for f in r['faults']})
        states = []
        for r in tel:
            if not states or states[-1][1] != r['state']: states.append((round(r['tm'] - t0, 3), r['state']))
        return {'errors': errors, 'primitive_results': prims, 'fault_flags_seen': faults, 'state_changes': states,
                'cell_obs': [{**{k: r[k] for k in r if k not in ('tm', 'te', 'dir', 'conn')}, 't_rel': round(r['tm'] - t0, 3)} for r in rows if r.get('id') == 'CELL_OBS'],
                'logs': [r.get('text') for r in rows if r.get('id') == 'LOG'], 'decode_errors': sum(1 for r in rows if r.get('id') == 'DECODE_ERROR'),
                'front_telemetry_(t_rel,wire_mm,state)': [(round(r['tm'] - t0, 3), r['front'], r['state']) for r in tel],
                'telemetry_count': len(tel)}


def get(label: str) -> FwCapture:
    """Process-wide capture for a runner (label = script name)."""
    if label not in _INSTANCES:
        try:
            import canon_verify
            out = canon_verify.out_dir()
        except Exception:
            out = None
        _INSTANCES[label] = FwCapture(label, out)
    return _INSTANCES[label]


# ---- adapter-side sonar trace ---------------------------------------------------------------------------------
def set_adapter_trace(label: str, container: str = 'echomaze_sim_run') -> Optional[str]:
    """Point the live sim_adapter's `sonar_trace_path` at <out>/sonar_trace_<label>.jsonl (path as seen in the container)."""
    import canon_verify
    host = Path(canon_verify.out_dir()) / f'sonar_trace_{label}.jsonl'
    ws = Path(os.environ.get('ECHOMAZE_ROOT', Path(__file__).resolve().parents[4]))
    try:
        cpath = '/workspace/' + str(host.relative_to(ws))
    except ValueError:
        return None
    r = subprocess.run(['docker', 'exec', container, 'bash', '-lc',
                        f'source /opt/ros/jazzy/setup.bash 2>/dev/null; ros2 param set /sim_adapter_node sonar_trace_path {cpath} 2>&1'],
                       capture_output=True, text=True, timeout=30)
    ok = 'successful' in r.stdout
    global ADAPTER_TRACE
    ADAPTER_TRACE = str(host) if ok else None
    print(f'[fw_capture] adapter sonar trace -> {host} ({"ok" if ok else "NOT SET: " + r.stdout.strip()[:120]})', flush=True)
    return str(host) if ok else None


def read_adapter_trace(path: str, te0: float, te1: float, sensor: str = 'front') -> List[Dict[str, Any]]:
    """Adapter trace rows (epoch times) in [te0, te1]."""
    out = []
    try:
        with open(path) as f:
            for line in f:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get('sensor') == sensor and te0 <= r['te'] <= te1:
                    out.append(r)
    except OSError:
        pass
    return out


def adapter_front_window(path: Optional[str], t0_mono: float, t1_mono: float) -> List[Any]:
    path = path or ADAPTER_TRACE
    """Compact per-measurement rows [(t_rel, raw_mm, post_fault_mm, valid, hal_median_mm, gen)] for a monotonic window."""
    if not path:
        return []
    off = time.time() - time.monotonic()
    rows = read_adapter_trace(path, t0_mono + off, t1_mono + off)
    return [(round(r['te'] - off - t0_mono, 3), r['raw_mm'], r['post_fault_mm'], r['valid'], r['filtered_mm'], r['gen']) for r in rows]
