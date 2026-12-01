"""Offline tests of the firmware-link capture (frame description, per-trial summary, adapter sonar trace window)."""
import json
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'diagnostics'))
sys.path.insert(0, str(HERE.parents[2] / 'protocol'))
os.environ.setdefault('ECHOMAZE_OUT_DIR', '/tmp/echomaze_fw_capture_test')

import fw_capture as fc  # noqa: E402
from echomaze_proto.codec import StreamParser, decode_frame, encode_frame  # noqa: E402
from echomaze_proto.constants import ErrorCode, FaultFlag, MsgId, PrimitiveFailReason, PrimitiveType, RobotState  # noqa: E402
from echomaze_proto.messages import (CellObsMsg, CmdPrimitiveMsg, CmdWheelsMsg, ErrorMsg, LogMsg, PrimitiveDoneMsg,  # noqa: E402
                                     PrimitiveFailedMsg, TelemetryMsg)
from echomaze_sim.sonar_emulator import FirmwareTimedSonarEmulator  # noqa: E402


def roundtrip(msg, seq=7):
    p = StreamParser()
    frames = list(p.feed(encode_frame(msg, seq)))
    assert len(frames) == 1
    _, out, mid, _ = decode_frame(frames[0])
    return mid, out


def test_describe_frame_uses_symbolic_names_and_front_validity():
    mid, m = roundtrip(TelemetryMsg(front_range_mm=0xFFFF, left_range_mm=120, right_range_mm=130, state=RobotState.FAULT_LINK,
                                    fault_flags=int(FaultFlag.LINK_TIMEOUT) | int(FaultFlag.OBSTACLE)))
    d = fc.describe_frame(mid, m)
    assert d['id'] == 'TELEMETRY' and d['front_valid'] is False and d['front'] == 0xFFFF
    assert d['state'] == 'FAULT_LINK' and d['faults'] == ['LINK_TIMEOUT', 'OBSTACLE']
    mid, m = roundtrip(TelemetryMsg(front_range_mm=215))
    assert fc.describe_frame(mid, m)['front_valid'] is True
    mid, m = roundtrip(ErrorMsg(ref_msg_id=int(MsgId.CMD_WHEELS), ref_seq=16, error_code=int(ErrorCode.BAD_STATE)))
    assert fc.describe_frame(mid, m) == {'id': 'ERROR', 'ref_msg': 'CMD_WHEELS', 'ref_seq': 16, 'code': 'BAD_STATE'}
    mid, m = roundtrip(PrimitiveFailedMsg(request_id=9, primitive_type=int(PrimitiveType.FWD_CELL), reason=int(PrimitiveFailReason.OBSTACLE_BLOCKED)))
    assert fc.describe_frame(mid, m) == {'id': 'PRIMITIVE_FAILED', 'request_id': 9, 'primitive': 'FWD_CELL', 'reason': 'OBSTACLE_BLOCKED'}
    mid, m = roundtrip(PrimitiveDoneMsg(request_id=3, primitive_type=int(PrimitiveType.TURN_L90), ticks_traveled=503))
    assert fc.describe_frame(mid, m)['primitive'] == 'TURN_L90'
    mid, m = roundtrip(LogMsg(level=2, text='low battery'))
    assert fc.describe_frame(mid, m)['text'] == 'low battery'
    mid, m = roundtrip(CellObsMsg(cell_x=1, cell_y=2, heading=3, walls=21))
    assert fc.describe_frame(mid, m)['walls'] == 21


def test_summary_resolves_errors_to_the_command_that_caused_them_and_lists_results(tmp_path):
    cap = fc.FwCapture('t_summary', tmp_path)
    t0 = time.monotonic()
    cap.on_send(40, CmdWheelsMsg(left=150, right=150, ttl_ms=500), conn=1)
    cap.on_send(41, CmdPrimitiveMsg(request_id=82, primitive_type=int(PrimitiveType.STOP), param=0), conn=1)
    for t in (RobotState.ARMED, RobotState.ARMED, RobotState.FAULT_LINK):
        cap.on_frame(*roundtrip(TelemetryMsg(front_range_mm=300, state=int(t), fault_flags=1 if t == RobotState.FAULT_LINK else 0)), conn=1)
    cap.on_frame(*roundtrip(ErrorMsg(ref_msg_id=int(MsgId.CMD_PRIMITIVE), ref_seq=41, error_code=int(ErrorCode.BAD_STATE))), conn=1)
    cap.on_frame(*roundtrip(PrimitiveFailedMsg(request_id=81, primitive_type=1, reason=int(PrimitiveFailReason.LINK_LOST))), conn=1)
    cap.on_decode_error(ValueError('bad crc'), b'\x01\x02', conn=1)
    s = cap.summary(t0 - 0.01, time.monotonic() + 0.01)
    assert s['errors'][0]['code'] == 'BAD_STATE' and s['errors'][0]['sent']['primitive'] == 'STOP'
    assert s['primitive_results'][0]['reason'] == 'LINK_LOST'
    assert s['fault_flags_seen'] == ['LINK_TIMEOUT'] and [x[1] for x in s['state_changes']] == ['ARMED', 'FAULT_LINK']
    assert s['decode_errors'] == 1 and s['telemetry_count'] == 3 and len(s['front_telemetry_(t_rel,wire_mm,state)']) == 3
    # persisted as JSONL, one object per line
    rows = [json.loads(l) for l in (tmp_path / 'fwlog_t_summary.jsonl').read_text().splitlines()]
    assert {r['id'] for r in rows} >= {'CMD_WHEELS', 'CMD_PRIMITIVE', 'TELEMETRY', 'ERROR', 'PRIMITIVE_FAILED', 'DECODE_ERROR'}
    # window excludes older rows
    assert cap.summary(time.monotonic() + 1, time.monotonic() + 2)['telemetry_count'] == 0


def test_disabled_capture_records_nothing(tmp_path, monkeypatch):
    monkeypatch.setenv('ECHOMAZE_FW_CAPTURE', '0')
    cap = fc.FwCapture('off', tmp_path)
    cap.on_frame(*roundtrip(TelemetryMsg()))
    assert cap.summary(0, time.monotonic() + 1)['telemetry_count'] == 0 and not list(tmp_path.glob('fwlog_*'))


def test_emulator_trace_has_raw_post_fault_median_and_generation():
    rows = []
    emu = FirmwareTimedSonarEmulator()
    emu.trace_cb = rows.append
    emu.set_front_priority(True)
    for s in ('front', 'left', 'right'):
        emu.update_raw_range(s, 0.5, now=0.0)
    t = 0.0
    while t < 0.5:
        emu.step(t); t += 0.001
    fronts = [r for r in rows if r['sensor'] == 'front']
    assert len(fronts) >= 4 and all(r['raw_mm'] == 500 and r['post_fault_mm'] == 500 and r['valid'] for r in fronts)
    assert [r['gen'] for r in fronts] == list(range(1, len(fronts) + 1)) and fronts[-1]['filtered_mm'] == 500 and fronts[-1]['front_priority']
    emu.blackout.start(0.5, 300.0)
    while t < 0.9:
        emu.step(t); t += 0.001
    blind = [r for r in rows if r['sensor'] == 'front' and r['blackout']]
    assert blind and all(not r['valid'] and r['post_fault_mm'] is None and r['raw_mm'] == 500 and r['wire_mm'] == -1 for r in blind)
    assert blind[0]['gen'] == fronts[-1]['gen']          # blind slots never advance the generation


def test_adapter_front_window_reads_the_jsonl_trace_by_monotonic_window(tmp_path):
    off = time.time() - time.monotonic()
    f = tmp_path / 'trace.jsonl'
    t = time.monotonic()
    rows = [{'sensor': 'front', 'te': t + off + 0.1, 'raw_mm': 300, 'post_fault_mm': 301, 'valid': True, 'filtered_mm': 300, 'gen': 5},
            {'sensor': 'left', 'te': t + off + 0.1, 'raw_mm': 100, 'post_fault_mm': 100, 'valid': True, 'filtered_mm': 100, 'gen': 2},
            {'sensor': 'front', 'te': t + off + 5.0, 'raw_mm': 200, 'post_fault_mm': 200, 'valid': True, 'filtered_mm': 200, 'gen': 6}]
    f.write_text('\n'.join(json.dumps(r) for r in rows) + '\nnot json\n')
    out = fc.adapter_front_window(str(f), t, t + 1.0)
    assert out == [(0.1, 300, 301, True, 300, 5)]


# ---- the three runner client classes against a fake firmware (no ports 5000/6000 touched: create_connection is redirected) ----
import socket as _socket  # noqa: E402
import threading  # noqa: E402

from echomaze_proto.messages import ArmMsg, HelloAckMsg, HelloMsg  # noqa: E402


class FakeFirmware:
    def __init__(self):
        self.srv = _socket.socket(); self.srv.bind(('127.0.0.1', 0)); self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        conn, _ = self.srv.accept(); conn.settimeout(0.02)
        p = StreamParser(); seq = 0; state = int(RobotState.DISARMED); last = 0; n = 0
        while not self.stop:
            try:
                for f in p.feed(conn.recv(4096) or b''):
                    rseq, msg, mid, _ = decode_frame(f)
                    if mid == MsgId.HELLO:
                        conn.sendall(encode_frame(HelloAckMsg(), seq)); seq += 1
                    elif mid == MsgId.ARM:
                        state = int(RobotState.ARMED)
                    elif mid == MsgId.CMD_WHEELS:
                        conn.sendall(encode_frame(ErrorMsg(ref_msg_id=int(MsgId.CMD_WHEELS), ref_seq=rseq, error_code=int(ErrorCode.BAD_STATE)), seq)); seq += 1
                    elif mid == MsgId.CMD_PRIMITIVE:
                        conn.sendall(encode_frame(PrimitiveFailedMsg(request_id=msg.request_id, primitive_type=msg.primitive_type,
                                                                     reason=int(PrimitiveFailReason.OBSTACLE_BLOCKED)), seq)); seq += 1
            except _socket.timeout:
                pass
            except OSError:
                return
            if time.monotonic() - last > 0.01:
                last = time.monotonic(); n += 1
                try:
                    conn.sendall(encode_frame(TelemetryMsg(front_range_mm=0xFFFF if n % 2 else 250, state=state), seq)); seq += 1
                except OSError:
                    return


def _redirect(monkeypatch, port):
    real = _socket.create_connection
    monkeypatch.setattr(_socket, 'create_connection', lambda addr, timeout=None, **kw: real(('127.0.0.1', port), timeout=timeout))


def _check(cap, t0, send_wheels, send_prim):
    time.sleep(0.2)
    s = cap.summary(t0, time.monotonic())
    assert s['telemetry_count'] > 5
    assert {x for _, x, _ in s['front_telemetry_(t_rel,wire_mm,state)']} == {250, 0xFFFF}
    assert any(e['code'] == 'BAD_STATE' and e['sent']['id'] == 'CMD_WHEELS' for e in s['errors'])
    assert s['primitive_results'] and s['primitive_results'][0]['reason'] == 'OBSTACLE_BLOCKED'
    assert s['decode_errors'] == 0


def test_bc_final_client_captures_errors_primitive_results_and_front_values(monkeypatch):
    import run_suite_bc_final as bc
    fw = FakeFirmware(); _redirect(monkeypatch, fw.port)
    monkeypatch.setattr(fc, 'default_label', lambda: 'unit_bc')
    t0 = time.monotonic()
    c = bc.Client(arm=True)
    c._send(CmdWheelsMsg(left=100, right=100, ttl_ms=300)); c._send(CmdPrimitiveMsg(request_id=5, primitive_type=1, param=1))
    c.sleep(0.3); _check(c.cap, t0, True, True); c.close(); fw.stop = True


def test_corridor_linkclient_no_longer_swallows_error_frames(monkeypatch):
    import run_corridor_suite as rc
    fw = FakeFirmware(); _redirect(monkeypatch, fw.port)
    monkeypatch.setattr(fc, 'default_label', lambda: 'unit_corridor')
    t0 = time.monotonic()
    c = rc.LinkClient()
    c._send(CmdWheelsMsg(left=100, right=100, ttl_ms=300)); c._send(CmdPrimitiveMsg(request_id=5, primitive_type=1, param=1))
    for _ in range(30): c.drain(0.01)
    _check(c.cap, t0, True, True); c.close(); fw.stop = True


def test_firmware_client_of_trace_first_pivot_captures_too_and_adds_fw_to_primitive_records(monkeypatch):
    import trace_first_pivot as tp

    class StubPose:
        def wait_latest(self, timeout=5.0): return {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        def rtf(self, a, b): return 1.0
    fw = FakeFirmware()
    monkeypatch.setattr(fc, 'default_label', lambda: 'unit_pivot')
    t0 = time.monotonic()
    c = tp.FirmwareClient(StubPose(), port=fw.port)
    c._send(CmdWheelsMsg(left=100, right=100, ttl_ms=300))
    rec = c.primitive(5, PrimitiveType.FWD_CELL, 1, 'unit')
    assert rec['event'] == 'PrimitiveFailedMsg' and rec['reason'] == 1
    assert rec['fw']['primitive_results'][0]['reason'] == 'OBSTACLE_BLOCKED' and rec['fw']['telemetry_count'] > 3
    assert 'adapter_front_(t_rel,raw,post_fault,valid,median,gen)' in rec
    _check(c.cap, t0, True, True); fw.stop = True


def test_unknown_message_and_describe_errors_never_break_capture(tmp_path):
    cap = fc.FwCapture('t_robust', tmp_path)
    cap.on_frame(0x7E, None)                         # unregistered id
    cap.on_frame(int(MsgId.TELEMETRY), object())     # wrong object type -> describe_error row, no exception
    ids = [r['id'] for r in cap.window(0, time.monotonic() + 1)]
    assert len(ids) == 2 and cap.window(0, time.monotonic() + 1)[0].get('unknown_message')
    assert cap.window(0, time.monotonic() + 1)[1].get('describe_error')
