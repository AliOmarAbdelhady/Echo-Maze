#!/usr/bin/env python3
import json
import math
import select
import signal
import socket
import statistics
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

# Add paths
_REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(_REPO / 'protocol'))
sys.path.insert(0, str(_REPO / 'ros2_ws/src/echomaze_sim'))
sys.path.insert(0, str(_REPO / 'ros2_ws/src/echomaze_sim/diagnostics'))

from echomaze_proto.codec import encode_frame, decode_frame, StreamParser
from echomaze_proto.messages import (
    HelloMsg, ArmMsg, HeartbeatMsg, CmdPrimitiveMsg, DisarmMsg,
    PrimitiveDoneMsg, PrimitiveFailedMsg, TelemetryMsg, CellObsMsg
)
from echomaze_proto.constants import MsgId, PrimitiveType
from trace_first_pivot import TopicCapture

CONTAINER = 'echomaze_sim_run'
import canon_verify
import fw_capture
OUT_DIR = canon_verify.out_dir()
canon_verify.assert_model()
PITCH_M = 0.365

def dex(c):
    return subprocess.run(
        ['docker', 'exec', CONTAINER, 'bash', '-lc', 'source /opt/ros/jazzy/setup.bash 2>/dev/null; ' + c],
        capture_output=True, text=True
    ).stdout

def teleport_raw(x, y, yaw=math.pi/2):
    qz = math.sin(yaw / 2)
    qw = math.cos(yaw / 2)
    req = f'name: "echomaze_robot" position {{x: {x} y: {y} z: 0.05}} orientation {{z: {qz} w: {qw}}}'
    out = dex(f'gz service -s /world/echomaze_world/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 --req \'{req}\'')
    if 'data: true' not in out:
        raise RuntimeError(f'teleport FAILED: {out!r}')
    time.sleep(0.4)

class PoseObserver:
    def __init__(self):
        self.lock = threading.Lock()
        self.poses = deque(maxlen=60000)
        self.proc = subprocess.Popen(
            ['docker', 'exec', '-i', CONTAINER, 'bash', '-lc',
             'source /opt/ros/jazzy/setup.bash 2>/dev/null; gz topic -e -t /world/echomaze_world/dynamic_pose/info'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
        )
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        import re
        def parse(b):
            m = re.search(r'pose \{\s*name: "echomaze_robot".*?position \{(.*?)\}.*?orientation \{(.*?)\}', b, re.S)
            if not m: return None
            v = lambda s, k, d=0.0: (lambda q: float(q.group(1)) if q else d)(re.search(r'\b' + k + r':\s*([-+0-9.eE]+)', s))
            return {
                't': time.monotonic(),
                'x': v(m.group(1), 'x'),
                'y': v(m.group(1), 'y'),
                'yaw': 2 * math.atan2(v(m.group(2), 'z'), v(m.group(2), 'w', 1.0))
            }
        cur = []
        for line in self.proc.stdout:
            if line.startswith('header {'):
                if cur:
                    p = parse(''.join(cur))
                    if p:
                        with self.lock: self.poses.append(p)
                cur = [line]
            else:
                cur.append(line)

    def latest(self, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.poses: return dict(self.poses[-1])
            time.sleep(0.01)
        raise RuntimeError('No pose from Gazebo')

    def near(self, t):
        with self.lock:
            return min(self.poses, key=lambda p: abs(p['t'] - t))

    def stop(self):
        self.proc.terminate()

class LinkClient:
    def __init__(self, port=5000):
        self.sock = socket.create_connection(('127.0.0.1', port), timeout=3)
        self.sock.setblocking(False)
        self.parser = StreamParser()
        self.seq = 0
        self.session_start = time.monotonic()
        self.next_hb = self.session_start
        self.state = None
        self.front_range_mm = None
        self.events = deque()
        self.obs = deque()
        self.hello = False
        self.cap = fw_capture.get(fw_capture.default_label()); self.conn = self.cap.new_conn()
        self._send(HelloMsg())
        self._pump_until(lambda: self.hello, 3.0)
        self._send(ArmMsg(session_id=0xAA01))
        self._pump_until(lambda: self.state == 1, 3.0)

    def _send(self, msg):
        self.cap.on_send(self.seq, msg, self.conn)
        self.sock.sendall(encode_frame(msg, self.seq))
        self.seq = (self.seq + 1) & 0xFFFF

    def beat(self):
        now = time.monotonic()
        if now >= self.next_hb:
            self._send(HeartbeatMsg(int((now - self.session_start) * 1000)))
            self.next_hb = now + 0.05

    def drain(self, wait=0.01):
        if not select.select([self.sock], [], [], wait)[0]:
            return []
        try:
            d = self.sock.recv(8192)
        except BlockingIOError:
            return []
        if not d:
            raise EOFError('TCP closed')
        evs = []
        for frame in self.parser.feed(d):
            try:
                _, msg, mid, _ = decode_frame(frame)
                self.cap.on_frame(mid, msg, self.conn)
                if mid == MsgId.HELLO_ACK:
                    self.hello = True
                elif mid == MsgId.TELEMETRY and isinstance(msg, TelemetryMsg):
                    self.state = msg.state
                    self.front_range_mm = msg.front_range_mm
                elif mid == MsgId.CELL_OBS and isinstance(msg, CellObsMsg):
                    self.obs.append(msg)
                elif mid in (MsgId.PRIMITIVE_DONE, MsgId.PRIMITIVE_FAILED):
                    evs.append(msg)
                    self.events.append(msg)
            except Exception as e:
                self.cap.on_decode_error(e, frame, self.conn)   # never swallow a decode failure silently
        return evs

    def _pump_until(self, predicate, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not predicate():
            self.beat()
            self.drain(0.01)
        if not predicate():
            raise TimeoutError('Condition timeout')

    def tele(self, x, y, yaw=math.pi/2):
        self._send(DisarmMsg())
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            self.drain(0.01)
        th = threading.Thread(target=teleport_raw, args=(x, y, yaw))
        th.start()
        while th.is_alive():
            self.drain(0.01)
        self._sess = getattr(self, '_sess', 0) + 1  # unique session per ARM = fresh start
        self._send(ArmMsg(session_id=0xAB00 + self._sess))
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            self.beat()
            self.drain(0.01)

    def run_primitive(self, req_id, p_type, param=0, timeout=10.0, drop_after=None):
        t0 = time.monotonic()
        self._send(CmdPrimitiveMsg(request_id=req_id, primitive_type=p_type, param=param))
        event = None
        while time.monotonic() < t0 + timeout:
            if drop_after is not None and time.monotonic() - t0 >= drop_after:
                return None
            self.beat()
            evs = self.drain(0.01)
            if evs:
                event = evs[0]
                break
        t_settle = time.monotonic() + 0.3
        while time.monotonic() < t_settle:
            self.beat()
            self.drain(0.01)
        return event

    def close(self):
        try:
            self._send(DisarmMsg())
            time.sleep(0.1)
            self.sock.close()
        except Exception:
            pass

def main():
    print('=== Starting Corridor & Diagnostic Test Suite ===')
    sim_bin = canon_verify.native_bin()
    sim_proc = subprocess.Popen([sim_bin, '5000', '6000'],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(0.5)
    canon_verify.assert_native_pid(sim_proc.pid)

    pose_obs = PoseObserver()
    pose_cap = TopicCapture(CONTAINER, '/world/echomaze_world/dynamic_pose/info', OUT_DIR / 'corridor_poses.txt')
    pose_cap.wait_latest()
    fw_capture.set_adapter_trace('corridor')
    time.sleep(1.0)
    client = LinkClient()

    results = {
        'wall_stop_x1': [],
        'wall_stop_x3': [],
        'sonar_truth': [],
        'offset_centring': None,
        'noise_run': [],
        'link_loss': {}
    }

    try:
        # 1. Wall Stops x1 (10 trials) in Corridor 1 (x=2.0, target y=0.365)
        print('\n--- 1. Testing Wall Stops x1 (10 trials, gate centre +-10 mm) ---')
        for i in range(10):
            # wall-gated stop uses wall-clock-timed approach: retry (max 3) while window RTF < 0.98; record all attempts
            for attempt in range(3):
                client.tele(2.0, 0.0, math.pi/2)
                h0 = time.monotonic()
                ev = client.run_primitive(100 + i * 10 + attempt, PrimitiveType.FWD_CELL, 1, timeout=8.0)
                rtf = pose_cap.rtf(h0, time.monotonic())
                p = pose_obs.latest()
                centre_err_mm = (p['y'] - PITCH_M) * 1000.0
                passed = (type(ev).__name__ == 'PrimitiveDoneMsg') and (abs(centre_err_mm) <= 10.0)
                rec = {
                    'trial': i + 1, 'attempt': attempt + 1,
                    'event': type(ev).__name__ if ev else None,
                    'final_y': round(p['y'], 4),
                    'centre_error_mm': round(centre_err_mm, 2),
                    'rtf': rtf, 'rtf_clean': (rtf or 0.0) >= 0.98,
                    'passed': passed
                }
                rec['fw'] = client.cap.summary(h0, time.monotonic())
                rec['adapter_front_(t_rel,raw,post_fault,valid,median,gen)'] = fw_capture.adapter_front_window(None, h0, time.monotonic())
                results['wall_stop_x1'].append(rec)
                print(f"  [Wall x1 #{i+1:02d}.{attempt+1}] {rec['event']} err={rec['centre_error_mm']:+.2f} mm rtf={rtf} -> {'PASS' if passed else 'FAIL'}")
                if rec['rtf_clean']:
                    break

        # 2. Wall Stops x3 (10 trials) in Corridor 2 (x=4.0, target y=3*0.365=1.095)
        print('\n--- 2. Testing Wall Stops x3 (10 trials, gate centre +-10 mm) ---')
        for i in range(10):
            for attempt in range(3):
                client.tele(4.0, 0.0, math.pi/2)
                h0 = time.monotonic()
                ev = client.run_primitive(200 + i * 10 + attempt, PrimitiveType.FWD_CELL, 3, timeout=10.0)
                rtf = pose_cap.rtf(h0, time.monotonic())
                p = pose_obs.latest()
                centre_err_mm = (p['y'] - 3 * PITCH_M) * 1000.0
                passed = (type(ev).__name__ == 'PrimitiveDoneMsg') and (abs(centre_err_mm) <= 10.0)
                rec = {
                    'trial': i + 1, 'attempt': attempt + 1,
                    'event': type(ev).__name__ if ev else None,
                    'final_y': round(p['y'], 4),
                    'centre_error_mm': round(centre_err_mm, 2),
                    'rtf': rtf, 'rtf_clean': (rtf or 0.0) >= 0.98,
                    'passed': passed
                }
                rec['fw'] = client.cap.summary(h0, time.monotonic())
                rec['adapter_front_(t_rel,raw,post_fault,valid,median,gen)'] = fw_capture.adapter_front_window(None, h0, time.monotonic())
                results['wall_stop_x3'].append(rec)
                print(f"  [Wall x3 #{i+1:02d}.{attempt+1}] {rec['event']} err={rec['centre_error_mm']:+.2f} mm rtf={rtf} -> {'PASS' if passed else 'FAIL'}")
                if rec['rtf_clean']:
                    break

        # 3. Sonar Truth Checks at 50, 100, 200, 300 mm (gate <= 20 mm)
        print('\n--- 3. Testing Front Sonar Truth (50, 100, 200, 300 mm, gate <= 20 mm) ---')
        inner_wall_y = 0.540
        SONAR_X_M = 0.125  # front_sonar pose x in model.sdf (sonar origin ahead of base_link centre)
        for d_target in (50, 100, 200, 300):
            # Place the robot so the SONAR ORIGIN is d_target from the wall's inner face, then judge the
            # reading against the truth recomputed from the measured Gazebo pose (not an assumed inset).
            y_pos = inner_wall_y - SONAR_X_M - (d_target / 1000.0)
            client.tele(2.0, y_pos, math.pi/2)
            readings = []
            t_end = time.monotonic() + 1.5
            while time.monotonic() < t_end:
                client.beat()
                client.drain(0.03)
                if client.front_range_mm and 20 <= client.front_range_mm <= 4000:
                    readings.append(client.front_range_mm)
            p_now = pose_obs.latest()
            truth_mm = (inner_wall_y - (p_now['y'] + SONAR_X_M)) * 1000.0
            med = statistics.median(readings) if readings else None
            err = med - truth_mm if med is not None else None
            passed = (err is not None) and (abs(err) <= 20.0)
            rec = {
                'target_mm': d_target,
                'truth_mm': round(truth_mm, 2),
                'n_samples': len(readings),
                'median_mm': med,
                'error_mm': round(err, 2) if err is not None else None,
                'passed': passed
            }
            results['sonar_truth'].append(rec)
            print(f"  [Sonar {d_target} mm] truth={rec['truth_mm']} mm n={rec['n_samples']}, median={rec['median_mm']} mm, err={rec['error_mm']} mm -> {'PASS' if passed else 'FAIL'}")

        # 4. Offset 50 mm Corridor / 950 mm false-blocker and 3-cell centring
        print('\n--- 4. Testing +50 mm Lateral Offset Corridor / 950 mm False-Blocker ---')
        # In open corridor (x=0.0), place robot with +50 mm lateral offset (x=0.05, y=0.0)
        t_off0 = time.monotonic()
        client.tele(0.05, 0.0, math.pi/2)
        # Check front sonar reading before move
        t_end = time.monotonic() + 0.5
        front_telems = []
        while time.monotonic() < t_end:
            client.beat()
            client.drain(0.02)
            if client.front_range_mm:
                front_telems.append(client.front_range_mm)
        p_start = pose_obs.latest()
        ev = client.run_primitive(300, PrimitiveType.FWD_CELL, 3, timeout=10.0)
        p_end = pose_obs.latest()
        blocked = (type(ev).__name__ == 'PrimitiveFailedMsg')
        results['offset_centring'] = {
            'event': type(ev).__name__ if ev else None,
            'front_telems_before': front_telems[:5],
            'start_x_mm': round(p_start['x'] * 1000.0, 2),
            'start_y_mm': round(p_start['y'] * 1000.0, 2),
            'end_x_mm': round(p_end['x'] * 1000.0, 2),
            'end_y_mm': round(p_end['y'] * 1000.0, 2),
            'false_blocker_avoided': not blocked,
        }
        results['offset_centring']['fw'] = client.cap.summary(t_off0, time.monotonic())
        print(f"  [Offset +50mm Check] {results['offset_centring']['event']} false_blocker_avoided={not blocked}, start_x={results['offset_centring']['start_x_mm']} mm, end_x={results['offset_centring']['end_x_mm']} mm")

        # 5. Relevant Noise Injection Run (20 mm Gaussian sigma, 25% dropout)
        print('\n--- 5. Testing Noise Injection (20 mm sigma, 25% dropout on all sonars) ---')
        for sensor in ('front', 'left', 'right'):
            for name, val in (('noise_sigma_m', '0.02'), ('dropout_probability', '0.25')):
                dex(f'ros2 param set /sim_adapter_node sonar.{sensor}.{name} {val}')
        
        # Run 10x FWD x1 approaches to the known end wall in Corridor 1
        for i in range(10):
            client.tele(2.0, 0.0, math.pi/2)
            h_n0 = time.monotonic()
            ev = client.run_primitive(400 + i, PrimitiveType.FWD_CELL, 1, timeout=8.0)
            # Drain for CELL_OBS
            t_end = time.monotonic() + 0.8
            while time.monotonic() < t_end:
                client.beat()
                client.drain(0.02)
            obs = client.obs[-1] if client.obs else None
            rec = {
                'trial': i + 1,
                'event': type(ev).__name__ if ev else None,
                'walls': obs.walls if obs else None,
                'conf': [obs.confidence_left, obs.confidence_front, obs.confidence_right] if obs else None,
            }
            rec['fw'] = client.cap.summary(h_n0, time.monotonic())
            results['noise_run'].append(rec)
            print(f"  [Noise FWD #{i+1:02d}] {rec['event']} walls={rec['walls']} conf={rec['conf']}")

        # Reset noise parameters to 0
        for sensor in ('front', 'left', 'right'):
            for name, val in (('noise_sigma_m', '0.0'), ('dropout_probability', '0.0')):
                dex(f'ros2 param set /sim_adapter_node sonar.{sensor}.{name} {val}')

        # 6. Link Loss Stop <= 350 ms Coverage
        print('\n--- 6. Testing Link Loss Stop (<= 350 ms coverage) ---')
        # We test both TCP closed and heartbeats silent mid-FWD and mid-TURN
        for kind, p_type, p_param in [('FWD', PrimitiveType.FWD_CELL, 3), ('TURN', PrimitiveType.TURN_180, 0)]:
            client.tele(0.0, 0.0, math.pi/2)
            # Run primitive with drop_after=0.35s
            client.run_primitive(500, p_type, p_param, drop_after=0.35)
            t_drop = time.monotonic()
            p0 = pose_obs.latest()
            # Abruptly close socket
            client.sock.close()
            time.sleep(2.0)
            
            def get_travel(dt):
                p = pose_obs.near(t_drop + dt)
                dist_mm = 1000.0 * math.hypot(p['x'] - p0['x'], p['y'] - p0['y'])
                deg = abs(math.degrees(wrap(p['yaw'] - p0['yaw'])))
                return round(dist_mm, 2), round(deg, 2)
            
            t_slice = [0.05, 0.10, 0.15, 0.20, 0.25, 0.35, 1.0, 2.0]
            trace = {str(dt): get_travel(dt) for dt in t_slice}
            # Stopped if motion at 0.35s is within 2mm of motion at 2.0s
            stopped_in_350ms = abs(trace['2.0'][0] - trace['0.35'][0]) < 2.0 and abs(trace['2.0'][1] - trace['0.35'][1]) < 1.0
            results['link_loss'][kind] = {
                'trace': trace,
                'stopped_in_350ms': stopped_in_350ms
            }
            print(f"  [Link Drop {kind}] stopped_within_350ms={stopped_in_350ms}: travel @ 0.35s: {trace['0.35']}, @ 2.0s: {trace['2.0']}")
            # Reconnect client for next trial
            if kind == 'FWD':
                client = LinkClient()

    finally:
        client.close()
        pose_obs.stop()
        pose_cap.stop()
        sim_proc.send_signal(signal.SIGINT)
        try:
            sim_proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            sim_proc.kill()

    out_file = OUT_DIR / 'corridor_suite_results.json'
    with open(out_file, 'w') as f:
        json.dump(results, f, indent=2)
    print(f'\nCorridor Suite Complete! Saved to {out_file}')

def wrap(rad):
    return (rad + math.pi) % (2 * math.pi) - math.pi

if __name__ == '__main__':
    main()
