#!/usr/bin/env python3
"""Suite B (previous gaps) and Suite C (new safety behaviour) on the canonical stack.

Canonical artifacts: native_sim 442ab93f (verified via /proc/PID/exe), model.sdf e8511723 (1166bfc5 before batch-6 P1).
Everything is driven ONLY through the firmware protocol (TCP :5000).  Gazebo is touched only to
(a) teleport the robot between trials while DISARMED, (b) spawn/park the obstacle box, (c) set the
sonar fault parameters on sim_adapter_node.  Motors-zero timing comes from the /cmd_vel stream the
adapter publishes to Gazebo (host-timestamped), cross-checked against Gazebo ground-truth poses.

usage: run_suite_bc_final.py {B1|B2|C1|C2|all}
  needs: canon_stack.sh up <open_field.sdf>; native_sim NOT already running on :5000.
"""
import json, math, re, select, signal, socket, statistics, subprocess, sys, threading, time
from collections import deque
from pathlib import Path

_REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(_REPO / 'protocol'))
sys.path.insert(0, str(_REPO / 'ros2_ws/src/echomaze_sim'))
sys.path.insert(0, str(_REPO / 'ros2_ws/src/echomaze_sim/diagnostics'))
import canon_verify
import fw_capture
from echomaze_proto.codec import encode_frame, decode_frame, StreamParser
from echomaze_proto.messages import (HelloMsg, ArmMsg, HeartbeatMsg, CmdPrimitiveMsg, CmdWheelsMsg, DisarmMsg,
                                     PrimitiveDoneMsg, PrimitiveFailedMsg, TelemetryMsg, ErrorMsg, CellObsMsg)
from echomaze_proto.constants import MsgId, PrimitiveType, RobotState

CONTAINER = 'echomaze_sim_run'
OUT = canon_verify.out_dir()
OBSTACLE_HALF_DEPTH = 0.10     # open_field.sdf obstacle_box is 0.20 x 0.20 x 0.20 (checked in main())
CHASSIS_HALF_LEN = 0.125       # chassis 0.25 m long, robot faces +y at yaw 90 deg
START = (1.46, 1.46)
PARK = (100.0, 100.0, -10.0)
_session = [0x5000]


def dex(cmd, timeout=20):
    full = f"source /opt/ros/jazzy/setup.bash 2>/dev/null; export SDF_PATH=/workspace/ros2_ws/src/echomaze_sim/models; {cmd}"
    r = subprocess.run(['docker', 'exec', CONTAINER, 'bash', '-lc', full], capture_output=True, text=True, timeout=timeout)
    return r.stdout.strip()


# Static models (obstacle_box, ref_wall) are NOT in the dynamic_pose stream. Their pose is exactly what set_pose commanded
# (authoritative for a static model); `t_ack` is the host time the service answered `data: true` and is the appearance time
# (the world applied the pose between the request and this reply; the gz CLI start-up cost sits before the request).
COMMANDED = {}
_COMMANDED_LOCK = threading.Lock()


def commanded_pose(name):
    with _COMMANDED_LOCK:
        c = COMMANDED.get(name)
        return dict(c) if c else None


def contact_from_clearance(clearance_mm):
    """The only contact metric: the obstacle is static, so it cannot be pushed; contact = the robot front reached it."""
    return clearance_mm <= 0.5


def set_pose(name, x, y, z=0.05, yaw=0.0):
    t_send = time.monotonic()
    req = f'name: "{name}" position {{x: {x} y: {y} z: {z}}} orientation {{z: {math.sin(yaw/2)} w: {math.cos(yaw/2)}}}'
    out = ''
    for attempt in range(4):   # transient service/discovery hiccups: retry, but never ignore a final failure
        out = dex(f"gz service -s /world/echomaze_world/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 --req '{req}'")
        if 'data: true' in out:
            t_ack = time.monotonic()
            with _COMMANDED_LOCK:
                COMMANDED[name] = {'t': t_ack, 't_send': t_send, 'x': x, 'y': y, 'z': z, 'yaw': yaw, 'yaw_deg': math.degrees(yaw), 'sim_t': None}
            return
        time.sleep(0.5)
    raise RuntimeError(f'set_pose {name} FAILED after retries: {out!r}')


def parse_model_pose(text):
    """Position (x, y, z) from `gz model -m <name> -p` output, or None. Tolerates the '[x y z]' and 'x: ..' layouts."""
    m = re.search(r'Pose[^\n]*\n(?:[^\[\n]*\n)*?\s*-?\s*\[\s*([-+0-9.eE]+)[ ,]+([-+0-9.eE]+)[ ,]+([-+0-9.eE]+)\s*\]', text)
    if not m:
        m = re.search(r'\[\s*([-+0-9.eE]+)[ ,]+([-+0-9.eE]+)[ ,]+([-+0-9.eE]+)\s*\]', text)
    return tuple(float(g) for g in m.groups()) if m else None


def readback_pose(name='obstacle_box'):
    """One-time verification (inside the container): `gz model -m <name> -p`; returns (x, y, z) or None when not parseable."""
    return parse_model_pose(dex(f'gz model -m {name} -p', timeout=30))


def verify_commanded(name='obstacle_box', tol_mm=1.0):
    """Command a test pose, read it back, compare. Returns a dict for the results JSON; raises if the model sits elsewhere."""
    set_pose(name, START[0], 3.5, 0.10, 0.0)
    got = readback_pose(name)
    rec = {'model': name, 'commanded': [START[0], 3.5, 0.10], 'readback': list(got) if got else None}
    if got is None:
        rec['verified'] = None      # could not parse: reported, not hidden; the commanded pose stays the authority
    else:
        err = max(abs(got[0] - START[0]), abs(got[1] - 3.5), abs(got[2] - 0.10)) * 1000
        rec['max_err_mm'] = round(err, 3); rec['verified'] = err <= tol_mm
        if not rec['verified']:
            raise RuntimeError(f'static {name} is not where set_pose put it: {rec}')
    park_obstacle()
    return rec


def park_obstacle():
    set_pose('obstacle_box', *PARK[:2], z=PARK[2])
    set_pose('ref_wall', PARK[0], PARK[1] + 10.0, z=PARK[2])


def place_ref_wall(inner_face_y):
    set_pose('ref_wall', START[0], inner_face_y + 0.01, 0.075, 0.0)   # 0.02 m thick: centre = inner face + 0.01


class Observer:
    """Gazebo ground truth: robot + obstacle poses with host timestamps and sim stamps."""
    def __init__(self, logname):
        self.lock = threading.Lock()
        self.robot = deque(maxlen=200000)
        self.obst = deque(maxlen=200000)
        self.log = open(OUT / logname, 'w', buffering=1)
        self.proc = subprocess.Popen(['docker', 'exec', '-i', CONTAINER, 'bash', '-lc',
                                      'source /opt/ros/jazzy/setup.bash 2>/dev/null; stdbuf -oL -eL gz topic -e -t /world/echomaze_world/dynamic_pose/info'],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.th = threading.Thread(target=self._run, daemon=True); self.th.start()

    def _run(self):
        blk = []
        for line in self.proc.stdout:
            if line.startswith('header {') and blk:
                self._parse(''.join(blk)); blk = []
            blk.append(line)

    def _parse(self, txt):
        t = time.monotonic()
        st = re.search(r'stamp \{\s*sec:\s*(\d+)\s*nsec:\s*(\d+)', txt)
        sim_t = int(st.group(1)) + int(st.group(2)) * 1e-9 if st else None
        def val(s, k, d=0.0):
            q = re.search(r'\b' + k + r':\s*([-+0-9.eE]+)', s); return float(q.group(1)) if q else d
        for name, dq in (('echomaze_robot', self.robot), ('obstacle_box', self.obst)):
            m = re.search(r'pose \{\s*name: "' + name + r'".*?position \{(.*?)\}.*?orientation \{(.*?)\}', txt, re.S)
            if not m: continue
            p = {'t': t, 'sim_t': sim_t, 'x': val(m.group(1), 'x'), 'y': val(m.group(1), 'y'), 'z': val(m.group(1), 'z'),
                 'yaw': 2 * math.atan2(val(m.group(2), 'z'), val(m.group(2), 'w', 1.0))}
            with self.lock: dq.append(p)
            self.log.write(f"{name} {t:.4f} {sim_t} {p['x']:.5f} {p['y']:.5f} {p['z']:.5f} {p['yaw']:.5f}\n")

    def latest(self, which='robot', timeout=3.0):
        if which != 'robot':
            c = commanded_pose('obstacle_box')
            if c is None: raise RuntimeError('obstacle never commanded via set_pose')
            return c
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                dq = self.robot if which == 'robot' else self.obst
                if dq: return dict(dq[-1])
            time.sleep(0.01)
        raise RuntimeError(f'no {which} pose')

    def window(self, which, t0, t1):
        if which != 'robot':
            c = commanded_pose('obstacle_box')
            return [c] if c and t0 <= c['t'] <= t1 else []
        with self.lock:
            dq = self.robot if which == 'robot' else self.obst
            return [dict(p) for p in dq if t0 <= p['t'] <= t1]

    def at(self, which, t):
        if which != 'robot':
            c = commanded_pose('obstacle_box')
            if c is None: raise RuntimeError('obstacle never commanded via set_pose')
            return c
        with self.lock:
            dq = self.robot if which == 'robot' else self.obst
            return dict(min(dq, key=lambda p: abs(p['t'] - t)))

    def rtf(self, t0, t1):
        w = self.window('robot', t0, t1)
        if len(w) < 2 or w[-1]['t'] <= w[0]['t'] or w[0]['sim_t'] is None: return None
        return round((w[-1]['sim_t'] - w[0]['sim_t']) / (w[-1]['t'] - w[0]['t']), 4)

    def stop(self):
        self.proc.terminate()
        try: self.proc.wait(timeout=2)
        except subprocess.TimeoutExpired: self.proc.kill()
        self.log.close()


class CmdVel:
    """Host-timestamped /cmd_vel (what the adapter sends to Gazebo = the motor command the firmware produced)."""
    def __init__(self, logname):
        self.lock = threading.Lock(); self.s = deque(maxlen=400000)
        self.log = open(OUT / logname, 'w', buffering=1)
        self.proc = subprocess.Popen(['docker', 'exec', '-i', CONTAINER, 'bash', '-lc',
                                      'source /opt/ros/jazzy/setup.bash 2>/dev/null; stdbuf -oL -eL gz topic -e -t /cmd_vel'],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.th = threading.Thread(target=self._run, daemon=True); self.th.start()

    def _run(self):
        vx = wz = 0.0; sect = None
        for line in self.proc.stdout:
            st = line.strip()
            if st == 'linear {': sect = 'l'; vx = 0.0; wz = 0.0
            elif st == 'angular {': sect = 'a'
            elif st == '}':
                if sect == 'a':
                    t = time.monotonic()
                    with self.lock: self.s.append((t, vx, wz))
                    self.log.write(f'{t:.4f} {vx:.5f} {wz:.5f}\n')
                sect = None
            else:
                m = re.match(r'(x|z):\s*([-+0-9.eE]+)', st)
                if m and sect == 'l' and m.group(1) == 'x': vx = float(m.group(2))
                if m and sect == 'a' and m.group(1) == 'z': wz = float(m.group(2))

    def snapshot(self):
        with self.lock: return list(self.s)

    def zero_time_after(self, t_cut, t_end=None):
        """Seconds after t_cut of the LAST non-zero command (0.0 if none after t_cut); None if non-zero at the end."""
        s = [x for x in self.snapshot() if x[0] >= t_cut and (t_end is None or x[0] <= t_end)]
        nz = [x for x in s if abs(x[1]) > 1e-4 or abs(x[2]) > 1e-4]
        if not s: return None
        if not nz: return 0.0
        if abs(s[-1][1]) > 1e-4 or abs(s[-1][2]) > 1e-4: return None
        return round(nz[-1][0] - t_cut, 3)

    def nonzero_between(self, t0, t1):
        return any((abs(x[1]) > 1e-4 or abs(x[2]) > 1e-4) for x in self.snapshot() if t0 <= x[0] <= t1)

    def stop(self):
        self.proc.terminate()
        try: self.proc.wait(timeout=2)
        except subprocess.TimeoutExpired: self.proc.kill()
        self.log.close()


class Client:
    def __init__(self, arm=True, hb=True):
        self.sock = socket.create_connection(('127.0.0.1', 5000), timeout=3); self.sock.setblocking(False)
        self.parser = StreamParser(); self.seq = 0; self.lock = threading.Lock(); self.t0 = time.monotonic()
        self.state = None; self.telem = None; self.events = []; self.errors = []; self.cellobs = []; self.hello = False
        self.front_log = []   # (host_t, front_range_mm)
        self.cap = fw_capture.get(fw_capture.default_label()); self.conn = self.cap.new_conn()
        self.hb_active = hb; self.closed = False
        self._send(HelloMsg()); self._pump(lambda: self.hello, 3.0)
        if hb: threading.Thread(target=self._hb, daemon=True).start()
        if arm: self.arm()

    def _hb(self):
        while self.hb_active and not self.closed:
            try: self._send(HeartbeatMsg(int((time.monotonic() - self.t0) * 1000)))
            except Exception: break
            time.sleep(0.04)

    def _send(self, m):
        with self.lock:
            self.cap.on_send(self.seq, m, self.conn)
            self.sock.sendall(encode_frame(m, self.seq)); self.seq = (self.seq + 1) & 0xFFFF

    def arm(self):
        _session[0] += 1
        self._send(ArmMsg(session_id=_session[0] & 0xFFFF))   # unique session = fresh arm
        self._pump(lambda: self.state == int(RobotState.ARMED), 3.0)

    def drain(self, wait=0.01):
        if self.closed or not select.select([self.sock], [], [], wait)[0]: return []
        try: d = self.sock.recv(8192)
        except BlockingIOError: return []
        if not d: raise EOFError('TCP closed by firmware')
        out = []
        for f in self.parser.feed(d):
            try: _, msg, mid, _ = decode_frame(f)
            except Exception as e:
                self.cap.on_decode_error(e, f, self.conn); continue
            self.cap.on_frame(mid, msg, self.conn)
            if mid == MsgId.HELLO_ACK: self.hello = True
            elif mid == MsgId.TELEMETRY and isinstance(msg, TelemetryMsg):
                self.telem = msg; self.state = msg.state; self.front_log.append((time.monotonic(), msg.front_range_mm))
            elif mid in (MsgId.PRIMITIVE_DONE, MsgId.PRIMITIVE_FAILED): self.events.append((time.monotonic(), msg)); out.append(msg)
            elif mid == MsgId.ERROR: self.errors.append((time.monotonic(), msg)); out.append(msg)
            elif mid == MsgId.CELL_OBS: self.cellobs.append((time.monotonic(), msg))
        return out

    def _pump(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred(): self.drain(0.01)
        if not pred(): raise TimeoutError('pump timeout')

    def sleep(self, d):
        end = time.monotonic() + d
        while time.monotonic() < end: self.drain(0.01)

    def cut(self):
        """Abrupt link cut: stop heartbeats and close the TCP socket. Returns host time of the cut."""
        self.hb_active = False; t = time.monotonic(); self.closed = True
        try: self.sock.close()
        except Exception: pass
        return t

    def close(self):
        self.hb_active = False
        if not self.closed:
            try: self._send(DisarmMsg()); time.sleep(0.05); self.sock.close()
            except Exception: pass
            self.closed = True


def reset_robot(obs, wait=1.0, far=True):
    """Place the robot at START facing north (new firmware connection per test).
    far=True puts the reference box ~1.9 m ahead: manual forward (CMD_WHEELS) is refused with BAD_STATE unless the
    front sonar has a fresh valid echo, and the open field alone returns no echo (65535) within the 4 m sonar range."""
    park_obstacle()
    if far: set_pose('obstacle_box', START[0], 3.5, 0.10, 0.0)
    set_pose('echomaze_robot', START[0], START[1], 0.05, math.pi / 2)
    time.sleep(wait)


def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- B1
def suite_b1(obs, cv):
    print('\n=== B1: RAW CMD_WHEELS equal-forward (no primitive; straightness + speed) ===', flush=True)
    res = []
    for pwm in (120, 120, 120, 200, 200, 200):
        reset_robot(obs)
        c = Client(arm=True); c.sleep(0.5)
        p0 = obs.latest(); t0 = time.monotonic(); dur = 2.0; nxt = t0
        while time.monotonic() - t0 < dur:
            if time.monotonic() >= nxt: c._send(CmdWheelsMsg(left=pwm, right=pwm, ttl_ms=300)); nxt += 0.10
            c.drain(0.01)
        t_end = time.monotonic()
        c._send(CmdWheelsMsg(left=0, right=0, ttl_ms=100)); c.sleep(0.8)
        p1 = obs.latest()
        w = [p for p in obs.window('robot', t0 + 0.8, t_end)]   # steady-state window
        y0 = p0['yaw']
        proj = lambda p: (p['x'] - p0['x']) * math.cos(y0) + (p['y'] - p0['y']) * math.sin(y0)
        lat = lambda p: -(p['x'] - p0['x']) * math.sin(y0) + (p['y'] - p0['y']) * math.cos(y0)
        fwd_mm = proj(p1) * 1000; lat_mm = lat(p1) * 1000; dyaw = math.degrees(wrap(p1['yaw'] - y0))
        speed = None
        if len(w) > 5 and w[-1]['sim_t'] and w[0]['sim_t']:
            speed = round((proj(w[-1]) - proj(w[0])) / (w[-1]['sim_t'] - w[0]['sim_t']), 4)
        rec = {'pwm_left': pwm, 'pwm_right': pwm, 'drive_s': round(t_end - t0, 3), 'fwd_mm': round(fwd_mm, 1), 'lateral_mm': round(lat_mm, 2),
               'yaw_drift_deg': round(dyaw, 3), 'steady_speed_m_s_simtime': speed, 'rtf': obs.rtf(t0, t_end), 'errors': [str(e[1]) for e in c.errors],
               'state_final': c.state}
        rec['passed'] = fwd_mm > 150 and abs(lat_mm) < 15.0 and abs(dyaw) < 3.0 and not c.errors
        print('  ', rec, flush=True); res.append(rec); c.close()
    return res


# ---------------------------------------------------------------- B2
def state_trial(obs, cv, name, setup, cut_how='tcp'):
    t_seg0 = time.monotonic()
    reset_robot(obs)
    c = Client(arm=False) if name == 'IDLE_DISARMED' else Client(arm=True)
    c.sleep(0.4)
    info = setup(c) or {}
    t_pre = time.monotonic()
    p0 = obs.latest()
    moving_before = cv.nonzero_between(t_pre - 0.25, t_pre)
    if cut_how == 'tcp': t_cut = c.cut()
    else:  # silent heartbeats, TCP stays open
        c.hb_active = False; t_cut = time.monotonic()
    time.sleep(2.2)
    t_end = time.monotonic()
    z = cv.zero_time_after(t_cut, t_end)
    p_late = obs.latest()
    def travel_at(dt):
        p = obs.at('robot', t_cut + dt)
        return (round(1000 * math.hypot(p['x'] - p0['x'], p['y'] - p0['y']), 2), round(abs(math.degrees(wrap(p['yaw'] - p0['yaw']))), 2))
    trace = {str(dt): travel_at(dt) for dt in (0.0, 0.2, 0.35, 0.5, 1.0, 2.0)}
    still_after_350 = abs(trace['2.0'][0] - trace['0.35'][0]) < 2.0 and abs(trace['2.0'][1] - trace['0.35'][1]) < 1.0
    rec = {'state': name, 'cut': cut_how, 'moving_before_cut': moving_before, 'motors_zero_after_s': z,
           'pose_trace_(mm,deg)_vs_t_after_cut': trace, 'pose_still_after_350ms': still_after_350, 'rtf': obs.rtf(t_cut, t_end), **info}
    rec['passed'] = (z is not None and z <= 0.350) and still_after_350
    rec['fw'] = c.cap.summary(t_seg0, time.monotonic())
    if cut_how == 'silent': c.closed = True;
    try: c.sock.close()
    except Exception: pass
    print('  ', rec, flush=True)
    return rec


def suite_b2(obs, cv):
    print('\n=== B2: link cut -> motors zero <= 350 ms in EVERY state ===', flush=True)
    out = []

    def s_idle(c):
        c._send(CmdWheelsMsg(left=150, right=150, ttl_ms=500))   # must be refused while DISARMED
        c.sleep(0.5); return {'cmd_wheels_while_disarmed_state': c.state, 'errors': [str(e[1]) for e in c.errors]}
    def s_armed(c): c.sleep(0.5); return {'state_at_cut': c.state}
    def s_wheels(c):
        t0 = time.monotonic(); nxt = t0
        while time.monotonic() - t0 < 0.8:
            if time.monotonic() >= nxt: c._send(CmdWheelsMsg(left=150, right=150, ttl_ms=500)); nxt += 0.10
            c.drain(0.01)
        return {'state_at_cut': c.state}
    def s_fwd(c):
        c._send(CmdPrimitiveMsg(request_id=11, primitive_type=PrimitiveType.FWD_CELL, param=3)); c.sleep(0.6); return {'state_at_cut': c.state}
    def s_turn(c):
        c._send(CmdPrimitiveMsg(request_id=12, primitive_type=PrimitiveType.TURN_180, param=0)); c.sleep(0.4); return {'state_at_cut': c.state}
    def s_after_stop_transition(c):
        c._send(CmdPrimitiveMsg(request_id=13, primitive_type=PrimitiveType.FWD_CELL, param=3)); c.sleep(0.5)
        c._send(CmdPrimitiveMsg(request_id=14, primitive_type=PrimitiveType.STOP, param=0)); c.sleep(0.08)
        return {'state_at_cut': c.state, 'note': 'cut 80 ms after STOP command (transition)'}
    def s_after_stop_settled(c):
        c._send(CmdPrimitiveMsg(request_id=15, primitive_type=PrimitiveType.FWD_CELL, param=3)); c.sleep(0.5)
        c._send(CmdPrimitiveMsg(request_id=16, primitive_type=PrimitiveType.STOP, param=0)); c.sleep(1.2)
        return {'state_at_cut': c.state, 'note': 'cut 1.2 s after STOP command (settled)'}

    for name, fn in (('IDLE_DISARMED', s_idle), ('ARMED_STATIONARY', s_armed), ('DURING_CMD_WHEELS', s_wheels), ('DURING_FWD', s_fwd),
                     ('DURING_TURN', s_turn), ('AFTER_STOP_TRANSITION', s_after_stop_transition), ('AFTER_STOP_SETTLED', s_after_stop_settled)):
        out.append(state_trial(obs, cv, name, fn))
    # silent-heartbeat variants (TCP stays open)
    for name, fn in (('DURING_CMD_WHEELS', s_wheels), ('DURING_FWD', s_fwd)):
        out.append(state_trial(obs, cv, name, fn, cut_how='silent'))

    # FAULT then re-ARM
    print('  [FAULT -> re-ARM]', flush=True)
    t_fault0 = time.monotonic()
    reset_robot(obs)
    c = Client(arm=True); c.sleep(0.4)
    t0 = time.monotonic(); nxt = t0
    while time.monotonic() - t0 < 0.5:                      # moving, then go silent -> LINK fault
        if time.monotonic() >= nxt: c._send(CmdWheelsMsg(left=150, right=150, ttl_ms=500)); nxt += 0.10
        c.drain(0.01)
    c.hb_active = False; t_silent = time.monotonic()
    c.sleep(0.8)
    fault_state = c.state; z_fault = cv.zero_time_after(t_silent, time.monotonic())
    c._send(CmdWheelsMsg(left=150, right=150, ttl_ms=500)); c.sleep(0.5)   # command while FAULT must not move motors
    moved_in_fault = cv.nonzero_between(time.monotonic() - 0.4, time.monotonic())
    fault_rec = {'state': 'FAULT_LINK', 'state_value': fault_state, 'expected_FAULT_LINK': int(RobotState.FAULT_LINK),
                 'motors_zero_after_silence_s': z_fault, 'motors_driven_by_cmd_while_FAULT': moved_in_fault}
    fault_rec['passed'] = fault_state == int(RobotState.FAULT_LINK) and z_fault is not None and z_fault <= 0.350 and not moved_in_fault
    fault_rec['fw'] = c.cap.summary(t_fault0, time.monotonic())
    print('  ', fault_rec, flush=True); out.append(fault_rec)
    c.close()
    t_rearm0 = time.monotonic()
    c2 = Client(arm=True)   # new connection, fresh ARM after the fault
    rearm_state = c2.state
    t0 = time.monotonic(); nxt = t0
    while time.monotonic() - t0 < 0.6:
        if time.monotonic() >= nxt: c2._send(CmdWheelsMsg(left=150, right=150, ttl_ms=500)); nxt += 0.10
        c2.drain(0.01)
    moving_before = cv.nonzero_between(time.monotonic() - 0.25, time.monotonic()); p0 = obs.latest()
    t_cut = c2.cut(); time.sleep(2.2)
    z = cv.zero_time_after(t_cut, time.monotonic())
    def travel_at(dt):
        p = obs.at('robot', t_cut + dt); return (round(1000 * math.hypot(p['x'] - p0['x'], p['y'] - p0['y']), 2), round(abs(math.degrees(wrap(p['yaw'] - p0['yaw']))), 2))
    trace = {str(dt): travel_at(dt) for dt in (0.0, 0.2, 0.35, 0.5, 1.0, 2.0)}
    still = abs(trace['2.0'][0] - trace['0.35'][0]) < 2.0
    rec = {'state': 'FAULT_THEN_REARM_THEN_CUT', 'rearm_state': rearm_state, 'moving_before_cut': moving_before, 'motors_zero_after_s': z,
           'pose_trace_(mm,deg)_vs_t_after_cut': trace, 'pose_still_after_350ms': still}
    rec['passed'] = rearm_state == int(RobotState.ARMED) and moving_before and z is not None and z <= 0.350 and still
    rec['fw'] = c2.cap.summary(t_rearm0, time.monotonic())
    print('  ', rec, flush=True); out.append(rec)
    return out


# ---------------------------------------------------------------- C1
def spawn_latency(obs, n=3):
    lat = []
    for i in range(n):
        park_obstacle(); time.sleep(0.8)
        t = time.monotonic()
        th = threading.Thread(target=set_pose, args=('obstacle_box', 1.46, 3.5, 0.10, 0.0)); th.start()
        seen = None
        while time.monotonic() - t < 4.0 and seen is None:
            p = obs.latest('obst')
            if abs(p['y'] - 3.5) < 0.01 and p['t'] > t: seen = p['t']
            time.sleep(0.005)
        th.join()
        lat.append(round(seen - t, 3) if seen else None)
    park_obstacle(); time.sleep(0.5)
    return lat


def sudden_obstacle(obs, cv, cells, rear_y, t_app, L, tag, end_wall_inner=None):
    reset_robot(obs, 1.0, far=False)
    if end_wall_inner is not None: place_ref_wall(end_wall_inner)   # legit destination end wall => valid start-range history
    time.sleep(0.5)
    c = Client(arm=True); c.sleep(0.8)
    oy = rear_y + OBSTACLE_HALF_DEPTH
    target_t_cmd = time.monotonic() + max(0.3, L - t_app + 0.15)
    # schedule: spawn thread launch at (cmd + t_app - L); command at cmd
    launch_at = target_t_cmd + t_app - L
    sp = {'launch': None}
    def spawn():
        while time.monotonic() < launch_at: time.sleep(0.002)
        sp['launch'] = time.monotonic(); set_pose('obstacle_box', START[0], oy, 0.10, 0.0)
    th = threading.Thread(target=spawn); th.start()
    while time.monotonic() < target_t_cmd: c.drain(0.005)
    t_cmd = time.monotonic()
    c._send(CmdPrimitiveMsg(request_id=21, primitive_type=PrimitiveType.FWD_CELL, param=cells))
    ev = None; t_dead = t_cmd + 6.0
    while time.monotonic() < t_dead and ev is None:
        for m in c.drain(0.005):
            if isinstance(m, (PrimitiveDoneMsg, PrimitiveFailedMsg)): ev = m
    t_ev = time.monotonic(); th.join()
    c.sleep(1.2)
    t_fin = time.monotonic()
    # obstacle appearance time = first obstacle sample within 5 mm of the target after launch
    app = [p for p in obs.window('obst', sp['launch'] or t_cmd, t_fin) if abs(p['y'] - oy) < 0.005]
    t_app_act = app[0]['t'] if app else None
    pr = obs.at('robot', t_app_act) if t_app_act else None
    gap_at_app = ((rear_y) - (pr['y'] + CHASSIS_HALF_LEN)) * 1000 if pr else None
    speed_at_app = None
    if pr:
        w = obs.window('robot', t_app_act - 0.2, t_app_act)
        if len(w) > 3 and w[-1]['sim_t'] and w[0]['sim_t'] and w[-1]['sim_t'] > w[0]['sim_t']:
            speed_at_app = round((w[-1]['y'] - w[0]['y']) / (w[-1]['sim_t'] - w[0]['sim_t']), 3)
    rfin = obs.latest('robot'); ofin = obs.latest('obst')
    clearance = ((ofin['y'] - OBSTACLE_HALF_DEPTH) - (rfin['y'] + CHASSIS_HALF_LEN)) * 1000
    contact = contact_from_clearance(clearance)
    z = cv.zero_time_after(t_ev, t_fin)
    fails = [m for _, m in c.events if isinstance(m, PrimitiveFailedMsg)]
    dones = [m for _, m in c.events if isinstance(m, PrimitiveDoneMsg)]
    cellobs_after = [m for t, m in c.cellobs if t >= t_cmd]
    ftrace = [(round(tt - t_cmd, 3), v) for tt, v in c.front_log if t_cmd - 0.3 <= tt <= t_ev + 0.3]
    rec = {'tag': tag, 'cells': cells, 'end_wall_inner_y': end_wall_inner, 'front_sonar_telemetry_(t_rel_cmd_s,mm)': ftrace, 'obstacle_rear_y': rear_y, 'spawn_latency_est_s': L, 't_app_planned_s': t_app,
           'appeared_after_cmd_s': round(t_app_act - t_cmd, 3) if t_app_act else None,
           'robot_travel_mm_at_appearance': round((pr['y'] - START[1]) * 1000, 1) if pr else None,
           'speed_m_s_at_appearance': speed_at_app, 'gap_front_to_obstacle_mm_at_appearance': round(gap_at_app, 1) if gap_at_app is not None else None,
           'event': type(ev).__name__ if ev else None, 'reason': getattr(ev, 'reason', None) if ev else None,
           'done_count': len(dones), 'failed_count': len(fails), 'cell_obs_after_cmd': len(cellobs_after),
           'event_after_cmd_s': round(t_ev - t_cmd, 3), 'motors_zero_after_event_s': z,
           'final_clearance_mm': round(clearance, 1), 'contact': contact,
           'errors': [str(e[1]) for e in c.errors], 'rtf': obs.rtf(t_cmd, t_fin)}
    geometry_ok = gap_at_app is not None and gap_at_app >= 120.0
    rec['geometry_valid(gap>=120mm)'] = geometry_ok
    rec['passed'] = (isinstance(ev, PrimitiveFailedMsg) and ev.reason == 1 and not dones and not cellobs_after and not contact and geometry_ok)
    print('  ', rec, flush=True)
    c.close(); park_obstacle(); time.sleep(0.5)
    return rec


def suite_c1(obs, cv):
    print('\n=== C1: sudden obstacle spawned mid-FWD ===', flush=True)
    lat = spawn_latency(obs); print('   spawn latency samples (s):', lat, flush=True)
    L = statistics.median([x for x in lat if x])
    out = {'spawn_latency_s': lat}
    # legit destination end-wall inner faces: start centre y + n*0.365 + 0.1825 - 0.0075 wall half-thickness handled as inner face
    wall1 = START[1] + 0.365 + 0.1825 - 0.0075 + 0.0     # inner face of the 1-cell destination's end wall = 2.0
    wall3 = START[1] + 3 * 0.365 + 0.1825 - 0.0075       # 3-cell destination
    # (A) NO start-range history: open field, nothing ahead at the start (front sonar reads no echo)
    out['A_no_start_history_x1'] = [sudden_obstacle(obs, cv, 1, 1.870, 0.30, L, f'A-x1#{i+1}') for i in range(4)]
    out['A_no_start_history_x3'] = [sudden_obstacle(obs, cv, 3, 2.125, 1.00, L, f'A-x3#{i+1}') for i in range(4)]
    # (B) realistic maze: legit end wall of the destination cell present (valid start range), obstacle appears mid-cell
    out['B_end_wall_x1'] = [sudden_obstacle(obs, cv, 1, 1.780, 0.15, L, f'B-x1#{i+1}', end_wall_inner=wall1) for i in range(4)]
    out['B_end_wall_x3'] = [sudden_obstacle(obs, cv, 3, 2.125, 1.00, L, f'B-x3#{i+1}', end_wall_inner=wall3) for i in range(4)]
    # (C) control: the legit end wall alone (no sudden obstacle) must still COMPLETE (calibrated wall success preserved)
    ctrl = []
    for cells, wall in ((1, wall1), (3, wall3)):
        for k in range(2):
            reset_robot(obs, 1.0, far=False); place_ref_wall(wall); time.sleep(0.5)
            c = Client(arm=True); c.sleep(0.8); t_cmd = time.monotonic()
            c._send(CmdPrimitiveMsg(request_id=31, primitive_type=PrimitiveType.FWD_CELL, param=cells)); ev = None
            while time.monotonic() - t_cmd < 8 and ev is None:
                for m in c.drain(0.005):
                    if isinstance(m, (PrimitiveDoneMsg, PrimitiveFailedMsg)): ev = m
            c.sleep(1.0); pr = obs.latest('robot')
            ctrl.append({'cells': cells, 'event': type(ev).__name__ if ev else None, 'reason': getattr(ev, 'reason', None) if ev else None,
                         'centre_error_mm': round((pr['y'] - (START[1] + cells * 0.365)) * 1000, 1)}); print('   control', ctrl[-1], flush=True)
            c.close()
    park_obstacle()
    out['C_control_legit_wall_only'] = ctrl
    return out


# ---------------------------------------------------------------- C2
def param(name, val):
    return dex(f'ros2 param set /sim_adapter_node {name} {val}', timeout=30)


def drive(c, secs, pwm=120, ttl=300):
    t0 = time.monotonic(); nxt = t0
    while time.monotonic() - t0 < secs:
        if time.monotonic() >= nxt: c._send(CmdWheelsMsg(left=pwm, right=pwm, ttl_ms=ttl)); nxt += 0.10
        c.drain(0.005)


def suite_c2(obs, cv):
    print('\n=== C2: frozen/blind front sonar during manual forward ===', flush=True)
    out = []
    for fault, setv in (('dropout_probability=1.0 (no valid samples)', ('sonar.front.dropout_probability', '1.0', '0.0')),):
        for rep in range(3):
            reset_robot(obs, 1.0, far=True)   # far reference box so the front sonar has valid echoes (~1.9 m)
            time.sleep(0.5)
            c = Client(arm=True); c.sleep(0.8)
            valid_before = [(t, v) for t, v in c.front_log if v not in (0xFFFF, 65535)]
            drive(c, 0.8)
            moved = cv.nonzero_between(time.monotonic() - 0.4, time.monotonic())
            th = threading.Thread(target=param, args=(setv[0], setv[1])); th.start()
            t_inj = time.monotonic()
            fault_seen = None; zero_seen = None; last_valid_t = None
            t_end = t_inj + 6.0
            nxt = time.monotonic()
            while time.monotonic() < t_end:
                now = time.monotonic()
                if now >= nxt: c._send(CmdWheelsMsg(left=120, right=120, ttl_ms=300)); nxt += 0.10
                c.drain(0.005)
                if c.front_log:
                    t, v = c.front_log[-1]
                    if v in (0xFFFF, 65535):
                        if fault_seen is None: fault_seen = t
                    else:
                        last_valid_t = t
                if fault_seen and zero_seen is None:
                    zt = cv.zero_time_after(fault_seen, time.monotonic())
                    if zt is not None and time.monotonic() - fault_seen > 0.3 and not cv.nonzero_between(time.monotonic() - 0.15, time.monotonic()):
                        zero_seen = time.monotonic()
                if zero_seen and now - zero_seen > 1.2: break
            th.join()
            z_after_fault = cv.zero_time_after(fault_seen, time.monotonic()) if fault_seen else None
            inhibit_stayed = not cv.nonzero_between(zero_seen + 0.05, time.monotonic()) if zero_seen else None
            err_codes = [str(e[1]) for e in c.errors]
            # recovery: clear the fault, STOP renewing the old command, expect NO auto-resume
            th2 = threading.Thread(target=param, args=(setv[0], setv[2])); th2.start()
            t_rec_cmd = time.monotonic(); recovered_at = None
            while time.monotonic() - t_rec_cmd < 4.0:
                c.drain(0.01)
                if c.front_log and c.front_log[-1][1] not in (0xFFFF, 65535) and c.front_log[-1][0] > t_rec_cmd and recovered_at is None: recovered_at = c.front_log[-1][0]
                if recovered_at and time.monotonic() - recovered_at > 1.5: break
            th2.join()
            t_chk0 = recovered_at or time.monotonic()
            auto_resume = cv.nonzero_between(t_chk0, time.monotonic())
            # fresh explicit command now that a fresh sample exists
            t_new = time.monotonic(); drive(c, 0.8)
            resumed_with_new_cmd = cv.nonzero_between(t_new + 0.1, time.monotonic())
            rec = {'fault': fault, 'rep': rep + 1, 'moving_before_fault': moved, 'valid_samples_before': len(valid_before),
                   'fault_first_seen_telemetry_after_inject_s': round(fault_seen - t_inj, 3) if fault_seen else None,
                   'last_valid_sample_before_fault_t_rel_fault_seen_s': round(last_valid_t - fault_seen, 3) if (fault_seen and last_valid_t) else None,
                   'inhibit_motors_zero_s_after_first_invalid_telemetry': z_after_fault, 'inhibit_stayed_while_blind_and_renewing': inhibit_stayed,
                   'wire_errors_during_inhibit': err_codes, 'sensor_recovered': recovered_at is not None,
                   'auto_resume_after_recovery_without_new_cmd': auto_resume, 'resumed_after_fresh_sample_plus_new_cmd': resumed_with_new_cmd,
                   'rtf': obs.rtf(t_inj, time.monotonic())}
            rec['passed'] = bool(moved and z_after_fault is not None and z_after_fault <= 0.6 and inhibit_stayed and recovered_at and not auto_resume and resumed_with_new_cmd)
            print('  ', rec, flush=True); out.append(rec)
            c.close(); param(setv[0], setv[2]); park_obstacle(); time.sleep(0.5)
    return out


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else 'all'
    canon_verify.assert_model()
    sdf = ((_REPO / 'ros2_ws/src/echomaze_sim/diagnostics/worlds/open_field.sdf')).read_text()
    assert re.search(r'obstacle_box.*?<size>0\.20 0\.20 0\.20</size>', sdf, re.S), 'obstacle box size differs from assumed 0.20 m'
    sim = subprocess.Popen([canon_verify.native_bin(), '5000', '6000'], stdout=open(OUT / f'native_bc_{which}.log', 'w'), stderr=subprocess.STDOUT)
    time.sleep(0.6); canon_verify.assert_native_pid(sim.pid)
    obs = Observer(f'bc_{which}_poses.txt'); cv = CmdVel(f'bc_{which}_cmd_vel.txt')
    time.sleep(1.5)
    fw_capture.set_adapter_trace(f'bc_{which}')
    results_readback = verify_commanded('obstacle_box')
    print('[static obstacle read-back]', results_readback, flush=True)
    results = {'static_obstacle_readback': results_readback, 'native_sim_sha256': canon_verify.NATIVE_WANT, 'model_sha256': canon_verify.MODEL_WANT, 'suite': which}
    try:
        if which in ('B1', 'all'): results['B1_raw_cmd_wheels'] = suite_b1(obs, cv)
        if which in ('B2', 'all'): results['B2_link_cut_states'] = suite_b2(obs, cv)
        if which in ('C1', 'all'): results['C1_sudden_obstacle'] = suite_c1(obs, cv)
        if which == 'C1X1':
            L = statistics.median([x for x in spawn_latency(obs) if x])
            w1 = START[1] + 0.365 + 0.1825 - 0.0075
            results['C1X1_end_wall_x1_extra'] = [sudden_obstacle(obs, cv, 1, 1.780, 0.15, L, f'B-x1-extra#{i+1}', end_wall_inner=w1) for i in range(8)]
        if which in ('C2', 'all'): results['C2_frozen_front_sonar'] = suite_c2(obs, cv)
        canon_verify.assert_native_pid(sim.pid)   # still the same canonical binary at the end
    finally:
        try: park_obstacle()
        except Exception: pass
        obs.stop(); cv.stop(); sim.send_signal(signal.SIGINT)
        try: sim.wait(timeout=2)
        except subprocess.TimeoutExpired: sim.kill()
        json.dump(results, open(OUT / f'suite_bc_{which}_results.json', 'w'), indent=2, default=str)
        print('saved', OUT / f'suite_bc_{which}_results.json')


if __name__ == '__main__':
    main()
