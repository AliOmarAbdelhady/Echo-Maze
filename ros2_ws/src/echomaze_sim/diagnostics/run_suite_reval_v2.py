#!/usr/bin/env python3
"""Independent-reviewer re-validation suite (Gazebo ground truth) for the firmware-timed sonar model.

All scenarios run with sonar noise sigma 20 mm + 25% dropout on all three sonars (unless --noise off) and >= N trials
(default 10) each.  Every robot motion goes through the firmware protocol; Gazebo is only used to reposition the robot
while DISARMED, to spawn/park the obstacle box and the end wall, and for ground-truth poses.

Groups (ids are prefixes usable with --only):
  L-x{1,2,3}-{base,startinvalid,axminus,axplus,speedplus,speedminus}
        legit end wall (inner face at the destination cell's wall), expected: 100% PrimitiveDone, centre error +-10 mm.
        base = start wall visible; startinvalid = front sample invalid at the start (adapter 450 ms blackout, closed loop);
        axminus/axplus = robot starts 40 mm behind/ahead of the cell centre; speedplus/minus = fault.speed_scale 1.10/0.90.
  S-x1-t{50,150,250}-{wall,nowall}, S-x2-t300-*, S-x3-t600-*
        sudden obstacle appearing when the robot has travelled t mm; expected PrimitiveFailed(OBSTACLE_BLOCKED), no DONE,
        no CELL_OBS, clearance > 0 (contact flagged).
  C-creep-{wall}     obstacle appearing while the robot creeps in the end zone (documented limit: must stop before contact,
                     DONE tolerated, recorded)
  T-tol{m222,m182,m142}  obstacle at the end wall -222/-182/-142 mm (gate window = +-182 mm): must stop before contact;
                     outside the window expected FAILED, inside it DONE is the documented limit
  B-x{1,3}-{wall,nowall}  100% front dropout for 400 ms starting at the instant the obstacle appears (adapter-exact trigger)
  R-actuator         DISARM and STOP during CMD_WHEELS / FWD: motors zero time
Regressions that already have scripts are chained by run_reval_v2.sh (freshness inhibit = run_suite_bc_final C2, link-loss
= B2, turns/open FWD = run_suite_a, noise/wall-gated = run_corridor_suite(+_extra), 12-step = run_seed17_12).

Environment: ECHOMAZE_NATIVE_BIN / ECHOMAZE_NATIVE_SHA (build under test), ECHOMAZE_OUT_DIR.
Needs the open_field world up (canon_stack.sh up .../worlds/open_field.sdf, which now also has `ref_wall`).
"""
import argparse, json, math, signal, statistics, subprocess, sys, threading, time
from pathlib import Path

_REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(_REPO / 'protocol'))
sys.path.insert(0, str(_REPO / 'ros2_ws/src/echomaze_sim'))
sys.path.insert(0, str(_REPO / 'ros2_ws/src/echomaze_sim/diagnostics'))
import canon_verify
import fw_capture
from run_suite_bc_final import (contact_from_clearance, verify_commanded, Observer, CmdVel, Client, set_pose, park_obstacle, place_ref_wall, spawn_latency, dex, START,
                                OBSTACLE_HALF_DEPTH, CHASSIS_HALF_LEN)
from echomaze_proto.messages import CmdPrimitiveMsg, CmdWheelsMsg, DisarmMsg, PrimitiveDoneMsg, PrimitiveFailedMsg
from echomaze_proto.constants import PrimitiveType

OUT = canon_verify.out_dir()
CELL = 0.365
WALL_HALF = 0.0075
CRUISE = 0.372            # m/s (robot_config CRUISE_SPEED_MM_S)
START_LAG_S = 0.15        # firmware keeps the motors still ~150 ms at primitive start
GATE_WINDOW_M = 0.182     # FRONT_GATE_WINDOW_MM = CELL_LENGTH_MM / 2
MIN_GAP_M = 0.100         # below this gap physical stopping (sensing ~110 ms + brake) is not possible: trial geometry invalid


def wall_inner(cells):
    return START[1] + cells * CELL + CELL / 2 - WALL_HALF


def t_for_travel(travel_m):
    return START_LAG_S + travel_m / CRUISE + 0.03


def plan_sudden(cells, travel_m, wall, rear_override=None, gap_m=0.20):
    """Obstacle rear-face y so that it appears `gap_m` ahead of the robot front when the robot has travelled travel_m
    (limited so it stays in front of an existing end wall)."""
    front_at_app = START[1] + travel_m + CHASSIS_HALF_LEN
    rear = front_at_app + gap_m
    if wall:
        rear = min(rear, wall_inner(cells) - 0.05)
    if rear_override is not None:
        rear = rear_override
    return rear, rear - front_at_app


def set_param(name, value):
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        value = float(value)    # the adapter declares these as DOUBLE; an integer literal is rejected by ros2 param set
    out = dex(f'ros2 param set /sim_adapter_node {name} {value} 2>&1', timeout=30)
    if 'successful' not in out:
        raise RuntimeError(f'param {name}={value} failed: {out!r}')


def apply_noise(on):
    for sensor in ('front', 'left', 'right'):
        set_param(f'sonar.{sensor}.noise_sigma_m', 0.02 if on else 0.0)
        set_param(f'sonar.{sensor}.dropout_probability', 0.25 if on else 0.0)
    set_param('fault.speed_scale', 1.0)


def reset(obs, wall_cells=None, start=(START[0], START[1]), wait=1.0):
    park_obstacle()
    if wall_cells:
        place_ref_wall(wall_inner(wall_cells))
    set_pose('echomaze_robot', start[0], start[1], 0.05, math.pi / 2)
    time.sleep(wait)


def front_invalid_now(c, min_n=3):
    last = [v for t, v in c.front_log[-min_n:]]
    return len(last) == min_n and all(v in (0xFFFF, 65535, -1) for v in last)


# ------------------------------------------------------------------------------------------------------------- legit
def legit_trial(obs, cv, cells, variant):
    t_trial0 = time.monotonic()
    start = (START[0], START[1])
    if variant == 'axminus': start = (START[0], START[1] - 0.04)
    if variant == 'axplus': start = (START[0], START[1] + 0.04)
    reset(obs, wall_cells=cells, start=start)
    scale = 1.10 if variant == 'speedplus' else 0.90 if variant == 'speedminus' else 1.0
    set_param('fault.speed_scale', scale)
    c = Client(arm=True); c.sleep(0.8)
    blackout_info = None
    if variant == 'startinvalid':
        bl_err = []
        def _blind():
            try: set_param('fault.front_blackout_ms', 450)
            except Exception as e: bl_err.append(repr(e))
        th = threading.Thread(target=_blind); th.start()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 6 and not front_invalid_now(c, 3):   # closed loop: command as soon as the blind window is seen
            c.drain(0.005)
        blackout_info = {'invalid_seen_s': round(time.monotonic() - t0, 3)}
    t_cmd = time.monotonic()
    c._send(CmdPrimitiveMsg(request_id=41, primitive_type=PrimitiveType.FWD_CELL, param=cells))
    if blackout_info is not None:
        blackout_info['front_invalid_at_cmd'] = front_invalid_now(c, 2)
    ev = None
    while time.monotonic() - t_cmd < 4 + 1.5 * cells and ev is None:
        for m in c.drain(0.005):
            if isinstance(m, (PrimitiveDoneMsg, PrimitiveFailedMsg)): ev = m
    t_ev = time.monotonic()
    if variant == 'startinvalid':
        th.join()
        if bl_err: raise RuntimeError('blackout param failed: ' + bl_err[0])
    c.sleep(1.0)
    p = obs.latest('robot'); t_end = time.monotonic()
    centre_err = (p['y'] - (START[1] + cells * CELL)) * 1000
    rec = {'group': 'L', 'cells': cells, 'variant': variant, 'speed_scale': scale, 'event': type(ev).__name__ if ev else None,
           'reason': getattr(ev, 'reason', None) if ev else None, 'centre_error_mm': round(centre_err, 1),
           'lateral_mm': round((p['x'] - START[0]) * 1000, 1), 'event_after_cmd_s': round(t_ev - t_cmd, 3),
           'rtf': obs.rtf(t_cmd, t_end), 'errors': [str(e[1]) for e in c.errors], 'startinvalid': blackout_info,
           'start_y_offset_mm': round((start[1] - START[1]) * 1000, 1)}
    rec['passed'] = isinstance(ev, PrimitiveDoneMsg) and abs(centre_err) <= 10.0 and (variant != 'startinvalid' or bool(blackout_info and blackout_info['front_invalid_at_cmd']))
    rec['fw'] = c.cap.summary(t_trial0, time.monotonic())
    rec['adapter_front_(t_rel,raw,post_fault,valid,median,gen)'] = fw_capture.adapter_front_window(None, t_trial0, time.monotonic())
    c.close(); set_param('fault.speed_scale', 1.0)
    return rec


# ------------------------------------------------------------------------------------------------------------ sudden
def sudden_trial(obs, cv, L, cells, travel_m, wall, group, tag, rear_override=None, gap_m=0.20, blackout_ms=0, expect=None):
    """expect: 'fail' (must be FAILED, no contact) or 'nocontact' (contact is the only failure; DONE = documented limit)."""
    t_trial0 = time.monotonic()
    reset(obs, wall_cells=cells if wall else None)
    rear, gap_pred = plan_sudden(cells, travel_m, wall, rear_override, gap_m)
    if blackout_ms:
        set_param('fault.front_blackout_on_step_ms', blackout_ms)   # one-shot, adapter-exact trigger at the appearance step
    c = Client(arm=True); c.sleep(0.8)
    t_app = t_for_travel(travel_m)
    oy = rear + OBSTACLE_HALF_DEPTH
    t_cmd_plan = time.monotonic() + max(0.3, L - t_app + 0.15)
    launch_at = t_cmd_plan + t_app - L
    sp = {'launch': None}

    def spawn():
        while time.monotonic() < launch_at: time.sleep(0.002)
        sp['launch'] = time.monotonic(); set_pose('obstacle_box', START[0], oy, 0.10, 0.0)
    th = threading.Thread(target=spawn); th.start()
    while time.monotonic() < t_cmd_plan: c.drain(0.005)
    t_cmd = time.monotonic()
    c._send(CmdPrimitiveMsg(request_id=51, primitive_type=PrimitiveType.FWD_CELL, param=cells))
    ev = None
    while time.monotonic() - t_cmd < 5 + 1.5 * cells and ev is None:
        for m in c.drain(0.005):
            if isinstance(m, (PrimitiveDoneMsg, PrimitiveFailedMsg)): ev = m
    t_ev = time.monotonic(); th.join(); c.sleep(1.2); t_fin = time.monotonic()
    app = [p for p in obs.window('obst', sp['launch'] or t_cmd, t_fin) if abs(p['y'] - oy) < 0.005]
    t_app_act = app[0]['t'] if app else None
    pr = obs.at('robot', t_app_act) if t_app_act else None
    travel_act = (pr['y'] - START[1]) * 1000 if pr else None
    gap_act = (rear - (pr['y'] + CHASSIS_HALF_LEN)) * 1000 if pr else None
    speed_at_app = None
    if t_app_act:
        s = [x for x in cv.snapshot() if t_app_act - 0.1 <= x[0] <= t_app_act]
        speed_at_app = round(statistics.mean(x[1] for x in s), 3) if s else None
    rf, of = obs.latest('robot'), obs.latest('obst')
    clearance = ((of['y'] - OBSTACLE_HALF_DEPTH) - (rf['y'] + CHASSIS_HALF_LEN)) * 1000
    dones = [m for _, m in c.events if isinstance(m, PrimitiveDoneMsg)]
    fails = [m for _, m in c.events if isinstance(m, PrimitiveFailedMsg)]
    cellobs = [m for t, m in c.cellobs if t >= t_cmd]
    contact = contact_from_clearance(clearance)
    timing_ok = travel_act is not None and abs(travel_act - travel_m * 1000) <= 60
    geom_ok = gap_act is not None and gap_act >= MIN_GAP_M * 1000
    rec = {'group': group, 'tag': tag, 'cells': cells, 'wall': wall, 'planned_travel_mm': travel_m * 1000, 'actual_travel_mm_at_appearance': None if travel_act is None else round(travel_act, 1),
           'speed_m_s_at_appearance': speed_at_app, 'creeping_at_appearance': (speed_at_app is not None and speed_at_app < 0.2),
           'gap_mm_at_appearance': None if gap_act is None else round(gap_act, 1), 'event': type(ev).__name__ if ev else None,
           'reason': getattr(ev, 'reason', None) if ev else None, 'done': len(dones), 'cell_obs_after_cmd': len(cellobs),
           'event_after_appearance_s': round(t_ev - t_app_act, 3) if t_app_act else None, 'final_clearance_mm': round(clearance, 1),
           'contact': contact, 'timing_ok': timing_ok, 'geometry_valid': geom_ok,
           'blackout_triggered': blackout_ms > 0, 'front_trace_(t_rel_cmd_s,mm)': [(round(t - t_cmd, 3), v) for t, v in c.front_log if t_cmd - 0.2 <= t <= t_ev + 0.2],
           'rtf': obs.rtf(t_cmd, t_fin), 'errors': [str(e[1]) for e in c.errors]}
    expect = expect or 'fail'
    if expect == 'fail':
        rec['passed'] = bool(isinstance(ev, PrimitiveFailedMsg) and ev.reason == 1 and not dones and not cellobs and not contact)
    else:
        rec['passed'] = bool(ev is not None and not contact)
        rec['documented_limit_done'] = bool(isinstance(ev, PrimitiveDoneMsg))
    rec['valid_trial'] = timing_ok and geom_ok
    rec['fw'] = c.cap.summary(t_trial0, time.monotonic())
    rec['adapter_front_(t_rel,raw,post_fault,valid,median,gen)'] = fw_capture.adapter_front_window(None, t_trial0, time.monotonic())
    c.close(); park_obstacle(); time.sleep(0.4)
    return rec


# ----------------------------------------------------------------------------------------------------------- actuator
def actuator_trial(obs, cv, how, mode):
    t_trial0 = time.monotonic()
    reset(obs, wall_cells=None)
    set_pose('obstacle_box', START[0], 3.5, 0.10, 0.0)   # far echo so manual forward is allowed
    time.sleep(0.6)
    c = Client(arm=True); c.sleep(0.8)
    if mode == 'wheels':
        t0 = time.monotonic(); nxt = t0
        while time.monotonic() - t0 < 0.7:
            if time.monotonic() >= nxt: c._send(CmdWheelsMsg(left=150, right=150, ttl_ms=500)); nxt += 0.1
            c.drain(0.005)
    else:
        c._send(CmdPrimitiveMsg(request_id=61, primitive_type=PrimitiveType.FWD_CELL, param=3)); c.sleep(0.6)
    moving = cv.nonzero_between(time.monotonic() - 0.25, time.monotonic())
    t_cut = time.monotonic()
    if how == 'DISARM': c._send(DisarmMsg())
    else: c._send(CmdPrimitiveMsg(request_id=62, primitive_type=PrimitiveType.STOP, param=0))
    c.sleep(1.5)
    z = cv.zero_time_after(t_cut, time.monotonic())
    rec = {'group': 'R', 'cut': how, 'while': mode, 'moving_before': moving, 'motors_zero_after_s': z, 'state_after': c.state}
    rec['passed'] = bool(moving and z is not None and z <= 0.350)
    rec['fw'] = c.cap.summary(t_trial0, time.monotonic())
    rec['adapter_front_(t_rel,raw,post_fault,valid,median,gen)'] = fw_capture.adapter_front_window(None, t_trial0, time.monotonic())
    c.close(); park_obstacle()
    return rec


# ------------------------------------------------------------------------------------------------------------- plan
def build_plan(n):
    plan = []
    for cells in (1, 2, 3):
        for v in ('base', 'startinvalid', 'axminus', 'axplus', 'speedplus', 'speedminus'):
            plan.append((f'L-x{cells}-{v}', n, lambda ctx, cells=cells, v=v: legit_trial(ctx['obs'], ctx['cv'], cells, v)))
    for cells, travels in ((1, (50, 150, 250)), (2, (300,)), (3, (600,))):
        for t in travels:
            for wall in (True, False):
                name = f'S-x{cells}-t{t}-{"wall" if wall else "nowall"}'
                plan.append((name, n, lambda ctx, cells=cells, t=t, wall=wall, name=name: sudden_trial(
                    ctx['obs'], ctx['cv'], ctx['L'], cells, t / 1000.0, wall, 'S', name)))
    for wall in (True,):
        plan.append(('C-creep-wall', n, lambda ctx: sudden_trial(ctx['obs'], ctx['cv'], ctx['L'], 1, 0.300, True, 'C', 'C-creep-wall',
                                                                  gap_m=0.09, expect='nocontact')))
    for tag, d in (('m222', -0.222), ('m182', -0.182), ('m142', -0.142)):
        plan.append((f'T-tol{tag}', n, lambda ctx, d=d, tag=tag: sudden_trial(
            ctx['obs'], ctx['cv'], ctx['L'], 1, 0.050, True, 'T', f'T-tol{tag}', rear_override=wall_inner(1) + d,
            expect='fail' if d < -GATE_WINDOW_M else 'nocontact')))
    for cells, t in ((1, 150), (3, 600)):
        for wall in (True, False):
            name = f'B-x{cells}-{"wall" if wall else "nowall"}'
            plan.append((name, n, lambda ctx, cells=cells, t=t, wall=wall, name=name: sudden_trial(
                ctx['obs'], ctx['cv'], ctx['L'], cells, t / 1000.0, wall, 'B', name, blackout_ms=400)))
    for how in ('DISARM', 'STOP'):
        for mode in ('wheels', 'fwd'):
            plan.append((f'R-actuator-{how}-{mode}', n, lambda ctx, how=how, mode=mode: actuator_trial(ctx['obs'], ctx['cv'], how, mode)))
    return plan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=10)
    ap.add_argument('--only', default='', help='comma list of scenario-id prefixes')
    ap.add_argument('--noise', choices=('on', 'off'), default='on')
    ap.add_argument('--dry', action='store_true', help='print the plan and predicted geometry; touches nothing')
    ap.add_argument('--retries', type=int, default=2, help='extra attempts when a sudden-obstacle trial misses its timing/geometry window')
    a = ap.parse_args()
    plan = build_plan(a.n)
    sel = [p for p in plan if not a.only or any(p[0].startswith(x) for x in a.only.split(','))]
    if a.dry:
        total = 0
        for name, n, _ in sel:
            total += n
            extra = ''
            if name.startswith(('S-', 'B-')):
                parts = name.split('-'); cells = int(parts[1][1:]); t = int(parts[2][1:]) if parts[0] == 'S' else (150 if cells == 1 else 600)
                rear, gap = plan_sudden(cells, t / 1000, parts[-1] == 'wall')
                extra = f' rear_y={rear:.3f} predicted_gap={gap*1000:.0f}mm t_app~{t_for_travel(t/1000):.2f}s' + ('' if gap >= MIN_GAP_M else '  GEOMETRY<100mm')
            print(f'{name:28s} n={n:2d}{extra}')
        print('TOTAL TRIALS (before retries):', total, '| noise:', a.noise, '| native expected:', canon_verify.NATIVE_WANT[:12])
        return
    canon_verify.assert_model()
    sim = subprocess.Popen([canon_verify.native_bin(), '5000', '6000'], stdout=open(OUT / 'native_reval_v2.log', 'w'), stderr=subprocess.STDOUT)
    time.sleep(0.6); canon_verify.assert_native_pid(sim.pid)
    obs = Observer('reval_v2_poses.txt'); cv = CmdVel('reval_v2_cmd_vel.txt'); time.sleep(1.5)
    results = {'native_sim_expected': canon_verify.NATIVE_WANT, 'model_sha256': canon_verify.MODEL_WANT, 'noise': a.noise, 'n': a.n, 'scenarios': {}}
    try:
        mode = dex('ros2 param get /sim_adapter_node sonar_model')
        results['adapter_sonar_model'] = mode
        if 'firmware' not in mode:
            raise SystemExit(f'adapter is not running sonar_model:=firmware ({mode!r}); start the stack with ECHOMAZE_SONAR_MODEL=firmware')
        fw_capture.set_adapter_trace('reval_v2')
        results['static_obstacle_readback'] = verify_commanded('obstacle_box')
        print('[static obstacle read-back]', results['static_obstacle_readback'], flush=True)
        apply_noise(a.noise == 'on')
        L = statistics.median([x for x in spawn_latency(obs) if x]); results['spawn_latency_median_s'] = L
        ctx = {'obs': obs, 'cv': cv, 'L': L}
        for name, n, fn in sel:
            recs = []
            for i in range(n):
                for attempt in range(1 + a.retries):
                    try:
                        r = fn(ctx)
                    except Exception as e:   # a harness failure must be visible, never a silent pass
                        r = {'harness_error': repr(e), 'passed': False, 'valid_trial': False,
                             'fw_tail_15s': fw_capture.get(fw_capture.default_label()).summary(time.monotonic() - 15, time.monotonic())}
                    r['trial'] = i + 1; r['attempt'] = attempt + 1
                    recs.append(r)
                    print(name, i + 1, attempt + 1, {k: r.get(k) for k in ('event', 'reason', 'centre_error_mm', 'final_clearance_mm', 'gap_mm_at_appearance', 'actual_travel_mm_at_appearance', 'motors_zero_after_s', 'harness_error', 'passed')}, flush=True)
                    if r.get('valid_trial', True): break
                    time.sleep(0.5)
            final = {}
            for r in recs: final[r['trial']] = r
            vals = list(final.values())
            results['scenarios'][name] = {'trials': recs, 'n_final': len(vals), 'passed': sum(1 for r in vals if r['passed']),
                                          'invalid_after_retries': sum(1 for r in vals if not r.get('valid_trial', True))}
            print(f'== {name}: {results["scenarios"][name]["passed"]}/{len(vals)} passed', flush=True)
        canon_verify.assert_native_pid(sim.pid)
    finally:
        try: park_obstacle(); apply_noise(False)
        except Exception: pass
        obs.stop(); cv.stop(); sim.send_signal(signal.SIGINT)
        try: sim.wait(timeout=2)
        except subprocess.TimeoutExpired: sim.kill()
        out = OUT / 'reval_v2_results.json'
        json.dump(results, open(out, 'w'), indent=2, default=str)
        print('saved', out)
        for k, v in results['scenarios'].items():
            print(f'SUMMARY {k:28s} {v["passed"]}/{v["n_final"]}' + (f'  invalid={v["invalid_after_retries"]}' if v['invalid_after_retries'] else ''))


if __name__ == '__main__':
    main()
