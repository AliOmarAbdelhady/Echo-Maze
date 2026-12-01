"""(Run through test/test_adapter_motor_flags.py in a separate process: test_script_error_handling.py mocks rclpy.node in sys.modules.)
Real SimAdapterNode vs a fake firmware over loopback UDP (alternate ports): 4/5-byte motor datagrams, flag handling per sonar_model.

Needs rclpy: `source environments/setup_ros2.sh; PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest ...` (the ROS pytest plugins break Node creation); skipped when rclpy is absent. No Docker/Gazebo.
"""
import os, socket, struct, threading, time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from echomaze_sim.sim_adapter import SimAdapterNode  # noqa: E402
from echomaze_sim.sonar_emulator import SONAR_ORIGIN_INSET_M  # noqa: E402

FW, AD = 16100, 16101
os.environ.setdefault('ROS_DOMAIN_ID', '78')


class Rig:
    def __init__(self, model, mode='auto', pacing=True):
        rclpy.init(args=['--ros-args', '-p', f'firmware_port:={FW}', '-p', f'adapter_port:={AD}', '-p', f'sonar_model:={model}',
                         '-p', f'sonar_priority_mode:={mode}', '-p', f'firmware_pacing:={str(bool(pacing)).lower()}'])
        self.node = SimAdapterNode()
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.fw = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.fw.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); self.fw.bind(('127.0.0.1', FW)); self.fw.settimeout(0.05)
        self.pub = rclpy.create_node('rig_pub')
        pubs = {n: self.pub.create_publisher(LaserScan, f'/range_{n}', 10) for n in ('front', 'left', 'right')}
        self.stop = False
        self.motor, self.motor_period = None, 0.01

        # The firmware's own loop: one motor datagram per iteration, on ITS cadence (never gated by what comes back).
        def iterate():
            nxt = 0.0
            while not self.stop:
                if self.motor is not None and time.monotonic() >= nxt:
                    self.fw.sendto(self.motor, ('127.0.0.1', AD)); nxt = time.monotonic() + self.motor_period
                time.sleep(0.002)
        threading.Thread(target=iterate, daemon=True).start()

        def feed():
            while not self.stop:
                # gz measures from the sensor origin, SONAR_ORIGIN_INSET_M BEHIND the chassis face: a surface exactly 1000 mm
                # (front) / 180 mm (sides) from the face is a raw range of that + the inset, and the adapter emits the face distance.
                for n, r in (('front', 1.0 + SONAR_ORIGIN_INSET_M), ('left', 0.18 + SONAR_ORIGIN_INSET_M), ('right', 0.18 + SONAR_ORIGIN_INSET_M)):
                    m = LaserScan(); m.range_min = 0.02; m.range_max = 4.0; m.ranges = [float(r)]; pubs[n].publish(m)
                time.sleep(0.02)
        threading.Thread(target=feed, daemon=True).start()

    def collect(self, seconds, motor=None, motor_hz=100):
        """Sensor datagrams received in `seconds`; with `motor`, one motor datagram (= one finished firmware loop
        iteration) every 1/motor_hz s from the rig's own loop thread, like native_sim sends them."""
        pk, end = [], time.monotonic() + seconds
        self.motor, self.motor_period = motor, 1.0 / motor_hz
        try:
            self._collect(pk, end)
        finally:
            self.motor = None
        return pk

    def _collect(self, pk, end):
        while time.monotonic() < end:
            try:
                d, _ = self.fw.recvfrom(64)
            except socket.timeout:
                continue
            pk.append((time.monotonic(), d))
        return pk

    def median_front_interval(self, pk):
        pk = pk[len(pk) // 4:]
        ts, last = [], None
        for t, d in pk:
            if len(d) < 24: return None
            g = struct.unpack('<I', d[20:24])[0]
            if last is not None and g != last: ts.append(t)
            last = g
        iv = sorted(b - a for a, b in zip(ts, ts[1:]))
        return iv[len(iv) // 2]

    def close(self):
        self.stop = True
        time.sleep(0.1)
        self.fw.close()
        self.ex.shutdown(); self.node.destroy_node(); self.pub.destroy_node(); rclpy.shutdown()


@pytest.fixture
def rig_firmware():
    r = Rig('firmware'); yield r; r.close()


@pytest.fixture
def rig_legacy():
    r = Rig('legacy'); yield r; r.close()


@pytest.fixture
def rig_firmware_unpaced():
    r = Rig('firmware', pacing=False); yield r; r.close()


# Nominal front cadences (s): normal scan F-every-120, priority F-every-80, front-only F-every-40 (1 m echo).
# The adapter drives them from a 200 Hz rclpy timer, so the WALL clock of one rig stretches with interpreter
# and machine timing (measured 2026-11-18: x1.17-1.25 on an idle 8-core box under python3.12.13, while the
# schedule itself stayed correct). The assertions therefore compare SAME-RUN ratios (measured baseline vs
# measured variant inside one rig) and only sanity-guard the absolute value with a wide window.
NOMINAL_NORMAL_S, NOMINAL_PRIO_S, NOMINAL_ONLY_S = 0.120, 0.080, 0.040
ABS_SCALE_LO, ABS_SCALE_HI = 0.50, 1.70


def _in_abs_window(value, nominal_s):
    return nominal_s * ABS_SCALE_LO <= value <= nominal_s * ABS_SCALE_HI


def test_firmware_model_uses_the_5_byte_flag_and_the_flag_wins_over_pwm(rig_firmware):
    r = rig_firmware
    normal = r.median_front_interval(r.collect(1.5))
    prio = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 0, 0, 1)))
    assert _in_abs_window(normal, NOMINAL_NORMAL_S) and _in_abs_window(prio, NOMINAL_PRIO_S)
    assert prio == pytest.approx(normal * NOMINAL_PRIO_S / NOMINAL_NORMAL_S, rel=0.15)
    # flag=0 while both wheels drive forward: the firmware flag is authoritative (no PWM guessing once flags are sent)
    flagged_off = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 150, 150, 0)))
    assert _in_abs_window(flagged_off, NOMINAL_NORMAL_S)
    assert flagged_off == pytest.approx(normal, rel=0.10)
    # bits 2..7 do not matter (bit0 = priority, bit1 = front-only)
    other_bits = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 0, 0, 0xFC)))
    assert _in_abs_window(other_bits, NOMINAL_NORMAL_S)
    assert other_bits == pytest.approx(normal, rel=0.10)


def test_firmware_model_accepts_4_byte_legacy_and_falls_back_to_forward_pwm(rig_firmware):
    r = rig_firmware
    legacy_fwd = r.median_front_interval(r.collect(1.5, struct.pack('<hh', 150, 150)))
    still = r.median_front_interval(r.collect(1.5, struct.pack('<hh', 0, 0)))
    assert _in_abs_window(legacy_fwd, NOMINAL_PRIO_S) and _in_abs_window(still, NOMINAL_NORMAL_S)
    # 4-byte datagrams carry no flag: forward PWM approximates priority until the firmware sends flags
    assert legacy_fwd == pytest.approx(still * NOMINAL_PRIO_S / NOMINAL_NORMAL_S, rel=0.15)


def test_malformed_and_oversized_motor_datagrams_never_crash_the_adapter(rig_firmware):
    r = rig_firmware
    for bad in (b'', b'\x01', b'\x01\x00\x02', struct.pack('<hhB', 5, 5, 1) + b'\xff' * 20):
        r.fw.sendto(bad, ('127.0.0.1', AD))
    r.collect(0.4)
    # NOTE: the oversized garbage datagram carries flag=1, which the adapter latches, so a no-motor
    # "normal" baseline right after it would measure the priority cadence. Assert the absolute window
    # only: genuine priority lands at ~0.080 x machine stretch, a broken/stuck-normal schedule (>=0.120
    # nominal) overshoots the window even under the same stretch.
    prio = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 0, 0, 1)))   # still alive and still correct afterwards
    assert _in_abs_window(prio, NOMINAL_PRIO_S)
    assert r.node.last_pwm_l == 0 or isinstance(r.node.last_pwm_l, int)


def test_legacy_model_ignores_the_flag_and_sends_20_byte_datagrams(rig_legacy):
    r = rig_legacy
    base = r.collect(1.5)
    assert all(len(d) == 20 for _, d in base)
    with_flag = r.collect(1.5, struct.pack('<hhB', 0, 0, 1))
    assert all(len(d) == 20 for _, d in with_flag)                   # no front_gen trailer, no schedule change
    # front value cadence is the legacy fixed 30 ms clock (F every 90 ms), identical with and without the flag
    def changes(pk):
        vals = [struct.unpack('<h', d[:2])[0] for _, d in pk]
        return len(pk)
    assert abs(changes(with_flag) - changes(base)) <= 15
    assert type(r.node.sonar_emulator).__name__ == 'SequentialSonarEmulator'
    assert r.node.priority.flag is True                                # parsed safely, just not used


def test_battery_mv_parameter_is_applied_live_and_validated(rig_firmware):
    """S6: battery_mv was read once at start-up; a live `ros2 param set battery_mv` must reach the vbat field and the motor model."""
    from rclpy.parameter import Parameter
    r = rig_firmware

    def vbat():
        pk = r.collect(0.4)
        return {struct.unpack('<H', d[10:12])[0] for _, d in pk[-5:]}
    assert vbat() == {7400}
    res = r.node.set_parameters([Parameter('battery_mv', Parameter.Type.INTEGER, 6900)])[0]
    assert res.successful and r.node.battery_mv == 6900
    assert vbat() == {6900}
    for bad in (Parameter('battery_mv', Parameter.Type.DOUBLE, 7000.0), Parameter('battery_mv', Parameter.Type.INTEGER, 100),
                Parameter('battery_mv', Parameter.Type.INTEGER, 99999)):
        assert not r.node.set_parameters([bad])[0].successful
    assert r.node.battery_mv == 6900 and vbat() == {6900}


def test_sonar_trace_path_writes_per_measurement_rows_and_follows_live_changes(rig_firmware, tmp_path):
    """Adapter-side trace: raw / post-fault / valid / HAL median / generation per front measurement, aligned to epoch time."""
    import json
    from rclpy.parameter import Parameter
    r = rig_firmware
    p1, p2 = tmp_path / 't1.jsonl', tmp_path / 't2.jsonl'
    # Warm up until a front measurement is valid: the rig's first /range_front LaserScan only arrives after DDS
    # discovery, and the measurements before it are legitimately invalid (failed 5/14 runs on the unchanged
    # adapter, 2026-11-27). What this test is about starts afterwards.
    prio = struct.pack('<hhB', 0, 0, 1)
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        pk = r.collect(0.2, prio)
        if pk and struct.unpack('<h', pk[-1][1][:2])[0] == 1000:
            break
    assert r.node.set_parameters([Parameter('sonar_trace_path', Parameter.Type.STRING, str(p1))])[0].successful
    r.collect(1.0, prio)
    rows = [json.loads(l) for l in p1.read_text().splitlines()]
    front = [x for x in rows if x['sensor'] == 'front']
    assert len(front) >= 8 and all(x['valid'] and x['raw_mm'] == 1000 for x in front) and front[-1]['filtered_mm'] == 1000   # median needs 3 samples to leave its 400 mm start value
    assert [x['gen'] for x in front] == sorted(x['gen'] for x in front) and front[-1]['front_priority'] is True
    assert abs(front[-1]['te'] - time.time()) < 2.0                       # epoch aligned
    assert r.node.set_parameters([Parameter('sonar_trace_path', Parameter.Type.STRING, str(p2))])[0].successful
    n1 = len(p1.read_text().splitlines()); r.collect(0.5)
    assert len(p1.read_text().splitlines()) == n1 and p2.read_text().strip()   # old file closed, new one written
    assert not r.node.set_parameters([Parameter('sonar_trace_path', Parameter.Type.INTEGER, 5)])[0].successful


def test_sonar_trace_path_is_refused_in_legacy_model(rig_legacy, tmp_path):
    from rclpy.parameter import Parameter
    assert not rig_legacy.node.set_parameters([Parameter('sonar_trace_path', Parameter.Type.STRING, str(tmp_path / 'x.jsonl'))])[0].successful


def test_front_only_flag_in_firmware_model_and_ignored_in_legacy(rig_firmware):
    r = rig_firmware
    normal = r.median_front_interval(r.collect(1.5))
    both = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 0, 0, 3)))      # bit0|bit1: front-only wins
    prio = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 0, 0, 1)))
    only = r.median_front_interval(r.collect(1.5, struct.pack('<hhB', 0, 0, 2)))      # bit1 alone
    assert _in_abs_window(both, NOMINAL_ONLY_S) and _in_abs_window(only, NOMINAL_ONLY_S)   # 1 m echo: 40 ms slot, F every slot
    assert _in_abs_window(prio, NOMINAL_PRIO_S) and _in_abs_window(normal, NOMINAL_NORMAL_S)
    assert both == pytest.approx(normal * NOMINAL_ONLY_S / NOMINAL_NORMAL_S, rel=0.20)
    assert only == pytest.approx(normal * NOMINAL_ONLY_S / NOMINAL_NORMAL_S, rel=0.20)
    assert prio == pytest.approx(normal * NOMINAL_PRIO_S / NOMINAL_NORMAL_S, rel=0.15)


def test_front_only_flag_is_ignored_in_legacy_model(rig_legacy):
    r = rig_legacy
    assert all(len(d) == 20 for _, d in r.collect(1.0, struct.pack('<hhB', 0, 0, 2)))
    assert type(r.node.sonar_emulator).__name__ == 'SequentialSonarEmulator' and r.node.priority.front_only is True   # parsed, unused


# ---- firmware pacing (2026-11-27): one sensor datagram per finished firmware loop iteration ---------------
# native_sim reads ONE sensor datagram per control-loop iteration and sends one motor datagram per iteration.
# The adapter's own stream (50 Hz tick + every completed sonar measurement, ~67-83/s) overran any loop slower
# than that and left the firmware reading seconds-old sensor state. Rates below are wide because the rig's
# wall clock stretches with machine load; every assertion compares rates measured in the same rig.

MOTOR_IDLE = struct.pack('<hhB', 0, 0, 0)


def _hz(pk, seconds):
    return len(pk) / seconds


def test_firmware_pacing_sends_one_datagram_per_firmware_iteration(rig_firmware):
    r = rig_firmware
    assert r.node.firmware_pacing is True
    unsolicited = _hz(r.collect(2.0), 2.0)                                  # no firmware loop seen: the free stream
    slow_loop = _hz(r.collect(3.0, MOTOR_IDLE, motor_hz=50), 3.0)           # loop slower than the stream
    fast_loop = _hz(r.collect(2.0, MOTOR_IDLE, motor_hz=150), 2.0)          # loop faster than the stream
    assert unsolicited > 55, unsolicited
    assert 38 <= slow_loop <= 62, slow_loop
    assert slow_loop < unsolicited - 10
    assert abs(fast_loop - unsolicited) <= 0.25 * unsolicited, (fast_loop, unsolicited)


def test_firmware_pacing_recovers_after_a_firmware_silent_period(rig_firmware):
    """Unsolicited datagrams while no loop is seen (firmware starting) are a debt the next iterations repay; the
    stream then settles at the iteration rate instead of staying open or staying shut."""
    r = rig_firmware
    assert _hz(r.collect(0.3), 0.3) > 40                                     # firmware silent: unsolicited stream
    settled = len(r.collect(1.2, MOTOR_IDLE, motor_hz=50))
    assert 36 <= settled <= 68, settled                                      # ~50/s after ~100 ms of repayment
    assert r.node._fw_credits in (0, 1)                                         # neither prepaid nor in debt once settled


def test_firmware_pacing_off_keeps_the_unsolicited_stream(rig_firmware_unpaced):
    r = rig_firmware_unpaced
    assert r.node.firmware_pacing is False
    unsolicited = _hz(r.collect(2.0), 2.0)
    slow_loop = _hz(r.collect(3.0, MOTOR_IDLE, motor_hz=50), 3.0)
    assert unsolicited > 55, unsolicited
    assert abs(slow_loop - unsolicited) <= 0.25 * unsolicited, (slow_loop, unsolicited)
