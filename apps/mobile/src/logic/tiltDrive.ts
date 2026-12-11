export interface TiltAngles { pitchDeg: number; rollDeg: number }
export interface Acceleration { x: number; y: number; z: number }
export interface TiltDriveConfig {
  deadZoneDeg: number;
  maxAngleDeg: number;
  expo: number;
  /** Smallest speed the motors actually move at (deadband compensation): any tilt past the dead zone starts here. */
  vmin: number;
  vmax: number;
  vrev: number;
  wmax: number;
  pivotCap: number;
}
export interface DriveCommand { vx: number; wz: number; active: boolean }
export interface SlewRates { vx: number; wz: number }

/** Portrait convention: top edge down is +pitch (forward); left edge down is -roll (wz > 0, left turn). */
export function anglesFromGravity(ax: number, ay: number, az: number): TiltAngles {
  return {
    pitchDeg: Math.atan2(-ay, Math.sqrt(ax * ax + az * az)) * 180 / Math.PI,
    rollDeg: Math.atan2(-ax, az) * 180 / Math.PI,
  };
}

/**
 * Gravity (m/s², Android raw convention: flat on the table = z +9.81, upright portrait = y +9.81) from an expo-sensors event.
 *
 * DeviceMotion: PREFERS `rotation` - Android's fused TYPE_ROTATION_VECTOR (gyro + accel), which is smooth and is not
 * disturbed by hand movement. Android's motion-sensor guide recommends the rotation vector for games/tilt control:
 * https://developer.android.com/develop/sensors-and-location/sensors/sensors_motion . expo-sensors 58.0.5
 * (DeviceMotionModule.kt) sends rotation = { alpha: -azimuth, beta: -pitch, gamma: roll } from
 * SensorManager.getOrientation (radians). The device-frame "up" vector is the rotation matrix's third row
 * (R[6], R[7], R[8]) and getOrientation gives pitch = asin(-R[7]), roll = atan2(-R[6], R[8]), so:
 *   x = -cos(beta) sin(gamma),  y = sin(beta),  z = cos(beta) cos(gamma)   (times g).
 * Fallback (no rotation sensor): accelerationIncludingGravity = raw - 2*gravity, i.e. every axis negated (flat = z -9.81).
 * Accelerometer source = raw / g (Android convention, in g). `acceleration` (gravity removed) carries no tilt.
 */
export function gravityFromExpoEvent(event: any, source: 'deviceMotion' | 'accelerometer'): Acceleration | null {
  if (source === 'deviceMotion') {
    const r = event?.rotation;
    if (r && Number.isFinite(r.beta) && Number.isFinite(r.gamma)) {
      const g = 9.80665, b = r.beta, c = r.gamma;
      return { x: -Math.cos(b) * Math.sin(c) * g, y: Math.sin(b) * g, z: Math.cos(b) * Math.cos(c) * g };
    }
  }
  const v = source === 'deviceMotion' ? event?.accelerationIncludingGravity : event;
  if (!v || !Number.isFinite(v.x) || !Number.isFinite(v.y) || !Number.isFinite(v.z)) return null;
  return source === 'deviceMotion' ? { x: -v.x, y: -v.y, z: -v.z } : { x: v.x * 9.80665, y: v.y * 9.80665, z: v.z * 9.80665 };
}

/** Raw (gravity + hand motion) acceleration in m/s², Android convention - used only for the panic-shake detector. */
export function rawAccelFromExpoEvent(event: any, source: 'deviceMotion' | 'accelerometer'): Acceleration | null {
  const v = source === 'deviceMotion' ? event?.accelerationIncludingGravity : event;
  if (!v || !Number.isFinite(v.x) || !Number.isFinite(v.y) || !Number.isFinite(v.z)) return null;
  return source === 'deviceMotion' ? { x: -v.x, y: -v.y, z: -v.z } : { x: v.x * 9.80665, y: v.y * 9.80665, z: v.z * 9.80665 };
}

export function emaFilter<T extends number | TiltAngles>(prev: T | null | undefined, next: T, alpha = 0.2): T {
  const a = Math.max(0, Math.min(1, alpha));
  if (prev == null) return next;
  if (typeof next === 'number' && typeof prev === 'number') return (prev + a * (next - prev)) as T;
  const p = prev as TiltAngles, n = next as TiltAngles;
  return { pitchDeg: p.pitchDeg + a * (n.pitchDeg - p.pitchDeg), rollDeg: p.rollDeg + a * (n.rollDeg - p.rollDeg) } as T;
}

export const DEFAULT_TILT_CONFIG: TiltDriveConfig = {
  deadZoneDeg: 6, maxAngleDeg: 30, expo: 0.35,
  // Request units = TeleopController: m/s and rad/s; the gateway maps 0.5 m/s -> PWM 255 (TELEOP_FULL_SCALE_MPS).
  // Deadband compensation (real car, 2026-12-08): the TT gear motors on the L298N do not start below ~PWM 110-120,
  // so a straight tilt starts at vmin 0.24 m/s (~PWM 122) and rises to vmax, instead of creeping up from 0 and
  // sitting still until a large tilt. vrev was 0.18 (~PWM 92): reverse could never move the real car.
  // Ref: joystick-to-PWM deadband mapping, https://web.cecs.pdx.edu/~gerry/class/ME491/pdf/joystick_motor_control.pdf
  vmin: 0.24, vmax: 0.5, vrev: 0.36, wmax: 1.5, pivotCap: 0.5,
};

function axis(value: number, config: TiltDriveConfig): number {
  const abs = Math.abs(value);
  if (!Number.isFinite(value) || abs <= config.deadZoneDeg) return 0;
  const linear = Math.min(1, (abs - config.deadZoneDeg) / (config.maxAngleDeg - config.deadZoneDeg));
  const curved = config.expo * linear ** 3 + (1 - config.expo) * linear;
  return Math.sign(value) * curved;
}

export function computeTiltDrive(
  angles: TiltAngles | null | undefined,
  zeroOffset: TiltAngles = { pitchDeg: 0, rollDeg: 0 },
  isDeadmanHeld: boolean,
  config: TiltDriveConfig = DEFAULT_TILT_CONFIG,
): DriveCommand {
  if (!isDeadmanHeld || !angles || !Number.isFinite(angles.pitchDeg) || !Number.isFinite(angles.rollDeg)) return { vx: 0, wz: 0, active: false };
  const pitch = axis(angles.pitchDeg - zeroOffset.pitchDeg, config);
  const roll = axis(angles.rollDeg - zeroOffset.rollDeg, config);
  // Past the dead zone, speed starts at the motors' start threshold (vmin) and scales up to the cap.
  const lift = (p: number, cap: number) => (p === 0 ? 0 : Math.sign(p) * (Math.min(config.vmin, cap) + (cap - Math.min(config.vmin, cap)) * Math.abs(p)));
  let vx = pitch >= 0 ? lift(pitch, config.vmax) : lift(pitch, config.vrev);
  let wz = -roll * config.wmax || 0;   // never -0 (Object.is(-0, 0) is false)
  // A pure sideways lean pivots in place at no more than half normal turn rate.
  if (pitch === 0 && roll !== 0) wz = Math.sign(wz) * Math.min(Math.abs(wz), config.wmax * config.pivotCap);
  return { vx, wz, active: vx !== 0 || wz !== 0 };
}

export function slewLimit(prev: DriveCommand, target: DriveCommand, dtMs: number, maxDv: number, maxDw: number): DriveCommand {
  const dt = Math.max(0, dtMs) / 1000;
  const clamp = (from: number, to: number, max: number) => from + Math.max(-max * dt, Math.min(max * dt, to - from));
  const vx = clamp(prev.vx, target.vx, maxDv), wz = clamp(prev.wz, target.wz, maxDw);
  return { vx, wz, active: target.active && (vx !== 0 || wz !== 0) };
}

/** Detects an acceleration delta at or above threshold (m/s²) between samples. */
export function isPanicShake(prevAccel: Acceleration | null | undefined, accel: Acceleration | null | undefined, thresholdMs2 = 15): boolean {
  if (!prevAccel || !accel) return false;
  const dx = accel.x - prevAccel.x, dy = accel.y - prevAccel.y, dz = accel.z - prevAccel.z;
  return Math.hypot(dx, dy, dz) >= thresholdMs2;
}

export interface PanicLatch { latched: boolean; needsRelease: boolean }
/** Latch on panic; require a release followed by a fresh press before motion can resume. */
export function panicLatchStep(state: PanicLatch, panicDetected: boolean, deadmanHeld: boolean): PanicLatch {
  if (panicDetected) return { latched: true, needsRelease: true };
  if (state.needsRelease && !deadmanHeld) return { latched: false, needsRelease: false };
  return state;
}
