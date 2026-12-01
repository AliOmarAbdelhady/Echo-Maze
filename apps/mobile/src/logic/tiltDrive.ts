export interface TiltAngles { pitchDeg: number; rollDeg: number }
export interface Acceleration { x: number; y: number; z: number }
export interface TiltDriveConfig {
  deadZoneDeg: number;
  maxAngleDeg: number;
  expo: number;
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
 * expo-sensors 14 on Android: DeviceMotion.accelerationIncludingGravity = raw - 2*gravity, i.e. the iOS convention with every
 * axis NEGATED (flat = z -9.81), in m/s². Accelerometer = raw / g (Android convention, in g). `acceleration` (gravity removed)
 * carries no tilt and is never used. Returns null when no gravity-bearing reading is present.
 */
export function gravityFromExpoEvent(event: any, source: 'deviceMotion' | 'accelerometer'): Acceleration | null {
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
  deadZoneDeg: 8, maxAngleDeg: 35, expo: 0.35,
  // Same request units as TeleopController: m/s and rad/s. D-pad defaults to 0.5 m/s; turn is 0.5*3=1.5 rad/s.
  vmax: 0.5, vrev: 0.18, wmax: 1.5, pivotCap: 0.5,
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
  let vx = pitch >= 0 ? pitch * config.vmax : pitch * config.vrev;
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
