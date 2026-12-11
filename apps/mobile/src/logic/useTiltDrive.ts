import { useCallback, useEffect, useRef, useState } from 'react';
import { AppState, type AppStateStatus } from 'react-native';
import { anglesFromGravity, gravityFromExpoEvent, rawAccelFromExpoEvent, computeTiltDrive, DEFAULT_TILT_CONFIG, emaFilter, isPanicShake, slewLimit, type Acceleration, type DriveCommand, type TiltAngles, type TiltDriveConfig } from './tiltDrive';

// Responsiveness (real car, 2026-12-08): the fused rotation-vector gravity is already smooth, so the EMA only removes
// sensor jitter (alpha 0.5 at 30 Hz ~ 50 ms) instead of the old 0.2 (~250 ms lag). The slew limit (was 1 m/s^2: 250 ms
// just to reach the motors' start speed) now lets a tilt reach the start speed in one 100 ms tick; the firmware still
// ramps PWM over 150 ms (Esp32Motors MAX_SLEW_PER_STEP), so the wheels never step.
export const TILT_SENSOR_INTERVAL_MS = 33;
export const TILT_EMA_ALPHA = 0.5;
export const TILT_SLEW_V_MPS2 = 3.0;
export const TILT_SLEW_W_RADPS2 = 12.0;

export interface TiltSensorSource {
  available?: boolean;
  /** sample = gravity for the tilt angles; raw = gravity + hand motion for the shake detector (defaults to sample). */
  subscribe(callback: (sample: Acceleration, raw?: Acceleration) => void): () => void;
}
export interface TiltTeleop { sendDrive(vx: number, wz: number): void | Promise<void> }
export interface UseTiltDriveOptions {
  source?: TiltSensorSource;
  teleop: TiltTeleop;
  deadmanHeld: boolean;
  enabled?: boolean;
  config?: TiltDriveConfig;
}
export interface TiltDriveState extends TiltAngles, DriveCommand {
  panic: boolean;
  sensorAvailable: boolean;
  zeroHere(): void;
  resetZero(): void;
  stopNow(): void;
}

/** Lazy-load native sensors so an APK missing expo-sensors safely stays motionless. */
export function createExpoTiltSensorSource(): TiltSensorSource {
  try {
    const sensors = require('expo-sensors');
    const motion = sensors.DeviceMotion;
    const accelerometer = sensors.Accelerometer;
    const module = motion?.isAvailableAsync ? motion : accelerometer;
    if (!module?.addListener) return { available: false, subscribe: () => () => {} };
    module.setUpdateInterval?.(TILT_SENSOR_INTERVAL_MS);
    return {
      available: true,
      subscribe(callback) {
        const kind = module === motion ? 'deviceMotion' : 'accelerometer';
        const subscription = module.addListener((event: any) => {
          // Sign/unit conventions differ per expo source: see gravityFromExpoEvent (never the gravity-free `acceleration`).
          const gravity = gravityFromExpoEvent(event, kind);
          if (gravity) callback(gravity, rawAccelFromExpoEvent(event, kind) ?? gravity);
        });
        return () => subscription?.remove?.();
      },
    };
  } catch {
    return { available: false, subscribe: () => () => {} };
  }
}

export function useTiltDrive({ source, teleop, deadmanHeld, enabled = true, config = DEFAULT_TILT_CONFIG }: UseTiltDriveOptions): TiltDriveState {
  const sourceRef = useRef<TiltSensorSource>(source ?? createExpoTiltSensorSource());
  const teleopRef = useRef(teleop); teleopRef.current = teleop;
  const [angles, setAngles] = useState<TiltAngles>({ pitchDeg: 0, rollDeg: 0 });
  const [zero, setZero] = useState<TiltAngles>({ pitchDeg: 0, rollDeg: 0 });
  const [sensorAvailable, setSensorAvailable] = useState(sourceRef.current.available !== false);
  const [appActive, setAppActive] = useState(AppState.currentState === 'active');
  const [panic, setPanic] = useState(false);
  const panicRef = useRef(false), needsReleaseRef = useRef(false), accelPrev = useRef<Acceleration | null>(null);
  const sampleAt = useRef(0), raw = useRef<Acceleration | null>(null), anglesRef = useRef<TiltAngles>({ pitchDeg: 0, rollDeg: 0 });
  const previousCommand = useRef<DriveCommand>({ vx: 0, wz: 0, active: false });
  // RN 0.88 types AppState.currentState as `string | null | undefined`; only compared against 'active'.
  const appState = useRef<AppStateStatus | string | null | undefined>(AppState.currentState);
  // stopped = no motion is armed: true at mount (nothing to stop yet), false from the moment the deadman engages.
  const stopped = useRef(true), deadmanRef = useRef(deadmanHeld); deadmanRef.current = deadmanHeld;
  const enabledRef = useRef(enabled); enabledRef.current = enabled;
  const zeroHere = useCallback(() => setZero(anglesRef.current), []);
  const resetZero = useCallback(() => setZero({ pitchDeg: 0, rollDeg: 0 }), []);
  const stopNow = useCallback(() => { stopped.current = true; previousCommand.current = { vx: 0, wz: 0, active: false }; void teleopRef.current.sendDrive(0, 0); }, []);
  const sendStopOnce = useCallback(() => {
    if (!stopped.current) { stopped.current = true; previousCommand.current = { vx: 0, wz: 0, active: false }; void teleopRef.current.sendDrive(0, 0); }
  }, []);

  useEffect(() => {
    if (!enabled || !deadmanHeld || !sensorAvailable || !appActive || appState.current !== 'active' || needsReleaseRef.current) { sendStopOnce(); return; }
    stopped.current = false;   // deadman engaged: the next release/background/stale/unmount sends exactly one stop
    return () => sendStopOnce();
  }, [enabled, deadmanHeld, sensorAvailable, appActive, sendStopOnce]);

  useEffect(() => {
    if (!enabled || !sensorAvailable) return;
    let unsubscribe = () => {};
    try {
      unsubscribe = sourceRef.current.subscribe((sample, rawAccel) => {
        sampleAt.current = Date.now(); raw.current = sample;
        const shake = rawAccel ?? sample;   // the fused gravity never "shakes": detect on the raw accelerometer
        if (isPanicShake(accelPrev.current, shake)) { panicRef.current = true; needsReleaseRef.current = true; setPanic(true); }
        accelPrev.current = shake;
        const calculated = anglesFromGravity(sample.x, sample.y, sample.z);
        const filtered = emaFilter(anglesRef.current, calculated, TILT_EMA_ALPHA);
        anglesRef.current = filtered; setAngles(filtered);
      });
    } catch { setSensorAvailable(false); }
    return () => unsubscribe();
  }, [enabled, sensorAvailable]);

  useEffect(() => {
    const subscription = AppState.addEventListener('change', (next) => {
      appState.current = next;
      setAppActive(next === 'active');
      if (next !== 'active') sendStopOnce();
    });
    return () => subscription.remove();
  }, [sendStopOnce]);

  useEffect(() => {
    if (!enabled || !deadmanHeld || !sensorAvailable || !appActive || appState.current !== 'active' || needsReleaseRef.current) { sendStopOnce(); return; }
    const timer = setInterval(() => {
      if (Date.now() - sampleAt.current > 300 || !raw.current || panicRef.current || !deadmanRef.current || !enabledRef.current || appState.current !== 'active') { sendStopOnce(); return; }
      const target = computeTiltDrive(anglesRef.current, zero, true, config);
      const command = slewLimit(previousCommand.current, target, 100, TILT_SLEW_V_MPS2, TILT_SLEW_W_RADPS2);
      previousCommand.current = command; stopped.current = false;
      void teleopRef.current.sendDrive(command.vx, command.wz);
    }, 100);
    return () => clearInterval(timer);
  }, [enabled, deadmanHeld, sensorAvailable, appActive, zero, config, sendStopOnce]);

  useEffect(() => {
    if (!deadmanHeld) {
      if (needsReleaseRef.current) { needsReleaseRef.current = false; panicRef.current = false; setPanic(false); }
      sendStopOnce();
    }
  }, [deadmanHeld, sendStopOnce]);

  return { ...angles, ...previousCommand.current, panic, sensorAvailable, zeroHere, resetZero, stopNow };
}
