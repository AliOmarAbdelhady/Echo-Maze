import { useCallback, useEffect, useRef, useState } from 'react';
import { AppState, type AppStateStatus } from 'react-native';
import { anglesFromGravity, gravityFromExpoEvent, computeTiltDrive, DEFAULT_TILT_CONFIG, emaFilter, isPanicShake, slewLimit, type Acceleration, type DriveCommand, type TiltAngles, type TiltDriveConfig } from './tiltDrive';

export interface TiltSensorSource {
  available?: boolean;
  subscribe(callback: (sample: Acceleration) => void): () => void;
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
    module.setUpdateInterval?.(50);
    return {
      available: true,
      subscribe(callback) {
        const kind = module === motion ? 'deviceMotion' : 'accelerometer';
        const subscription = module.addListener((event: any) => {
          // Sign/unit conventions differ per expo source: see gravityFromExpoEvent (never the gravity-free `acceleration`).
          const gravity = gravityFromExpoEvent(event, kind);
          if (gravity) callback(gravity);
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
      unsubscribe = sourceRef.current.subscribe((sample) => {
        sampleAt.current = Date.now(); raw.current = sample;
        if (isPanicShake(accelPrev.current, sample)) { panicRef.current = true; needsReleaseRef.current = true; setPanic(true); }
        accelPrev.current = sample;
        const calculated = anglesFromGravity(sample.x, sample.y, sample.z);
        const filtered = emaFilter(anglesRef.current, calculated);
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
      const command = slewLimit(previousCommand.current, target, 100, 1.0, 4.0);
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
