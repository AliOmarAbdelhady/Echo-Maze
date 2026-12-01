/**
 * Scenario Test Suite for Mobile Client Logic
 * Path: apps/mobile/__tests__/logic/scenarioMobile.test.ts
 */

import {
  computeTiltDrive,
  DEFAULT_TILT_CONFIG,
  panicLatchStep,
  slewLimit,
} from '../../src/logic/tiltDrive';
import {
  normalizeHost,
  getGatewayHost,
  getGatewayHttpUrl,
  getGatewayWsUrl,
  nextReconnectDelay,
  MAX_RECONNECT_DELAY_MS,
} from '../../connection';
import { parseIntent, describeIntent } from '@rc-car/assistant-core';

describe('Mobile Tilt Drive Scenarios', () => {
  const tilted = (pitchDeg: number, rollDeg = 0) => ({ pitchDeg, rollDeg });

  test('Flat phone (within deadband) produces zero velocity and active=false', () => {
    // 0 degrees pitch & roll
    const res = computeTiltDrive(tilted(0, 0), tilted(0, 0), true);
    expect(res.vx).toBe(0);
    expect(res.wz).toBe(0);
    expect(res.active).toBe(false);

    // 5 degrees (within 8 degree deadzone)
    const deadband = computeTiltDrive(tilted(5, 5), tilted(0, 0), true);
    expect(deadband.vx).toBe(0);
    expect(deadband.wz).toBe(0);
    expect(deadband.active).toBe(false);
  });

  test('Deadman touch release immediately cuts velocity to 0', () => {
    // Under full forward/turn tilt, releasing the deadman switch (held=false) produces 0
    const res = computeTiltDrive(tilted(30, 20), tilted(0, 0), false);
    expect(res.vx).toBe(0);
    expect(res.wz).toBe(0);
    expect(res.active).toBe(false);
  });

  test('Calibration offset zeros out phone resting angle', () => {
    // Resting angle in hands: pitch 22 deg, roll -10 deg
    const calib = tilted(22, -10);
    // When held at calibrated angle, movement is zero
    const res = computeTiltDrive(tilted(22, -10), calib, true);
    expect(res.vx).toBe(0);
    expect(res.wz).toBe(0);
    expect(res.active).toBe(false);

    // Tilting 15 deg further forward (total 37 deg) commands forward drive
    const fwd = computeTiltDrive(tilted(37, -10), calib, true);
    expect(fwd.vx).toBeGreaterThan(0);
    expect(fwd.active).toBe(true);
  });

  test('Panic shake latch persists until deadman release', () => {
    // Initial state: not latched
    let state = { latched: false, needsRelease: false };

    // Panic shake triggered while deadman held
    state = panicLatchStep(state, true, true);
    expect(state.latched).toBe(true);
    expect(state.needsRelease).toBe(true);

    // Panic shake stopped, but deadman STILL held -> remains latched
    state = panicLatchStep(state, false, true);
    expect(state.latched).toBe(true);
    expect(state.needsRelease).toBe(true);

    // Deadman released -> latch clears
    state = panicLatchStep(state, false, false);
    expect(state.latched).toBe(false);
    expect(state.needsRelease).toBe(false);
  });

  test('Slew rate limiting prevents instant motor torque spikes', () => {
    const prev = { vx: 0.0, wz: 0.0, active: false };
    const target = { vx: 0.5, wz: 2.0, active: true };
    // At dt=50ms, a_max=1.0 m/s^2, max delta_v = 0.05
    const slewed = slewLimit(prev, target, 50, 1.0, 4.0);
    expect(slewed.vx).toBeCloseTo(0.05);
    expect(slewed.wz).toBeCloseTo(0.2);
  });
});

describe('Mobile Gateway Input & Offline Resilience', () => {
  test('Gateway URL normalization handles protocols, slashes, ports, and defaults', () => {
    expect(normalizeHost('http://10.0.0.42:8000/')).toBe('10.0.0.42:8000');
    expect(normalizeHost('ws://192.168.4.1/')).toBe('192.168.4.1');
    expect(normalizeHost('  echomaze.local:8090/  ')).toBe('echomaze.local:8090');
    expect(normalizeHost('')).toBe('echomaze.local');

    // Default port assignment
    expect(getGatewayHost('10.0.0.42')).toBe('10.0.0.42:8080');
    expect(getGatewayHost('10.0.0.42:9090')).toBe('10.0.0.42:9090');

    // Generated endpoints
    expect(getGatewayHttpUrl('10.0.0.42', '/api/mode')).toBe('http://10.0.0.42:8080/api/mode');
    expect(getGatewayWsUrl('10.0.0.42', 'ws/teleop')).toBe('ws://10.0.0.42:8080/ws/teleop');
  });

  test('Exponential backoff schedule caps at MAX_RECONNECT_DELAY_MS', () => {
    let delay = 1000;
    const delays: number[] = [];
    for (let i = 0; i < 6; i++) {
      delay = nextReconnectDelay(delay);
      delays.push(delay);
    }
    expect(delays).toEqual([2000, 4000, 8000, MAX_RECONNECT_DELAY_MS, MAX_RECONNECT_DELAY_MS, MAX_RECONNECT_DELAY_MS]);
  });
});

describe('Mobile Assistant Multilingual Flow', () => {
  test('Voice / Text intent parsing integration for English and Arabic', () => {
    const ctx = { rows: 4, cols: 4 };

    // English
    const enScan = parseIntent('start scan', ctx);
    expect(enScan).toEqual({ kind: 'scan' });
    expect(describeIntent(enScan, 'en')).toContain('Starting a scan');

    // Arabic
    const arScan = parseIntent('استكشف المتاهة', ctx);
    expect(arScan).toEqual({ kind: 'scan' });
    expect(describeIntent(arScan, 'ar')).toContain('سأبدأ المسح');

    // Emergency STOP
    const arStop = parseIntent('وقف حالا', ctx);
    expect(arStop).toEqual({ kind: 'stop' });
    expect(describeIntent(arStop, 'ar')).toBe('إيقاف.');
  });
});
