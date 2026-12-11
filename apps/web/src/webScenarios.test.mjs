/**
 * Scenario Test Suite for Web UI Logic (Status Banners, Fault Mappings, Map Export, Viewport Maths)
 * Path: apps/web/src/webScenarios.test.mjs
 */

import test from 'node:test';
import assert from 'node:assert/strict';
import { getFriendlyStatus, describeFaultReason, scanChipParts } from './statusMapping.ts';
import { mapExportPayload } from './mapExport.ts';

// Rework 3 item 1 (honesty): with no telemetry / no scan payload the cockpit
// must render explicit "no data" labels — never a fabricated 0% / 0 that
// reads like a real coverage or frontier reading while offline.
test('Scan chip honesty: no telemetry => no coverage/frontier/wall numbers', () => {
  for (const scan of [null, undefined]) {
    const parts = scanChipParts(scan);
    assert.equal(parts.coverage, null, `coverage must be null (scan=${scan})`);
    assert.equal(parts.frontiers, null, `frontiers must be null (scan=${scan})`);
    assert.equal(parts.walls, null, `walls must be null (scan=${scan})`);
  }
  // Partial payloads stay honest per-field (a scan may report coverage but
  // not yet wall edges).
  const partial = scanChipParts({ coverage_pct: 0, frontier_count: 0 });
  assert.equal(partial.coverage, 0);   // a REAL zero from a real payload
  assert.equal(partial.frontiers, 0);
  assert.equal(partial.walls, null);
  const full = scanChipParts({ coverage_pct: 42, frontier_count: 3, wall_edges: 12 });
  assert.deepEqual(full, { coverage: 42, frontiers: 3, walls: 12 });
});

test('Status Banner - Emergency Stop latched takes top priority', () => {
  const status = getFriendlyStatus({
    robotState: 'FAULT_ESTOP',
    mode: 'MANUAL',
    stage: 'IDLE',
    faultMask: 0x01,
  });
  assert.equal(status.severity, 'danger');
  assert.equal(status.isEstopLatched, true);
  assert.equal(status.requiresRecover, true);
  assert.equal(status.headline, 'Emergency Stop Active');
});

test('Status Banner - FAULT_LINK and cleared-link stillness guidance', () => {
  const fault = getFriendlyStatus({ robotState: 'FAULT_LINK', mode: 'MANUAL', stage: 'IDLE' });
  assert.equal(fault.headline, 'Connection lost');
  assert.match(fault.nextAction, /continues by itself/);
  assert.doesNotMatch(fault.nextAction, /\bARM\b|DISARM/);   // no ARM/DISARM buttons any more (2026-12-09)
  const cleared = getFriendlyStatus({ robotState: 'DISARMED', mode: 'MANUAL', stage: 'IDLE', postLinkDisarm: true });
  assert.equal(cleared.headline, 'Keep the car still');
  assert.match(cleared.nextAction, /2 seconds/);
});

test('Status Banner - firmware FAULT_SENSOR explains sensor and battery cut-off', () => {
  const fault = getFriendlyStatus({ robotState: 'FAULT_SENSOR', mode: 'MANUAL', stage: 'IDLE' });
  assert.equal(fault.headline, 'Sensor or battery safety fault');
  assert.match(fault.nextAction, /sonar readings and the battery/);
});

test('Status Banner - Hardware & Autonomy Fault plain language mapping', () => {
  const cases = [
    { needle: 'no exit found on perimeter', expected: 'No Exit Found' },
    { needle: 'goal unreachable: path blocked by confirmed wall', expected: 'Target Unreachable' },
    { needle: 'link lost with car firmware', expected: 'Connection Lost' },
    { needle: 'escape not confirmed outside boundary', expected: 'Exit Not Confirmed' },
    { needle: 'arrival not confirmed at destination', expected: 'Arrival Not Confirmed' },
  ];

  for (const c of cases) {
    const status = getFriendlyStatus({
      robotState: 'FAULT',
      mode: 'SCAN',
      stage: 'FAULT',
      faultReason: c.needle,
    });
    assert.equal(status.severity, 'danger');
    assert.equal(status.requiresRecover, true);
    assert.equal(status.headline, c.expected);
  }
});

test('Status Banner - Scan Complete vs Scan Incomplete states', () => {
  const complete = getFriendlyStatus({
    robotState: 'DISARMED',
    mode: 'SCAN',
    stage: 'SCAN_COMPLETE',
    scan: { coverage_pct: 100, wall_edges: 24, reachable_cells: 16, surveyed_cells: 16, known_edges: 40, frontier_count: 0 },
  });
  assert.equal(complete.severity, 'success');
  assert.equal(complete.headline, 'Scan complete');
  assert.equal(complete.requiresRecover, false);

  const incomplete = getFriendlyStatus({
    robotState: 'DISARMED',
    mode: 'SCAN',
    stage: 'SCAN_INCOMPLETE',
    scan: { coverage_pct: 65, wall_edges: 12, reachable_cells: 16, surveyed_cells: 10, known_edges: 25, frontier_count: 2, reason: 'Time limit exceeded' },
  });
  assert.equal(incomplete.severity, 'warning');
  assert.equal(incomplete.headline, 'Scan incomplete');
  assert.equal(incomplete.description, 'Some maze edges are still unconfirmed, so the saved map is incomplete.');
  assert.match(incomplete.nextAction, /Go to a cell or Escape/);
  assert.equal(incomplete.requiresRecover, false);
});

test('Status Banner - Sensor Alert when valid=false', () => {
  const invalidSensor = getFriendlyStatus({
    robotState: 'ARMED',
    mode: 'MANUAL',
    stage: 'IDLE',
    valid: false,
  });
  assert.equal(invalidSensor.severity, 'danger');
  assert.equal(invalidSensor.headline, 'Sensor Alert');
  assert.equal(invalidSensor.requiresRecover, true);
});

test('Map Export - Payload serialization', () => {
  const payload = mapExportPayload({
    rows: 4,
    cols: 4,
    cell_pitch_m: 0.365,
    walls: { '0,0,E': 1 },
    pose: { r: 0, c: 0, heading: 0 },
    scan: { coverage_pct: 100 },
    timestamp: '2026-11-22T20:00:00Z',
  });
  assert.equal(payload.rows, 4);
  assert.equal(payload.cols, 4);
  assert.equal(payload.cell_pitch_m, 0.365);
  assert.equal(payload.timestamp, '2026-11-22T20:00:00Z');
});

test('Keyboard Teleop Differential Kinematics Contract', () => {
  // Arrow key contract matching bridge differential drive
  const computeDriveContract = (held, speed, turnGain = 3) => {
    let vx = 0; let wz = 0;
    if (held.has('ArrowUp')) vx += speed;
    if (held.has('ArrowDown')) vx -= speed;
    if (held.has('ArrowLeft')) wz += speed * turnGain;
    if (held.has('ArrowRight')) wz -= speed * turnGain;
    return { vx, wz };
  };

  const speed = 0.2;
  const fwd = computeDriveContract(new Set(['ArrowUp']), speed);
  assert.equal(fwd.vx, 0.2);
  assert.equal(fwd.wz, 0);

  const bwd = computeDriveContract(new Set(['ArrowDown']), speed);
  assert.equal(bwd.vx, -0.2);
  assert.equal(bwd.wz, 0);

  const left = computeDriveContract(new Set(['ArrowLeft']), speed);
  assert.equal(left.vx, 0);
  assert.ok(Math.abs(left.wz - 0.6) < 1e-9);

  const right = computeDriveContract(new Set(['ArrowRight']), speed);
  assert.equal(right.vx, 0);
  assert.ok(Math.abs(right.wz - (-0.6)) < 1e-9);
});

test('Status Banner - "No maze detected" in an open room (real car, 2026-12-08)', () => {
  const base = {
    robotState: 'ARMED', mode: 'SCAN', stage: 'SCAN_INCOMPLETE',
    scan: { coverage_pct: 10, frontier_count: 3, reachable_cells: 16, surveyed_cells: 1, known_edges: 2, wall_edges: 0, reason: 'Markov recovery unresolved after 5 steps' },
  };
  const open = getFriendlyStatus({ ...base, sonarMm: { front: 1506, left: 2672, right: 0 } });
  assert.equal(open.headline, 'No maze detected');
  assert.equal(open.nextAction, 'Put the car inside the maze and tap its square.');
  assert.equal(open.requiresRecover, true);
  assert.equal(getFriendlyStatus({ ...base, sonarMm: { front: 169, left: 1200, right: 0 } }).headline, 'Scan incomplete');
  assert.notEqual(getFriendlyStatus({ ...base, stage: 'FAULT', faultReason: 'link lost', sonarMm: { front: 0, left: 0, right: 0 } }).headline, 'No maze detected');
  assert.notEqual(getFriendlyStatus({ ...base, telemetryFreshness: 'stale', sonarMm: { front: 0, left: 0, right: 0 } }).headline, 'No maze detected');
});

test('Status Banner - RECONNECTING: the car continues by itself; E-STOP still wins (2026-12-09)', () => {
  const r = getFriendlyStatus({ robotState: 'FAULT_LINK', mode: 'SCAN', stage: 'RECONNECTING', faultReason: 'link lost' });
  assert.equal(r.headline, 'Reconnecting...');
  assert.equal(r.requiresRecover, false);
  const armed = getFriendlyStatus({ robotState: 'ARMED', mode: 'SCAN', stage: 'RECONNECTING' });
  assert.equal(armed.headline, 'Reconnecting...');
  const estop = getFriendlyStatus({ robotState: 'FAULT_ESTOP', mode: 'SCAN', stage: 'RECONNECTING' });
  assert.equal(estop.isEstopLatched, true);
});

test('Status Banner - no guidance tells the owner to press ARM, DISARM or Recover (2026-12-09)', async () => {
  const { en } = await import('./i18n/en.ts');
  const walk = (node, path) => Object.entries(node).flatMap(([k, v]) =>
    typeof v === 'string' ? [[`${path}.${k}`, v]] : walk(v, `${path}.${k}`));
  const offenders = walk(en.status, 'status').filter(([, v]) => /\bpress (ARM|DISARM|Recover)\b|\bre-arm\b|Arm Motors/i.test(v));
  assert.deepEqual(offenders, []);
});
