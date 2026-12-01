import test from 'node:test';
import assert from 'node:assert';
import {
  computeXorChecksum,
  formatCommand,
  parseFrame,
  parseTelemetry,
  decodeFaultBits,
  FAULT_COMMAND_TIMEOUT,
  FAULT_SONAR_STALE,
  FAULT_OBSTACLE_INHIBIT,
  FAULT_CONTROLLER,
} from './index.js';

test('checksum computation matches protocol spec', () => {
  const chk = computeXorChecksum('HELLO 1');
  assert.strictEqual(chk.length, 2);
  const formatted = formatCommand('HELLO 1');
  assert.strictEqual(formatted, `HELLO 1*${chk}\n`);

  // Known checksum tests
  assert.strictEqual(computeXorChecksum('STOP 1'), '09');
  assert.strictEqual(computeXorChecksum('ARM 2'), '4C');
});

test('formatCommand produces standard PAYLOAD*HH\\n format', () => {
  const cmd = formatCommand('DRIVE 4 150 -150');
  assert.match(cmd, /^DRIVE 4 150 -150\*[0-9A-F]{2}\n$/);
});

test('parse valid telemetry frame', () => {
  const line = formatCommand('T 1200 1 ARMED 100 102 350 1 0 150 150');
  const parsed = parseFrame(line);
  assert.strictEqual(parsed.valid, true);
  assert.strictEqual(parsed.verb, 'T');
  const telem = parseTelemetry(parsed.fields!);
  assert.notStrictEqual(telem, null);
  assert.strictEqual(telem?.ms, 1200);
  assert.strictEqual(telem?.ack, 1);
  assert.strictEqual(telem?.state, 'ARMED');
  assert.strictEqual(telem?.ticksL, 100);
  assert.strictEqual(telem?.ticksR, 102);
  assert.strictEqual(telem?.rangeMm, 350);
  assert.strictEqual(telem?.valid, true);
  assert.strictEqual(telem?.fault, 0);
  assert.strictEqual(telem?.pwmL, 150);
  assert.strictEqual(telem?.pwmR, 150);
});

test('reject invalid checksum', () => {
  const line = 'DRIVE 1 200 200*00\n';
  const parsed = parseFrame(line);
  assert.strictEqual(parsed.valid, false);
  assert.strictEqual(parsed.error, 'CHECKSUM_MISMATCH');
});

test('reject missing checksum delimiter', () => {
  const line = 'DRIVE 1 200 200\n';
  const parsed = parseFrame(line);
  assert.strictEqual(parsed.valid, false);
  assert.strictEqual(parsed.error, 'NO_CHECKSUM');
});

test('telemetry parser rejects incomplete fields', () => {
  const telem = parseTelemetry(['1200', '1', 'ARMED', '100']);
  assert.strictEqual(telem, null);
});

test('telemetry parser handles fault bitmask and negative pwm', () => {
  const telem = parseTelemetry(['5000', '12', 'FAULT', '-45', '-45', '80', '1', '16', '-180', '-180']);
  assert.notStrictEqual(telem, null);
  assert.strictEqual(telem?.state, 'FAULT');
  assert.strictEqual(telem?.fault, 16);
  assert.strictEqual(telem?.pwmL, -180);
  assert.strictEqual(telem?.pwmR, -180);
  assert.strictEqual(telem?.ticksL, -45);
});

test('telemetry parser handles optional extended fields (left/right sonars and battery)', () => {
  const telem = parseTelemetry(['6000', '15', 'ARMED', '200', '200', '350', '1', '0', '100', '100', '420', '380', '7400']);
  assert.notStrictEqual(telem, null);
  assert.strictEqual(telem?.rangeMm, 350);
  assert.strictEqual(telem?.leftRangeMm, 420);
  assert.strictEqual(telem?.rightRangeMm, 380);
  assert.strictEqual(telem?.batteryMv, 7400);
});

test('decodeFaultBits correctly maps bitmask to DecodedFaults', () => {
  // Clean state
  const clean = decodeFaultBits(0);
  assert.strictEqual(clean.hasFault, false);
  assert.strictEqual(clean.commandTimeout, false);
  assert.strictEqual(clean.sonarStale, false);
  assert.strictEqual(clean.obstacleInhibit, false);
  assert.strictEqual(clean.controllerFault, false);

  // Command timeout (0x01)
  const to = decodeFaultBits(FAULT_COMMAND_TIMEOUT);
  assert.strictEqual(to.hasFault, true);
  assert.strictEqual(to.commandTimeout, true);
  assert.strictEqual(to.sonarStale, false);

  // Obstacle inhibit + Sonar stale (0x04 | 0x02 = 0x06)
  const obs = decodeFaultBits(FAULT_OBSTACLE_INHIBIT | FAULT_SONAR_STALE);
  assert.strictEqual(obs.hasFault, true);
  assert.strictEqual(obs.obstacleInhibit, true);
  assert.strictEqual(obs.sonarStale, true);
  assert.strictEqual(obs.commandTimeout, false);

  // Controller fault (0x08)
  const ctrl = decodeFaultBits(FAULT_CONTROLLER);
  assert.strictEqual(ctrl.controllerFault, true);
});
