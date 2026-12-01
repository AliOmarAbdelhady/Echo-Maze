/**
 * Unit Test Suite for Honest Telemetry Formatting
 *
 * Verifies that offline/unconnected states render honest non-numeric
 * placeholders ('— mV', '(no data)', 'F: —') with zero digits, and that
 * last-known values while disconnected are marked stale with their age
 * (muted 'stale N s') instead of looking live.
 * Path: apps/web/src/telemetryFormat.test.mjs
 */

import test from 'node:test';
import assert from 'node:assert/strict';
import {
  calculateBatterySoc,
  formatBattery,
  formatSonar,
  staleAgeLabel,
} from './telemetryFormat.ts';

test('Hardware Honesty: offline with no telemetry renders no numeric battery values', () => {
  // Never received telemetry (freshness 'none') — value unknown
  const never = formatBattery(undefined, 'none');
  assert.equal(never.freshness, 'none');
  assert.equal(never.text, '— mV');
  assert.equal(never.subtext, '(no data)');
  assert.doesNotMatch(never.text, /\d/);
  assert.doesNotMatch(never.subtext, /\d/);

  // Connected link but still no frame arrived — still no numbers
  const connectedNoFrame = formatBattery(undefined, 'none');
  assert.equal(connectedNoFrame.text, '— mV');
  assert.doesNotMatch(connectedNoFrame.subtext, /\d/);

  // Residual cached value must NOT be shown as data when link never delivered
  const neverWithResidual = formatBattery(7820, 'none');
  assert.equal(neverWithResidual.freshness, 'none');
  assert.equal(neverWithResidual.text, '— mV');
  assert.equal(neverWithResidual.subtext, '(no data)');
  assert.doesNotMatch(neverWithResidual.text, /\d/);
  assert.doesNotMatch(neverWithResidual.subtext, /\d/);

  // Zero reading is not a reading
  const zero = formatBattery(0, 'live');
  assert.equal(zero.freshness, 'none');
  assert.equal(zero.text, '— mV');
  assert.doesNotMatch(zero.subtext, /\d/);
});

test('Hardware Honesty: offline with no telemetry renders no numeric sonar values', () => {
  const sensors = ['F', 'L', 'R'];
  for (const s of sensors) {
    // Unset reading
    const unset = formatSonar(s, undefined, 'none');
    assert.equal(unset.freshness, 'none');
    assert.equal(unset.text, `${s}: —`);
    assert.doesNotMatch(unset.text, /\d/);

    // Residual/placeholder reading must not look like data
    const residual = formatSonar(s, 450, 'none');
    assert.equal(residual.freshness, 'none');
    assert.equal(residual.text, `${s}: —`);
    assert.doesNotMatch(residual.text, /\d/);

    // Zero reading is not a reading
    const zero = formatSonar(s, 0, 'live');
    assert.equal(zero.freshness, 'none');
    assert.equal(zero.text, `${s}: —`);
    assert.doesNotMatch(zero.text, /\d/);
  }
});

test('Hardware Honesty: last-known values while disconnected are marked stale with age', () => {
  const battery = formatBattery(7820, 'stale', 12);
  assert.equal(battery.freshness, 'stale');
  assert.equal(battery.text, '7820 mV');
  assert.equal(battery.subtext, '(stale 12 s)');
  assert.equal(battery.soc, 76);

  const front = formatSonar('F', 450, 'stale', 12);
  assert.equal(front.freshness, 'stale');
  assert.equal(front.text, 'F: 450 mm · stale 12 s');
  assert.equal(front.valueMm, 450);

  const left = formatSonar('L', 420, 'stale', 3);
  assert.equal(left.text, 'L: 420 mm · stale 3 s');
  const right = formatSonar('R', 380, 'stale', 90);
  assert.equal(right.text, 'R: 380 mm · stale 90 s');

  // Age is floored at 1 s so a just-dropped link still says 'stale'
  assert.equal(staleAgeLabel(0.2), 'stale 1 s');
});

test('Hardware Honesty: connected state with live telemetry renders numbers', () => {
  const liveBat = formatBattery(7820, 'live');
  assert.equal(liveBat.freshness, 'live');
  assert.equal(liveBat.text, '7820 mV');
  assert.equal(liveBat.subtext, '(76%)');
  assert.equal(liveBat.soc, 76);
  assert.match(liveBat.text, /\d+/);
  assert.match(liveBat.subtext, /\d+%/);

  const liveFront = formatSonar('F', 450, 'live');
  assert.equal(liveFront.freshness, 'live');
  assert.equal(liveFront.text, 'F: 450 mm');
  assert.equal(liveFront.valueMm, 450);
  assert.match(liveFront.text, /F: \d+ mm/);

  const liveLeft = formatSonar('L', 420, 'live');
  assert.equal(liveLeft.text, 'L: 420 mm');
  assert.equal(liveLeft.valueMm, 420);

  const liveRight = formatSonar('R', 380, 'live');
  assert.equal(liveRight.text, 'R: 380 mm');
  assert.equal(liveRight.valueMm, 380);
});

test('Battery SOC interpolation logic', () => {
  assert.equal(calculateBatterySoc(0), 0);
  assert.equal(calculateBatterySoc(6500), 0);
  assert.equal(calculateBatterySoc(6600), 0);
  assert.equal(calculateBatterySoc(8400), 100);
  assert.equal(calculateBatterySoc(8500), 100);
  assert.equal(calculateBatterySoc(7800), 75);
});
