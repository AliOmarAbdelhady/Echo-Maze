// Owner decision 2026-12-09: the car is always armed. Regression: the cockpit refused Scan/Escape/Go with
// "ARM motors first before starting Scan mode." before asking the gateway, which arms the car by itself.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { getFriendlyStatus } from './statusMapping.ts';
import { en } from './i18n/en.ts';

const app = readFileSync(new URL('./App.tsx', import.meta.url), 'utf8');

test('no mission handler is gated on the ARMED state', () => {
  assert.doesNotMatch(app, /ARM motors first/);
  for (const handler of ['handleScanStart', 'handleEscape', 'handleAutonomousGo']) {
    const body = app.slice(app.indexOf(`const ${handler} =`), app.indexOf('};', app.indexOf(`const ${handler} =`)));
    assert.ok(body.length > 0, handler);
    assert.doesNotMatch(body, /ARMED/, handler);
  }
});

test('the visible state words never say ARMED / DISARMED', () => {
  assert.equal(en.stateWords.ARMED, 'READY');
  assert.equal(en.stateWords.DISARMED, 'STARTING');
});

test("the brain's new 'place the car again' faults map to friendly texts", () => {
  for (const reason of [
    "the car's facing is unknown: place the car again (tap its square in Place the car)",
    'the car restarted: place the car again (tap its square in Place the car)',
  ]) {
    const s = getFriendlyStatus({ robotState: 'ARMED', autonomyStage: 'FAULT', faultReason: reason });
    assert.doesNotMatch(`${s.headline} ${s.description} ${s.nextAction}`, /\bDISARM|\bARM\b/);
    assert.notEqual(s.headline, '');
  }
});

test('there is no Recover button (owner decision 2026-12-09: recovery is automatic)', () => {
  const banner = readFileSync(new URL('./components/StatusBanner.tsx', import.meta.url), 'utf8');
  assert.doesNotMatch(banner, /btn-recover/);
  assert.doesNotMatch(app, /onRecoverClick/);
});
