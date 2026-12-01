/**
 * D-pad direction contract (RTL rework 2, item 1 — safety-critical):
 * physical layout + commands must be locale-independent, and the LEFT button
 * must send the LEFT command (identical to keyboard ArrowLeft, +wz =
 * counter-clockwise) in BOTH English and Arabic. Also covers the bidi
 * isolation of direction-arrow runs and A→B route labels.
 */
import test from 'node:test';
import assert from 'node:assert/strict';
import { DPAD_GRID, DPAD_GLYPHS, dpadCommand, dpadDirectionAttr } from './dpadCommands.ts';
import { splitLtrRuns } from './bidiIsolate.ts';

// Reference copy of the keyboard contract from keyboardDrive.ts (the module
// itself cannot load in strip-only node because of its TS parameter property,
// same reason webScenarios.test.mjs keeps an inline copy): +wz on ArrowLeft
// is a counter-clockwise (left) turn, matching the bridge differential drive.
const computeDriveContract = (held, speed, turnGain = 3) => {
  let vx = 0; let wz = 0;
  if (held.has('ArrowUp')) vx += speed;
  if (held.has('ArrowDown')) vx -= speed;
  if (held.has('ArrowLeft')) wz += speed * turnGain;
  if (held.has('ArrowRight')) wz -= speed * turnGain;
  return { vx, wz };
};

const SPEED = 0.5;

test('D-pad: the left button sends the LEFT command in EN and AR', () => {
  for (const locale of ['en', 'ar']) {
    const cmd = dpadCommand('left', SPEED);
    // +wz is a counter-clockwise (left) turn — identical to keyboard ArrowLeft.
    assert.deepEqual(cmd, computeDriveContract(new Set(['ArrowLeft']), SPEED), `locale=${locale}`);
    assert.equal(cmd.vx, 0, `locale=${locale}`);
    assert.ok(cmd.wz > 0, `locale=${locale}`);
  }
});

test('D-pad: every button maps to the matching keyboard command', () => {
  const pairs = [
    ['up', 'ArrowUp'],
    ['down', 'ArrowDown'],
    ['left', 'ArrowLeft'],
    ['right', 'ArrowRight'],
  ];
  for (const [button, key] of pairs) {
    assert.deepEqual(dpadCommand(button, SPEED), computeDriveContract(new Set([key]), SPEED), button);
  }
  assert.deepEqual(dpadCommand('stop', SPEED), { vx: 0, wz: 0 });
  // Turn gain matches the D-pad constant used at render time.
  assert.deepEqual(dpadCommand('left', 1), { vx: 0, wz: 3 });
});

test('D-pad: layout, glyphs and direction never mirror (LTR island in every locale)', () => {
  for (const locale of ['en', 'ar']) {
    assert.equal(dpadDirectionAttr(locale), 'ltr', `locale=${locale}`);
  }
  // Row-major grid: 'left' sits in row 2 column 1 — the physically-LEFT slot
  // once the grid renders in its dir="ltr" island; 'right' is column 3.
  assert.equal(DPAD_GRID.indexOf('left'), 3);
  assert.equal(DPAD_GRID.indexOf('right'), 5);
  assert.equal(DPAD_GRID.indexOf('stop'), 4);
  // Each glyph matches the command it labels (left button shows ◀, not ▶).
  assert.equal(DPAD_GLYPHS.left, '◀');
  assert.equal(DPAD_GLYPHS.right, '▶');
  assert.equal(DPAD_GLYPHS.up, '▲');
  assert.equal(DPAD_GLYPHS.down, '▼');
});

test('bidi: arrow runs and A→B route labels isolate as LTR inside Arabic', () => {
  const hint = splitLtrRuns('استمر بالضغط على ← ↑ → ↓ للقيادة');
  assert.deepEqual(hint.find((s) => s.ltr), { text: '← ↑ → ↓', ltr: true });

  const route = splitLtrRuns('جولة ذاتية من A→B أو جولة خروج');
  assert.deepEqual(route.find((s) => s.ltr), { text: 'A→B', ltr: true });

  const course = splitLtrRuns('المسار: (0,0) → (3,5)');
  assert.deepEqual(course.find((s) => s.ltr), { text: '(0,0) → (3,5)', ltr: true });

  // Round-trip: the segments reassemble into the original string.
  for (const text of ['استمر بالضغط على ← ↑ → ↓ للقيادة', 'المسار: (0,0) → (3,5)', 'no arrows here']) {
    assert.equal(splitLtrRuns(text).map((s) => s.text).join(''), text);
  }
});
