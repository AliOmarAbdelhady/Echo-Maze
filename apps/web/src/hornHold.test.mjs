/** Horn hold-to-sound contract: on at press, repeated while held, off once at release. */
import test from 'node:test';
import assert from 'node:assert/strict';
import { HornHold, HORN_REPEAT_MS, isHornKey } from './hornHold.ts';

function fakeTimers() {
  const live = new Map();
  let next = 1;
  return {
    live,
    setInterval: (fn, ms) => { const id = next++; live.set(id, { fn, ms }); return id; },
    clearInterval: (id) => { live.delete(id); },
    tick: () => { for (const t of [...live.values()]) t.fn(); },
  };
}

test('press sends on at once and repeats it while held; release sends off once', () => {
  const sent = [];
  const t = fakeTimers();
  const horn = new HornHold({ send: (on) => sent.push(on), setInterval: t.setInterval, clearInterval: t.clearInterval });
  horn.press();
  assert.deepEqual(sent, [true]);
  assert.equal(horn.held, true);
  assert.equal([...t.live.values()][0].ms, HORN_REPEAT_MS);
  t.tick(); t.tick();
  assert.deepEqual(sent, [true, true, true]);
  horn.release();
  assert.deepEqual(sent, [true, true, true, false]);
  assert.equal(horn.held, false);
  assert.equal(t.live.size, 0, 'no repeat after release');
  t.tick();
  assert.deepEqual(sent, [true, true, true, false]);
});

test('double press keeps one repeat timer; release without press sends nothing', () => {
  const sent = [];
  const t = fakeTimers();
  const horn = new HornHold({ send: (on) => sent.push(on), setInterval: t.setInterval, clearInterval: t.clearInterval });
  horn.release();
  assert.deepEqual(sent, []);
  horn.press(); horn.press();
  assert.equal(t.live.size, 1);
  assert.deepEqual(sent, [true]);
  horn.release(); horn.release();
  assert.deepEqual(sent, [true, false]);
});

test('repeat period stays well inside the 400 ms horn lease', () => {
  assert.ok(HORN_REPEAT_MS * 2 < 400);
});

test('H is the horn key', () => {
  assert.equal(isHornKey({ code: 'KeyH' }), true);
  assert.equal(isHornKey({ key: 'H' }), true);
  assert.equal(isHornKey({ key: 'g', code: 'KeyG' }), false);
});
