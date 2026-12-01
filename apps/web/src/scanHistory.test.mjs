import test from 'node:test'; import assert from 'node:assert/strict';
import { createScanHistory } from './scanHistory.mjs';
test('deduplicates unchanged snapshots and caps history', () => {
  const h = createScanHistory(2); const map = { cells: [0] }, pose = { row: 0 };
  h.push(map, pose, 0); h.push(map, pose, 0); assert.equal(h.entries.length, 1);
  h.push(map, pose, 25); h.push(map, pose, 50); assert.equal(h.entries.length, 2); assert.equal(h.entries[0].coverage, 25);
});
