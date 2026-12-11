import test from 'node:test';
import assert from 'node:assert/strict';
import { nextPlacement, validateMazeForm, MAZE_LIMITS } from './setupLogic.ts';

test('tap-to-place: first tap picks the square, a second tap on it turns the car clockwise', () => {
  let p = { row: 0, col: 0, heading: 0, picked: false };
  p = nextPlacement(p, 2, 1);
  assert.deepEqual(p, { row: 2, col: 1, heading: 0, picked: true });
  p = nextPlacement(p, 2, 1);
  assert.equal(p.heading, 1);
  p = nextPlacement(nextPlacement(nextPlacement(p, 2, 1), 2, 1), 2, 1);
  assert.equal(p.heading, 0);                                   // N -> E -> S -> W -> N
  p = nextPlacement({ ...p, heading: 2 }, 0, 3);
  assert.deepEqual(p, { row: 0, col: 3, heading: 2, picked: true });   // a new square keeps the facing
});

test('first tap on the default square (0,0) does not rotate', () => {
  assert.equal(nextPlacement({ row: 0, col: 0, heading: 0, picked: false }, 0, 0).heading, 0);
});

test('maze form limits match the brain (core/geometry.py)', () => {
  assert.equal(validateMazeForm({ rows: 4, cols: 4, innerMm: 350, wallMm: 15 }), '');
  assert.equal(validateMazeForm({ rows: 3, cols: 6, innerMm: 600, wallMm: 3 }), '');
  assert.match(validateMazeForm({ rows: 1, cols: 4, innerMm: 350, wallMm: 15 }), /Rows/);
  assert.match(validateMazeForm({ rows: 4, cols: 17, innerMm: 350, wallMm: 15 }), /Rows/);
  assert.match(validateMazeForm({ rows: 4.5, cols: 4, innerMm: 350, wallMm: 15 }), /Rows/);
  assert.match(validateMazeForm({ rows: 4, cols: 4, innerMm: 299, wallMm: 15 }), /Cell inside/);
  assert.match(validateMazeForm({ rows: 4, cols: 4, innerMm: 350, wallMm: 51 }), /Wall/);
  assert.match(validateMazeForm({ rows: 4, cols: 4, innerMm: NaN, wallMm: 15 }), /Cell inside/);
  assert.deepEqual([MAZE_LIMITS.minCells, MAZE_LIMITS.maxCells, MAZE_LIMITS.minInnerMm, MAZE_LIMITS.maxInnerMm],
    [2, 16, 300, 600]);
});
