import test from 'node:test';
import assert from 'node:assert/strict';
import {
  recordRun,
  bestRun,
  compareProgress,
  formatTime,
  mazeSignature,
  loadRuns,
  saveRun,
  leaderboard,
  type RunSample,
  type CompactRun,
} from './ghostRace.js';

test('recordRun returns null for empty or null samples', () => {
  assert.equal(recordRun([]), null);
  assert.equal(recordRun(null as any), null);
});

test('recordRun records single sample run correctly', () => {
  const samples: RunSample[] = [{ t: 1000, row: 1, col: 2, heading: 0 }];
  const run = recordRun(samples, 'robot');
  assert.ok(run);
  assert.equal(run.runner, 'robot');
  assert.equal(run.startTime, 1000);
  assert.equal(run.endTime, 1000);
  assert.equal(run.durationMs, 0);
  assert.deepEqual(run.startCell, { row: 1, col: 2 });
  assert.deepEqual(run.goalCell, { row: 1, col: 2 });
  assert.equal(run.cellEntries.length, 1);
  assert.deepEqual(run.cellEntries[0], {
    row: 1,
    col: 2,
    heading: 0,
    t: 1000,
    elapsedMs: 0,
  });
});

test('recordRun captures cell transitions and entry elapsed times', () => {
  const samples: RunSample[] = [
    { t: 1000, row: 0, col: 0, heading: 0 },
    { t: 1500, row: 0, col: 0, heading: 0 },
    { t: 2000, row: 0, col: 1, heading: 1 },
    { t: 2800, row: 0, col: 1, heading: 1 },
    { t: 3500, row: 1, col: 1, heading: 2 },
  ];
  const run = recordRun(samples, 'human', 'custom_id');
  assert.ok(run);
  assert.equal(run.id, 'custom_id');
  assert.equal(run.runner, 'human');
  assert.equal(run.startTime, 1000);
  assert.equal(run.endTime, 3500);
  assert.equal(run.durationMs, 2500);
  assert.deepEqual(run.startCell, { row: 0, col: 0 });
  assert.deepEqual(run.goalCell, { row: 1, col: 1 });
  assert.equal(run.cellEntries.length, 3);
  assert.deepEqual(run.cellEntries[0], { row: 0, col: 0, heading: 0, t: 1000, elapsedMs: 0 });
  assert.deepEqual(run.cellEntries[1], { row: 0, col: 1, heading: 1, t: 2000, elapsedMs: 1000 });
  assert.deepEqual(run.cellEntries[2], { row: 1, col: 1, heading: 2, t: 3500, elapsedMs: 2500 });
});

test('recordRun sorts out-of-order samples', () => {
  const samples: RunSample[] = [
    { t: 3000, row: 1, col: 1, heading: 2 },
    { t: 1000, row: 0, col: 0, heading: 0 },
    { t: 2000, row: 0, col: 1, heading: 1 },
  ];
  const run = recordRun(samples);
  assert.ok(run);
  assert.equal(run.startTime, 1000);
  assert.equal(run.endTime, 3000);
  assert.equal(run.durationMs, 2000);
  assert.equal(run.cellEntries.length, 3);
  assert.deepEqual(run.cellEntries[1], { row: 0, col: 1, heading: 1, t: 2000, elapsedMs: 1000 });
});

test('bestRun returns fastest run and handles empty inputs', () => {
  assert.equal(bestRun([]), null);
  assert.equal(bestRun(null as any), null);

  const run1: CompactRun = {
    id: 'r1',
    runner: 'robot',
    startTime: 0,
    endTime: 10000,
    durationMs: 10000,
    startCell: { row: 0, col: 0 },
    goalCell: { row: 2, col: 2 },
    cellEntries: [],
  };
  const run2: CompactRun = {
    id: 'r2',
    runner: 'robot',
    startTime: 0,
    endTime: 8500,
    durationMs: 8500,
    startCell: { row: 0, col: 0 },
    goalCell: { row: 2, col: 2 },
    cellEntries: [],
  };
  const run3: CompactRun = {
    id: 'r3',
    runner: 'robot',
    startTime: 0,
    endTime: 12000,
    durationMs: 12000,
    startCell: { row: 0, col: 0 },
    goalCell: { row: 2, col: 2 },
    cellEntries: [],
  };

  const best = bestRun([run1, run2, run3]);
  assert.ok(best);
  assert.equal(best.id, 'r2');
  assert.equal(best.durationMs, 8500);
});

test('compareProgress computes ahead/behind split and ghost position correctly', () => {
  const ghost: CompactRun = {
    id: 'g1',
    runner: 'robot',
    startTime: 0,
    endTime: 10000,
    durationMs: 10000,
    startCell: { row: 0, col: 0 },
    goalCell: { row: 0, col: 2 },
    cellEntries: [
      { row: 0, col: 0, heading: 0, t: 0, elapsedMs: 0 },
      { row: 0, col: 1, heading: 0, t: 4000, elapsedMs: 4000 },
      { row: 0, col: 2, heading: 0, t: 10000, elapsedMs: 10000 },
    ],
  };

  // 1. Human at cell (0,1) at elapsed 3000ms:
  // Ghost reached (0,1) at 4000ms. Human is faster by +1000ms.
  // At 3000ms, ghost is still in (0,0).
  const splitAhead = compareProgress(ghost, { row: 0, col: 1, elapsedMs: 3000 });
  assert.equal(splitAhead.aheadMs, 1000);
  assert.deepEqual(splitAhead.ghostCell, { row: 0, col: 0, heading: 0 });

  // 2. Human at cell (0,1) at elapsed 5500ms:
  // Ghost reached (0,1) at 4000ms. Human is behind by -1500ms.
  // At 5500ms, ghost is in (0,1).
  const splitBehind = compareProgress(ghost, { row: 0, col: 1, elapsedMs: 5500 });
  assert.equal(splitBehind.aheadMs, -1500);
  assert.deepEqual(splitBehind.ghostCell, { row: 0, col: 1, heading: 0 });

  // 3. Human finishes at goalCell (0,2) at 8200ms:
  // Ahead by 1800ms.
  const splitFinish = compareProgress(ghost, { row: 0, col: 2, elapsedMs: 8200 });
  assert.equal(splitFinish.aheadMs, 1800);
  assert.deepEqual(splitFinish.ghostCell, { row: 0, col: 1, heading: 0 });

  // 4. Time exceeds ghost duration: ghost is at goal
  const splitPastEnd = compareProgress(ghost, { row: 0, col: 2, elapsedMs: 12000 });
  assert.equal(splitPastEnd.aheadMs, -2000);
  assert.deepEqual(splitPastEnd.ghostCell, { row: 0, col: 2, heading: 0 });
});

test('compareProgress handles raceStartTime and timestamp', () => {
  const ghost: CompactRun = {
    id: 'g1',
    runner: 'robot',
    startTime: 1000,
    endTime: 6000,
    durationMs: 5000,
    startCell: { row: 0, col: 0 },
    goalCell: { row: 0, col: 1 },
    cellEntries: [
      { row: 0, col: 0, heading: 0, t: 1000, elapsedMs: 0 },
      { row: 0, col: 1, heading: 0, t: 6000, elapsedMs: 5000 },
    ],
  };

  const raceStart = 100000;
  const liveSample = { row: 0, col: 1, t: 104000 }; // elapsed 4000ms
  const split = compareProgress(ghost, liveSample, raceStart);
  assert.equal(split.aheadMs, 1000); // 5000 - 4000
});

test('formatTime formats durations cleanly', () => {
  assert.equal(formatTime(0), '0:00.0');
  assert.equal(formatTime(5200), '0:05.2');
  assert.equal(formatTime(65400), '1:05.4');
  assert.equal(formatTime(125900), '2:05.9');
  assert.equal(formatTime(-2300), '-0:02.3');
  assert.equal(formatTime(NaN), '0:00.0');
});

test('mazeSignature generates consistent hash for maze dimensions and walls', () => {
  const sig1 = mazeSignature(4, 4, { data: [0, 100, 0, 100] });
  const sig2 = mazeSignature(4, 4, { data: [0, 100, 0, 100] });
  const sigDiff = mazeSignature(4, 4, { data: [100, 100, 100, 100] });
  const sigNull = mazeSignature(4, 4, null);

  assert.equal(sig1, sig2);
  assert.notEqual(sig1, sigDiff);
  assert.ok(sigNull.startsWith('4x4-'));
});

test('loadRuns, saveRun, and leaderboard manage localStorage and top 5 rankings', () => {
  const mockStore: Record<string, string> = {};
  const fakeStorage = {
    getItem: (k: string) => mockStore[k] ?? null,
    setItem: (k: string, v: string) => {
      mockStore[k] = v;
    },
    removeItem: (k: string) => {
      delete mockStore[k];
    },
    clear: () => {
      for (const k of Object.keys(mockStore)) delete mockStore[k];
    },
    length: 0,
    key: () => null,
  } as Storage;

  const key = 'echomaze_ghost_4x4_test';
  assert.deepEqual(loadRuns(key, fakeStorage), []);

  const runs: CompactRun[] = [
    {
      id: 'r1',
      runner: 'robot',
      startTime: 0,
      endTime: 12000,
      durationMs: 12000,
      startCell: { row: 0, col: 0 },
      goalCell: { row: 1, col: 1 },
      cellEntries: [],
    },
    {
      id: 'r2',
      runner: 'robot',
      startTime: 0,
      endTime: 9000,
      durationMs: 9000,
      startCell: { row: 0, col: 0 },
      goalCell: { row: 1, col: 1 },
      cellEntries: [],
    },
    {
      id: 'h1',
      runner: 'human',
      startTime: 0,
      endTime: 8000,
      durationMs: 8000,
      startCell: { row: 0, col: 0 },
      goalCell: { row: 1, col: 1 },
      cellEntries: [],
    },
    {
      id: 'h2',
      runner: 'human',
      startTime: 0,
      endTime: 11000,
      durationMs: 11000,
      startCell: { row: 0, col: 0 },
      goalCell: { row: 1, col: 1 },
      cellEntries: [],
    },
  ];

  for (const r of runs) {
    saveRun(key, r, fakeStorage);
  }

  const loaded = loadRuns(key, fakeStorage);
  assert.equal(loaded.length, 4);

  const lb = leaderboard(loaded, 5);
  assert.equal(lb.robot.length, 2);
  assert.equal(lb.human.length, 2);
  assert.equal(lb.robot[0].id, 'r2'); // 9000ms before 12000ms
  assert.equal(lb.human[0].id, 'h1'); // 8000ms before 11000ms
});
