export interface RunSample {
  t: number;
  row: number;
  col: number;
  heading: number;
}

export interface CellEntry {
  row: number;
  col: number;
  heading: number;
  t: number;
  elapsedMs: number;
}

export interface CompactRun {
  id: string;
  runner: 'robot' | 'human';
  startTime: number;
  endTime: number;
  durationMs: number;
  startCell: { row: number; col: number };
  goalCell: { row: number; col: number };
  cellEntries: CellEntry[];
  samples?: RunSample[];
}

export interface SplitResult {
  aheadMs: number;
  ghostCell: { row: number; col: number; heading: number } | null;
}

/**
 * Record a compact run from timestamped pose samples, tracking cell-entry times.
 */
export function recordRun(
  samples: RunSample[],
  runner: 'robot' | 'human' = 'robot',
  id?: string
): CompactRun | null {
  if (!samples || samples.length === 0) return null;

  const sorted = [...samples].sort((a, b) => a.t - b.t);
  const startTime = sorted[0].t;
  const endTime = sorted[sorted.length - 1].t;
  const durationMs = Math.max(0, endTime - startTime);

  const cellEntries: CellEntry[] = [
    {
      row: sorted[0].row,
      col: sorted[0].col,
      heading: sorted[0].heading,
      t: sorted[0].t,
      elapsedMs: 0,
    },
  ];

  let prev = sorted[0];
  for (let i = 1; i < sorted.length; i++) {
    const s = sorted[i];
    if (s.row !== prev.row || s.col !== prev.col) {
      cellEntries.push({
        row: s.row,
        col: s.col,
        heading: s.heading,
        t: s.t,
        elapsedMs: Math.max(0, s.t - startTime),
      });
      prev = s;
    }
  }

  const runId = id || `run_${startTime}_${Math.random().toString(36).slice(2, 8)}`;
  return {
    id: runId,
    runner,
    startTime,
    endTime,
    durationMs,
    startCell: { row: sorted[0].row, col: sorted[0].col },
    goalCell: { row: sorted[sorted.length - 1].row, col: sorted[sorted.length - 1].col },
    cellEntries,
    samples: sorted,
  };
}

/**
 * Find the fastest run by durationMs.
 */
export function bestRun(runs: CompactRun[]): CompactRun | null {
  if (!runs || runs.length === 0) return null;
  const valid = runs.filter((r) => r && r.durationMs > 0);
  if (valid.length === 0) return runs[0] ?? null;
  return valid.reduce((best, curr) => (curr.durationMs < best.durationMs ? curr : best), valid[0]);
}

/**
 * Compare live runner progress against the ghost run at liveElapsedMs.
 * Returns aheadMs (positive = live runner faster/ahead, negative = behind)
 * and the ghostCell at this point in time.
 */
export function compareProgress(
  ghost: CompactRun,
  liveSample: { t?: number; elapsedMs?: number; row: number; col: number; heading?: number },
  raceStartTime?: number
): SplitResult {
  if (!ghost || !ghost.cellEntries || ghost.cellEntries.length === 0) {
    return { aheadMs: 0, ghostCell: null };
  }

  let liveElapsedMs = 0;
  if (liveSample.elapsedMs !== undefined) {
    liveElapsedMs = liveSample.elapsedMs;
  } else if (liveSample.t !== undefined && raceStartTime !== undefined) {
    liveElapsedMs = liveSample.t - raceStartTime;
  } else if (liveSample.t !== undefined) {
    liveElapsedMs = liveSample.t;
  }
  liveElapsedMs = Math.max(0, liveElapsedMs);

  // Determine ghost cell at liveElapsedMs
  let ghostCell: { row: number; col: number; heading: number };
  if (liveElapsedMs <= 0) {
    ghostCell = {
      row: ghost.cellEntries[0].row,
      col: ghost.cellEntries[0].col,
      heading: ghost.cellEntries[0].heading,
    };
  } else if (liveElapsedMs >= ghost.durationMs) {
    const last = ghost.cellEntries[ghost.cellEntries.length - 1];
    ghostCell = { row: last.row, col: last.col, heading: last.heading };
  } else {
    let active = ghost.cellEntries[0];
    for (const entry of ghost.cellEntries) {
      if (entry.elapsedMs <= liveElapsedMs) {
        active = entry;
      } else {
        break;
      }
    }
    ghostCell = { row: active.row, col: active.col, heading: active.heading };
  }

  // Calculate aheadMs split
  let aheadMs = 0;
  const isGoal =
    liveSample.row === ghost.goalCell.row && liveSample.col === ghost.goalCell.col;

  if (isGoal) {
    aheadMs = Math.round(ghost.durationMs - liveElapsedMs);
  } else {
    // Check if live runner is in a cell that the ghost visited
    const matchingEntry = ghost.cellEntries.find(
      (e) => e.row === liveSample.row && e.col === liveSample.col
    );
    if (matchingEntry) {
      aheadMs = Math.round(matchingEntry.elapsedMs - liveElapsedMs);
    } else {
      // Find closest ghost cell by Manhattan distance to estimate split
      let closest = ghost.cellEntries[0];
      let minDist = Math.abs(closest.row - liveSample.row) + Math.abs(closest.col - liveSample.col);
      for (let i = 1; i < ghost.cellEntries.length; i++) {
        const d =
          Math.abs(ghost.cellEntries[i].row - liveSample.row) +
          Math.abs(ghost.cellEntries[i].col - liveSample.col);
        if (d < minDist) {
          minDist = d;
          closest = ghost.cellEntries[i];
        }
      }
      aheadMs = Math.round(closest.elapsedMs - liveElapsedMs);
    }
  }

  return { aheadMs, ghostCell };
}

/**
 * Format milliseconds into m:ss.s format (e.g. 1:05.4, 0:05.2, -0:02.1).
 */
export function formatTime(ms: number): string {
  if (isNaN(ms) || ms === null || ms === undefined) return '0:00.0';
  const sign = ms < 0 ? '-' : '';
  const abs = Math.abs(ms);
  const totalSeconds = Math.floor(abs / 1000);
  const minutes = Math.floor(totalSeconds / 60);
  const seconds = totalSeconds % 60;
  const tenths = Math.floor((abs % 1000) / 100);
  const secStr = seconds < 10 ? `0${seconds}` : `${seconds}`;
  return `${sign}${minutes}:${secStr}.${tenths}`;
}

/**
 * Deterministic hash representing a maze's dimensions and known walls.
 */
export function mazeSignature(
  rows: number,
  cols: number,
  walls?: { data?: number[]; occupied_cells?: any } | null
): string {
  let hash = 0x811c9dc5;
  if (walls?.data && Array.isArray(walls.data)) {
    for (let i = 0; i < walls.data.length; i += 4) {
      const v = walls.data[i] ?? -1;
      hash ^= v;
      hash = Math.imul(hash, 0x01000193);
    }
  } else if (typeof walls === 'object' && walls !== null) {
    const str = JSON.stringify(walls);
    for (let i = 0; i < str.length; i++) {
      hash ^= str.charCodeAt(i);
      hash = Math.imul(hash, 0x01000193);
    }
  }
  const hex = (hash >>> 0).toString(16);
  return `${rows}x${cols}-${hex}`;
}

/**
 * Load runs from localStorage safely.
 */
export function loadRuns(storageKey: string, storage?: Storage): CompactRun[] {
  try {
    const store =
      storage || (typeof window !== 'undefined' ? window.localStorage : null);
    if (!store) return [];
    const raw = store.getItem(storageKey);
    if (!raw) return [];
    const parsed = JSON.parse(raw);
    return Array.isArray(parsed) ? parsed : [];
  } catch {
    return [];
  }
}

/**
 * Save a run into localStorage safely.
 */
export function saveRun(
  storageKey: string,
  run: CompactRun,
  storage?: Storage
): CompactRun[] {
  try {
    const runs = loadRuns(storageKey, storage);
    runs.push(run);
    const store =
      storage || (typeof window !== 'undefined' ? window.localStorage : null);
    if (store) {
      store.setItem(storageKey, JSON.stringify(runs));
    }
    return runs;
  } catch {
    return [];
  }
}

/**
 * Separate top 5 leaderboard runs for robot and human.
 */
export function leaderboard(
  runs: CompactRun[],
  limit = 5
): { robot: CompactRun[]; human: CompactRun[] } {
  const robot = runs
    .filter((r) => r.runner === 'robot' && r.durationMs > 0)
    .sort((a, b) => a.durationMs - b.durationMs)
    .slice(0, limit);
  const human = runs
    .filter((r) => r.runner === 'human' && r.durationMs > 0)
    .sort((a, b) => a.durationMs - b.durationMs)
    .slice(0, limit);
  return { robot, human };
}
