/**
 * Owner setup logic (2026-12-09), pure so it is unit-tested: maze size form limits and the
 * tap-to-place rule (tap a square to pick it, tap the same square again to turn the car 90° clockwise).
 * Limits mirror echomaze_brain/core/geometry.py and firmware cell_geometry.h; the brain is the authority.
 * Same rules as apps/web/src/setupLogic.ts (keep the two in step).
 */

export const MAZE_LIMITS = {
  minCells: 2,
  maxCells: 16,
  minInnerMm: 300,
  maxInnerMm: 600,
  minWallMm: 3,
  maxWallMm: 50,
} as const;

export const MAZE_PRESETS = [3, 4, 5, 6, 8] as const;

/** 0=N 1=E 2=S 3=W, drawn with north at the top. */
export const HEADING_ARROWS = ['↑', '→', '↓', '←'] as const;

export interface Placement {
  row: number;
  col: number;
  heading: number;
  picked: boolean;
}

export function nextPlacement(current: Placement, row: number, col: number): Placement {
  if (current.picked && current.row === row && current.col === col) {
    return { row, col, heading: (current.heading + 1) % 4, picked: true };
  }
  return { row, col, heading: current.heading, picked: true };
}

/** '' when valid, otherwise a short English reason (the brain repeats the check). */
export function validateMazeForm(m: { rows: number; cols: number; innerMm: number; wallMm: number }): string {
  const L = MAZE_LIMITS;
  const whole = (v: number) => Number.isInteger(v);
  if (!whole(m.rows) || !whole(m.cols) || m.rows < L.minCells || m.rows > L.maxCells || m.cols < L.minCells || m.cols > L.maxCells) {
    return `Rows and columns: ${L.minCells} to ${L.maxCells}`;
  }
  if (!Number.isFinite(m.innerMm) || m.innerMm < L.minInnerMm || m.innerMm > L.maxInnerMm) {
    return `Cell inside: ${L.minInnerMm} to ${L.maxInnerMm} mm`;
  }
  if (!Number.isFinite(m.wallMm) || m.wallMm < L.minWallMm || m.wallMm > L.maxWallMm) {
    return `Wall: ${L.minWallMm} to ${L.maxWallMm} mm`;
  }
  return '';
}
