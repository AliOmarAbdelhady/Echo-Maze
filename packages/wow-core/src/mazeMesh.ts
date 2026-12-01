export interface OccupancyGrid { width: number; height: number; resolution: number; origin: { x: number; y: number; theta: number }; data: number[] }
export interface WallSegment { x: number; z: number; len: number; rotY: number; state: 'WALL' | 'UNKNOWN' }
/** walls mirrors shared-types OccupancyGridData: -1 unknown, 0 free, 100 occupied. */
export function buildWallSegments(rows: number, cols: number, walls: OccupancyGrid | null, pitchM: number): WallSegment[] {
  if (!walls || rows <= 0 || cols <= 0 || pitchM <= 0 || walls.width <= 0 || walls.height <= 0) return [];
  const out: WallSegment[] = [];
  const cellsPerBlock = Math.max(2, Math.round(pitchM / (walls.resolution || pitchM / 7)));
  const valueAt = (gx: number, gy: number) => gx < 0 || gy < 0 || gx >= walls.width || gy >= walls.height ? -1 : walls.data[gy * walls.width + gx] ?? -1;
  const add = (key: string, x: number, z: number, rotY: number, val: number) => {
    if (seen.has(key) || val === 0) return;
    seen.add(key); out.push({ x, z, len: pitchM, rotY, state: val > 50 ? 'WALL' : 'UNKNOWN' });
  };
  const seen = new Set<string>();
  // Matches App.tsx: sample each cell-edge midpoint; row 0 is the south edge, z=-row*pitch.
  for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) {
    const gx = c * cellsPerBlock + Math.floor(cellsPerBlock / 2);
    const gy = r * cellsPerBlock + Math.floor(cellsPerBlock / 2);
    add(`h:${r}:${c}`, (c + 0.5) * pitchM, -r * pitchM, 0, valueAt(gx, r * cellsPerBlock));
    add(`h:${r + 1}:${c}`, (c + 0.5) * pitchM, -(r + 1) * pitchM, 0, valueAt(gx, (r + 1) * cellsPerBlock));
    add(`v:${r}:${c}`, c * pitchM, -(r + 0.5) * pitchM, Math.PI / 2, valueAt(c * cellsPerBlock, gy));
    add(`v:${r}:${c + 1}`, (c + 1) * pitchM, -(r + 0.5) * pitchM, Math.PI / 2, valueAt((c + 1) * cellsPerBlock, gy));
  }
  return out;
}
export interface RobotPose { row: number; col: number; heading: number }
export function robotTransform(pose: RobotPose, pitchM: number) {
  return { x: (pose.col + 0.5) * pitchM, z: -(pose.row + 0.5) * pitchM, rotY: ((pose.heading % 4) + 4) % 4 * Math.PI / 2 };
}
