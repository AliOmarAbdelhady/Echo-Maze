export function fitMazeViewport(rows: number, cols: number, pitch: number) {
  const width = 700;
  const aspect = Math.min(2.2, Math.max(2 / 3, cols / rows));
  const height = Math.round(width / aspect);
  const margin = 36;
  const cell = Math.min((width - 2 * margin) / cols, (height - 2 * margin) / rows);
  return {
    width,
    height,
    left: (width - cols * cell) / 2,
    bottom: (height + rows * cell) / 2,
    cell,
    pixelsPerMeter: cell / pitch,
  };
}
