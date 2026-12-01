export function mapExportPayload(input: { rows: number; cols: number; cell_pitch_m: number; walls: unknown; pose: unknown; scan: unknown; timestamp?: string }) {
  return { ...input, timestamp: input.timestamp ?? new Date().toISOString() };
}
export function downloadMapPng(canvas: HTMLCanvasElement, filename = 'echomaze-map.png') {
  canvas.toBlob(blob => { if (!blob) return; const url = URL.createObjectURL(blob); const a = document.createElement('a'); a.href = url; a.download = filename; a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000); }, 'image/png');
}
export function downloadMapJson(data: unknown, filename = 'echomaze-map.json') {
  const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' }); const url = URL.createObjectURL(blob); const a = document.createElement('a'); a.href = url; a.download = filename; a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
}
