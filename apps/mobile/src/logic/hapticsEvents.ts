export interface HapticSnapshot { mode: string; stage: string; scan?: { coverage_pct?: number } | null; faultReason?: string }
export type HapticEvent = 'info' | 'fault';
export function hapticsEvents(prev: HapticSnapshot, next: HapticSnapshot): HapticEvent[] {
  const events: HapticEvent[] = [];
  const terminal = ['SCAN_COMPLETE', 'SCAN_INCOMPLETE', 'ARRIVED', 'ESCAPED'];
  if ((prev.mode !== 'SCAN' && next.mode === 'SCAN') || terminal.includes(next.stage) && prev.stage !== next.stage) events.push('info');
  if (next.stage === 'FAULT' && prev.stage !== 'FAULT') events.push('fault');
  const p = Math.floor((prev.scan?.coverage_pct ?? 0) / 25), n = Math.floor((next.scan?.coverage_pct ?? 0) / 25);
  if (n > p && n > 0) events.push('info');
  return events;
}
