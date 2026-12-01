import { tEn, type Translator } from './i18n/index.ts';

export interface AnnounceSnapshot {
  mode: string; stage: string; faultReason?: string; scan?: { coverage_pct?: number; reason?: string | null } | null;
  escapeExit?: unknown;
  batteryPct?: number;
}

/** Returns announcements only for newly observed transitions.
 *  `t` defaults to English so non-React callers (tests) keep their strings. */
export function announceEvents(prev: AnnounceSnapshot, next: AnnounceSnapshot, t: Translator = tEn): string[] {
  const out: string[] = [];
  if (next.mode === 'SCAN' && prev.mode !== 'SCAN') out.push(t('announce.scanStarted'));
  const before = Math.floor((prev.scan?.coverage_pct ?? 0) / 25);
  const after = Math.floor((next.scan?.coverage_pct ?? 0) / 25);
  for (let n = before + 1; n <= Math.min(4, after); n++) out.push(t('announce.scanCoverage', { n: n * 25 }));
  if (!prev.escapeExit && next.escapeExit) out.push(t('announce.exitFound'));
  if (next.stage !== prev.stage && next.stage === 'SCAN_COMPLETE') out.push(t('announce.scanComplete'));
  if (next.stage !== prev.stage && next.stage === 'SCAN_INCOMPLETE') {
    out.push(next.scan?.reason ? t('announce.scanIncompleteReason', { reason: next.scan.reason }) : t('announce.scanIncomplete'));
  }
  if (next.stage !== prev.stage && next.stage === 'ARRIVED') out.push(t('announce.arrived'));
  if (next.stage !== prev.stage && next.stage === 'ESCAPED') out.push(t('announce.escaped'));
  if (next.stage !== prev.stage && next.stage === 'FAULT') {
    out.push(next.faultReason ? t('announce.faultReason', { reason: next.faultReason }) : t('announce.fault'));
  }
  if ((next.batteryPct ?? 100) < 20 && (prev.batteryPct ?? 100) >= 20) out.push(t('announce.batteryLow'));
  return out;
}
