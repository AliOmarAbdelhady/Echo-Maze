/**
 * Honest Telemetry Formatting Utilities
 *
 * Ensures hardware honesty across Cockpit views:
 * - 'none'  — no real telemetry was ever received: chips render honest
 *   placeholders ('— mV', '(no data)', 'F: —'), never invented numbers.
 * - 'stale' — the link dropped but last-known readings exist: values are
 *   shown MUTED with their age ('stale 12 s') so they can never be mistaken
 *   for live readings.
 * - 'live'  — connected and fresh: normal styled numbers.
 */

export type TelemetryFreshness = 'live' | 'stale' | 'none';

export function calculateBatterySoc(mv: number = 7800): number {
  if (mv <= 0) return 0;
  if (mv >= 8400) return 100;
  if (mv <= 6600) return 0;
  const curve: [number, number][] = [
    [8400, 100],
    [8200, 95],
    [8000, 85],
    [7800, 75],
    [7600, 55],
    [7400, 35],
    [7200, 15],
    [7000, 5],
    [6600, 0],
  ];
  for (let i = 0; i < curve.length - 1; i++) {
    const [vHigh, pHigh] = curve[i];
    const [vLow, pLow] = curve[i + 1];
    if (mv <= vHigh && mv >= vLow) {
      const frac = (mv - vLow) / (vHigh - vLow);
      return Math.round(pLow + frac * (pHigh - pLow));
    }
  }
  return 0;
}

export interface FormattedBattery {
  text: string;
  subtext: string;
  freshness: TelemetryFreshness;
  soc: number;
}

/** Age suffix shared by stale battery + sonar chips, e.g. 'stale 12 s'. */
export function staleAgeLabel(ageSeconds: number): string {
  return `stale ${Math.max(1, Math.round(ageSeconds))} s`;
}

/** Localizable fragments the honest formatters render (rework 3 item 3: the
 *  Arabic cockpit must not show leftover English '(no data)' / 'stale N s').
 *  Callers inject the i18n table strings; the defaults keep the historical
 *  byte-for-byte English output the unit tests assert. */
export interface TelemetryLabels {
  noData: string;
  staleAge: (ageSeconds: number) => string;
}

const EN_LABELS: TelemetryLabels = {
  noData: '(no data)',
  staleAge: staleAgeLabel,
};

export function formatBattery(
  mv: number | undefined,
  freshness: TelemetryFreshness,
  ageSeconds: number = 0,
  labels: TelemetryLabels = EN_LABELS,
): FormattedBattery {
  const hasValue = typeof mv === 'number' && mv > 0;
  if (freshness === 'none' || !hasValue) {
    return {
      text: '— mV',
      subtext: labels.noData,
      freshness: 'none',
      soc: 0,
    };
  }
  const soc = calculateBatterySoc(mv);
  if (freshness === 'stale') {
    return {
      text: `${mv} mV`,
      subtext: `(${labels.staleAge(ageSeconds)})`,
      freshness: 'stale',
      soc,
    };
  }
  return {
    text: `${mv} mV`,
    subtext: `(${soc}%)`,
    freshness: 'live',
    soc,
  };
}

export interface FormattedSonar {
  text: string;
  freshness: TelemetryFreshness;
  valueMm?: number;
}

export function formatSonar(
  prefix: string, // 'FRONT' | 'LEFT' | 'RIGHT' (full words: a lone F/L/R was hard to read)
  rangeMm: number | undefined,
  freshness: TelemetryFreshness,
  ageSeconds: number = 0,
  labels: TelemetryLabels = EN_LABELS,
): FormattedSonar {
  const hasValue = typeof rangeMm === 'number' && rangeMm > 0;
  if (freshness === 'none' || !hasValue) {
    return {
      text: `${prefix}: —`,
      freshness: 'none',
    };
  }
  if (freshness === 'stale') {
    return {
      text: `${prefix}: ${rangeMm} mm · ${labels.staleAge(ageSeconds)}`,
      freshness: 'stale',
      valueMm: rangeMm,
    };
  }
  return {
    text: `${prefix}: ${rangeMm} mm`,
    freshness: 'live',
    valueMm: rangeMm,
  };
}
