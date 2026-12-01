import { useEffect, useRef, useState } from 'react';
import type { TelemetryData } from '@rc-car/shared-types';
import { detectAnomalies, type Alert, type TelemetrySample } from '../../../packages/wow-core/src/sentinel.js';

const WINDOW_MS = 5000;
const CLEAR_AFTER_MS = 10000;
const ANNOUNCE_COOLDOWN_MS = 15000;
export interface SentinelChip extends Alert { lastSeenAt: number; ageSeconds: number }
interface ActiveAlert extends Alert { lastSeenAt: number }

/** Direction is derived from applied PWM because the status contract has no direction field; missing sonars/battery stay unavailable. */
function mapTelemetry(data: TelemetryData, timestamp: number): TelemetrySample {
  const pwmL = Number.isFinite(data.pwmL) ? data.pwmL : 0;
  const pwmR = Number.isFinite(data.pwmR) ? data.pwmR : 0;
  let direction: TelemetrySample['direction'];
  if (pwmL > 0 && pwmR > 0) direction = 'FWD';
  else if (pwmL < 0 && pwmR < 0) direction = 'REV';
  else if (pwmL < pwmR) direction = 'LEFT';
  else if (pwmL > pwmR) direction = 'RIGHT';
  else direction = 'STOP';
  const state = data.state === 'ARMED' ? 'ARMED' : data.state.startsWith('FAULT') ? 'FAULT' : 'DISARMED';
  return {
    ms: timestamp,
    ack: data.ack ?? 0,
    state,
    ticksL: data.ticksL ?? 0,
    ticksR: data.ticksR ?? 0,
    rangeMm: Number.isFinite(data.rangeMm) ? data.rangeMm : 0,
    leftRangeMm: Number.isFinite(data.leftRangeMm) ? data.leftRangeMm : undefined,
    rightRangeMm: Number.isFinite(data.rightRangeMm) ? data.rightRangeMm : undefined,
    valid: data.valid ?? false,
    fault: data.fault ?? 0,
    pwmL,
    pwmR,
    batteryMv: Number.isFinite(data.batteryMv) && (data.batteryMv ?? 0) > 0 ? data.batteryMv : undefined,
    batteryPct: data.batteryPct,
    wheelSlip: data.wheelSlip,
    x: data.x,
    y: data.y,
    theta: data.theta,
    direction,
  };
}

/** Read-only telemetry monitor: it only creates/dismisses alerts and never sends motion or stop commands. */
export function useSentinel(telemetry: TelemetryData, voiceEnabled: boolean, announce: (phrase: string) => void) {
  const samples = useRef<TelemetrySample[]>([]);
  const active = useRef(new Map<Alert['kind'], ActiveAlert>());
  const suppressed = useRef(new Set<Alert['kind']>());
  const announcedAt = useRef(new Map<Alert['kind'], number>());
  const [alerts, setAlerts] = useState<ActiveAlert[]>([]);
  const [now, setNow] = useState(() => Date.now());
  const announceRef = useRef(announce); announceRef.current = announce;
  const voiceRef = useRef(voiceEnabled); voiceRef.current = voiceEnabled;

  useEffect(() => {
    const timestamp = Date.now();
    samples.current.push(mapTelemetry(telemetry, timestamp));
    samples.current = samples.current.filter(sample => timestamp - sample.ms <= WINDOW_MS);
    const detected = detectAnomalies(samples.current);
    const kinds = new Set(detected.map(alert => alert.kind));
    for (const kind of [...suppressed.current]) if (!kinds.has(kind)) suppressed.current.delete(kind);
    for (const alert of detected) {
      if (suppressed.current.has(alert.kind)) continue;
      const previous = active.current.get(alert.kind);
      active.current.set(alert.kind, { ...alert, lastSeenAt: timestamp });
      const lastAnnouncement = announcedAt.current.get(alert.kind) ?? 0;
      if (voiceRef.current && !previous && timestamp - lastAnnouncement >= ANNOUNCE_COOLDOWN_MS) {
        announceRef.current(alert.message);
        announcedAt.current.set(alert.kind, timestamp);
      }
    }
    setAlerts([...active.current.values()]);
  }, [telemetry]);

  useEffect(() => {
    const timer = window.setInterval(() => {
      const timestamp = Date.now();
      const latest = samples.current.at(-1);
      if (latest && timestamp - latest.ms > 500) {
        // detectAnomalies observes sample-to-sample gaps; synthesize only the timeout probe,
        // without inserting a fake reading into the real rolling telemetry window.
        const probe = { ...latest, ms: latest.ms + 501 };
        const link = detectAnomalies([...samples.current, probe]).find(alert => alert.kind === 'link');
        if (link && !active.current.has('link') && !suppressed.current.has('link')) {
          active.current.set('link', { ...link, lastSeenAt: timestamp });
          const lastAnnouncement = announcedAt.current.get('link') ?? 0;
          if (voiceRef.current && timestamp - lastAnnouncement >= ANNOUNCE_COOLDOWN_MS) {
            announceRef.current(link.message); announcedAt.current.set('link', timestamp);
          }
        }
      }
      for (const [kind, alert] of active.current) {
        if (timestamp - alert.lastSeenAt >= CLEAR_AFTER_MS) {
          active.current.delete(kind);
          suppressed.current.add(kind);
        }
      }
      setNow(timestamp);
      setAlerts([...active.current.values()]);
    }, 1000);
    return () => window.clearInterval(timer);
  }, []);

  const dismiss = (kind: Alert['kind']) => {
    active.current.delete(kind);
    suppressed.current.add(kind);
    setAlerts([...active.current.values()]);
  };
  return {
    alerts: alerts.map(alert => ({ ...alert, ageSeconds: Math.max(0, Math.floor((now - alert.lastSeenAt) / 1000)) })),
    dismiss,
  };
}
