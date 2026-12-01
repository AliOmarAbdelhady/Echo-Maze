export type Sensor = 'F' | 'L' | 'R';
export interface Voice { gain: number; freqHz: number; pan: number; pingIntervalMs: number }
/** Linear inverse range curve: 1500 mm maps to 200 Hz / 1.2 s and 40 mm to 1200 Hz / 100 ms. */
export function rangeToVoice(sensor: Sensor, mm: number | null, state: 'echo' | 'blind'): Voice | null {
  if (state === 'blind' || mm === null || !Number.isFinite(mm)) return null;
  const range = Math.min(1500, Math.max(40, mm));
  const proximity = (1500 - range) / 1460;
  return { gain: 0.2 + proximity * 0.4, freqHz: 200 + proximity * 1000, pan: sensor === 'L' ? -1 : sensor === 'R' ? 1 : 0, pingIntervalMs: 1200 - proximity * 1100 };
}
export function mixVoices(voices: Voice[]): Voice[] {
  const total = voices.reduce((sum, voice) => sum + Math.max(0, voice.gain), 0);
  const scale = total > 0.6 ? 0.6 / total : 1;
  return voices.map((voice) => ({ ...voice, gain: Math.max(0, voice.gain) * scale }));
}
