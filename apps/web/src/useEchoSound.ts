import { useCallback, useEffect, useRef, useState } from 'react';
import { mixVoices, rangeToVoice, type Sensor } from '../../../packages/wow-core/src/echoSound.js';

export interface SonarRanges { frontMm: number | null; leftMm: number | null; rightMm: number | null }
interface VoiceNodes { sensor: Sensor; oscillator: OscillatorNode; gain: GainNode; panner: StereoPannerNode; nextPingAt: number }
interface EchoEngine { context: AudioContext; master: GainNode; voices: VoiceNodes[] }
const MASTER_VOLUME = 0.2;
const SENSORS: Sensor[] = ['F', 'L', 'R'];

/** Opt-in spatial sonar soundscape; context is only constructed by the click handler. */
export function useEchoSound(ranges: SonarRanges, telemetryUpdatedAt: number) {
  const [enabled, setEnabled] = useState(false);
  const [available, setAvailable] = useState(true);
  const engine = useRef<EchoEngine | null>(null);
  const rangesRef = useRef(ranges); rangesRef.current = ranges;
  const updatedAtRef = useRef(telemetryUpdatedAt); updatedAtRef.current = telemetryUpdatedAt;

  const dispose = useCallback(() => {
    const current = engine.current;
    engine.current = null;
    if (!current) return;
    for (const voice of current.voices) {
      try { voice.oscillator.stop(); } catch { /* already stopped */ }
      voice.oscillator.disconnect(); voice.gain.disconnect(); voice.panner.disconnect();
    }
    current.master.disconnect();
    void current.context.close().catch(() => {});
  }, []);

  const toggle = useCallback(() => {
    if (enabled) { setEnabled(false); return; }
    if (typeof window === 'undefined') return;
    const AudioContextConstructor = window.AudioContext || (window as typeof window & { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!AudioContextConstructor) { setAvailable(false); return; }
    try {
      // This is deliberately synchronous in the click callback to satisfy autoplay policies.
      const context = new AudioContextConstructor();
      const master = context.createGain(); master.gain.value = MASTER_VOLUME; master.connect(context.destination);
      const voices = SENSORS.map((sensor): VoiceNodes => {
        const oscillator = context.createOscillator(); oscillator.type = 'sine';
        const gain = context.createGain(); gain.gain.value = 0;
        const panner = context.createStereoPanner();
        oscillator.connect(gain); gain.connect(panner); panner.connect(master); oscillator.start();
        return { sensor, oscillator, gain, panner, nextPingAt: 0 };
      });
      engine.current = { context, master, voices };
      void context.resume().catch(() => {});
      setAvailable(true); setEnabled(true);
    } catch { setAvailable(false); }
  }, [enabled]);

  useEffect(() => {
    if (!enabled || !engine.current) return;
    const current = engine.current;
    const tick = () => {
      if (engine.current !== current) return;
      const stale = Date.now() - updatedAtRef.current > 1000;
      const muted = stale || document.visibilityState === 'hidden';
      current.master.gain.setTargetAtTime(muted ? 0 : MASTER_VOLUME, current.context.currentTime, 0.03);
      if (muted) return;
      const latest = rangesRef.current;
      const mapped = [
        rangeToVoice('F', latest.frontMm, latest.frontMm != null && latest.frontMm > 0 ? 'echo' : 'blind'),
        rangeToVoice('L', latest.leftMm, latest.leftMm != null && latest.leftMm > 0 ? 'echo' : 'blind'),
        rangeToVoice('R', latest.rightMm, latest.rightMm != null && latest.rightMm > 0 ? 'echo' : 'blind'),
      ];
      const active = mapped.map((voice, index) => ({ voice, node: current.voices[index] })).filter((pair): pair is { voice: NonNullable<typeof pair.voice>; node: VoiceNodes } => pair.voice !== null);
      const mixed = mixVoices(active.map(pair => pair.voice));
      const now = current.context.currentTime;
      active.forEach(({ voice, node }, index) => {
        const mixedVoice = mixed[index];
        node.oscillator.frequency.setTargetAtTime(voice.freqHz, now, 0.025);
        node.panner.pan.setTargetAtTime(voice.pan, now, 0.025);
        if (now * 1000 >= node.nextPingAt) {
          node.gain.gain.cancelScheduledValues(now);
          node.gain.gain.setValueAtTime(0, now);
          node.gain.gain.linearRampToValueAtTime(mixedVoice.gain, now + 0.012);
          node.gain.gain.exponentialRampToValueAtTime(0.001, now + 0.11);
          node.gain.gain.setValueAtTime(0, now + 0.12);
          node.nextPingAt = now * 1000 + voice.pingIntervalMs;
        }
      });
      mapped.forEach((voice, index) => { if (!voice) current.voices[index]?.gain.gain.setTargetAtTime(0, now, 0.025); });
    };
    tick();
    const timer = window.setInterval(tick, 25);
    const onVisibility = () => tick();
    document.addEventListener('visibilitychange', onVisibility);
    return () => { window.clearInterval(timer); document.removeEventListener('visibilitychange', onVisibility); dispose(); };
  }, [enabled, dispose]);

  useEffect(() => () => dispose(), [dispose]);
  return { enabled, available, toggle };
}
