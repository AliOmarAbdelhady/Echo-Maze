import { useCallback, useEffect, useState } from 'react';

export function useAnnouncer() {
  const [enabled, setEnabled] = useState(false);
  useEffect(() => {
    try { setEnabled(localStorage.getItem('echomaze-voice') === 'true'); } catch { /* storage unavailable */ }
  }, []);
  const toggle = useCallback(() => setEnabled(value => {
    const next = !value;
    try { localStorage.setItem('echomaze-voice', String(next)); } catch { /* storage unavailable */ }
    return next;
  }), []);
  const announce = useCallback((phrase: string) => {
    if (!enabled || typeof window === 'undefined' || !('speechSynthesis' in window)) return;
    // Queue (no cancel): one transition can yield several phrases (e.g. '100% scan coverage' + 'Scan complete').
    window.speechSynthesis.speak(new SpeechSynthesisUtterance(phrase));
  }, [enabled]);
  return { enabled, toggle, announce };
}
