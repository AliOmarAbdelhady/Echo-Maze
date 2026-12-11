import React, { useEffect, useRef, useState } from 'react';
import { Megaphone } from 'lucide-react';
import { useI18n } from '../i18n';
import { HornHold, isHornKey } from '../hornHold';
import { disabledButtonVisual } from '../buttonStates';

interface HornButtonProps {
  /** POST /api/horn {on}. Called with true at press and every 150 ms while held, false at release. */
  onHorn: (on: boolean) => void;
  disabled?: boolean;
}

function isTypingTarget(t: EventTarget | null): boolean {
  const el = t as HTMLElement | null;
  if (!el || !el.tagName) return false;
  const tag = el.tagName.toUpperCase();
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || el.isContentEditable === true;
}

/** Car horn: sounds while the button (or the H key) is held, stops on release. */
export const HornButton: React.FC<HornButtonProps> = ({ onHorn, disabled = false }) => {
  const { t } = useI18n();
  const [held, setHeld] = useState(false);
  const onHornRef = useRef(onHorn);
  onHornRef.current = onHorn;
  const hornRef = useRef<HornHold | null>(null);
  if (hornRef.current === null) {
    hornRef.current = new HornHold({ send: (on) => onHornRef.current(on) });
  }

  const press = () => {
    if (disabled) return;
    hornRef.current?.press();
    setHeld(true);
  };
  const release = () => {
    hornRef.current?.release();
    setHeld(false);
  };

  // Hold H anywhere on the page; leaving the tab or window always releases.
  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      if (!isHornKey(e) || e.repeat || isTypingTarget(e.target) || disabled) return;
      press();
    };
    const up = (e: KeyboardEvent) => { if (isHornKey(e)) release(); };
    const hidden = () => { if (document.hidden) release(); };
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', release);
    document.addEventListener('visibilitychange', hidden);
    return () => {
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', release);
      document.removeEventListener('visibilitychange', hidden);
    };
  }, [disabled]); // eslint-disable-line react-hooks/exhaustive-deps

  // Going offline while held, or unmounting, must stop the horn.
  useEffect(() => { if (disabled) release(); }, [disabled]); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => () => hornRef.current?.release(), []);

  const style: React.CSSProperties = disabled
    ? { ...baseStyle, ...disabledButtonVisual }
    : held
      ? { ...baseStyle, backgroundColor: 'var(--color-warning)', color: '#090d16', transform: 'scale(0.98)' }
      : baseStyle;

  return (
    <button
      type="button"
      data-testid="horn-button"
      aria-pressed={held}
      aria-label={t('horn.label')}
      title={t('horn.hint')}
      disabled={disabled}
      onPointerDown={(e) => {
        e.preventDefault();
        try { e.currentTarget.setPointerCapture(e.pointerId); } catch { /* not supported */ }
        press();
      }}
      onPointerUp={release}
      onPointerCancel={release}
      onLostPointerCapture={release}
      onContextMenu={(e) => e.preventDefault()}
      style={style}
    >
      <Megaphone size={20} />
      <span style={{ display: 'flex', flexDirection: 'column', alignItems: 'flex-start', lineHeight: 1.2 }}>
        <span style={{ fontSize: 14, fontWeight: 800 }}>{held ? t('horn.sounding') : t('horn.label')}</span>
        <span style={{ fontSize: 11, fontWeight: 600, opacity: 0.8 }}>{t('horn.hint')}</span>
      </span>
    </button>
  );
};

const baseStyle: React.CSSProperties = {
  display: 'flex',
  alignItems: 'center',
  justifyContent: 'center',
  gap: 10,
  width: '100%',
  minHeight: 56,
  padding: '10px 16px',
  borderRadius: 'var(--radius-md)',
  backgroundColor: 'var(--color-warning-bg)',
  border: '1.5px solid var(--color-warning-border)',
  color: 'var(--color-warning)',
  cursor: 'pointer',
  userSelect: 'none',
  touchAction: 'none',
  WebkitUserSelect: 'none',
  WebkitTouchCallout: 'none',
  transition: 'background-color 0.08s ease, transform 0.08s ease',
} as React.CSSProperties;
