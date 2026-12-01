import React, { useRef, useEffect } from 'react';
import { Keyboard } from 'lucide-react';
import { useI18n } from '../i18n';
import { DPAD_GLYPHS, dpadCommand, dpadDirectionAttr, type DpadButton } from '../dpadCommands';
import { disabledButtonVisual } from '../buttonStates';
import { BidiText } from './BidiText';

interface DpadProps {
  onDrive: (vx: number, wz: number) => void;
  onForwardHoldChange: (held: boolean) => void;
  speed: number;
  onSpeedChange?: (spd: number) => void;
  keysActive: boolean;
  onFocusPage: () => void;
  /** True while the UI bridge is offline / telemetry never seen (RTL+offline
   *  rework 2, item 4): drive commands cannot reach the robot, so every
   *  D-pad button disables with the shared offline reason line. The drive
   *  handlers themselves are untouched. */
  disabled?: boolean;
  disabledReason?: string | null;
}

export const Dpad: React.FC<DpadProps> = ({
  onDrive,
  onForwardHoldChange,
  speed,
  onSpeedChange,
  keysActive,
  onFocusPage,
  disabled = false,
  disabledReason = null,
}) => {
  const { t, locale } = useI18n();
  const timerRef = useRef<number | null>(null);
  const activeDirRef = useRef<{ vx: number; wz: number } | null>(null);
  const pressStartTimeRef = useRef<number>(0);
  const holdCountRef = useRef<number>(0);

  const startHold = (vx: number, wz: number) => {
    stopHold(false);
    activeDirRef.current = { vx, wz };
    onForwardHoldChange(vx > 0);
    pressStartTimeRef.current = Date.now();
    holdCountRef.current = 0;
    onDrive(vx, wz);
    timerRef.current = window.setInterval(() => {
      if (activeDirRef.current) {
        holdCountRef.current++;
        onDrive(activeDirRef.current.vx, activeDirRef.current.wz);
      }
    }, 100);
  };

  const stopHold = (isRelease: boolean = true) => {
    if (timerRef.current !== null) {
      clearInterval(timerRef.current);
      timerRef.current = null;
    }
    const elapsed = Date.now() - pressStartTimeRef.current;
    const wasRealHold = holdCountRef.current >= 2 || elapsed >= 220;
    if (activeDirRef.current !== null) {
      activeDirRef.current = null;
      onForwardHoldChange(false);
      // If the button was genuinely held (> 220ms), send explicit 0 to stop NOW.
      // If it was just a quick tap/click (< 220ms), let the firmware TTL naturally expire.
      if (isRelease && wasRealHold) {
        onDrive(0, 0);
      }
    }
  };

  const handleClick = (vx: number, wz: number) => {
    // Single click trigger
    if (Date.now() - pressStartTimeRef.current > 200) return;
    onDrive(vx, wz);
  };

  // Commands come from the shared dpadCommands contract, so the on-screen
  // button always matches keyboard ArrowKey semantics (left = +wz turn).
  const begin = (button: DpadButton) => {
    const { vx, wz } = dpadCommand(button, speed);
    startHold(vx, wz);
  };
  const tap = (button: DpadButton) => {
    const { vx, wz } = dpadCommand(button, speed);
    handleClick(vx, wz);
  };

  useEffect(() => {
    return () => {
      if (timerRef.current !== null) {
        clearInterval(timerRef.current);
      }
    };
  }, []);

  // Rework 3 item 3: STOP stays the Latin safety word in every locale (same
  // size/weight, button never shrinks); in Arabic the MSA gloss توقف stacks
  // beneath it, exactly like the E-STOP header treatment.
  const StopLabel = locale !== 'ar' ? null : (
    <span dir="ltr" style={{ display: 'inline-flex', flexDirection: 'column', alignItems: 'center', lineHeight: 1.15 }}>
      <span>STOP</span>
      <span style={{ fontSize: 9, fontWeight: 700 }}>توقف</span>
    </span>
  );

  const dirBtnStyle = (button: DpadButton): React.CSSProperties =>
    button === 'stop'
      ? disabled
        ? { ...btnStyle, ...disabledButtonVisual, fontSize: 12, fontWeight: 800 }
        : {
            ...btnStyle,
            backgroundColor: 'rgba(239, 68, 68, 0.15)',
            border: '1.5px solid var(--color-danger)',
            color: 'var(--color-danger)',
            fontSize: 12,
            fontWeight: 800,
          }
      : disabled
        ? { ...btnStyle, ...disabledButtonVisual }
        : btnStyle;

  return (
    <div
      data-testid="dpad-container"
      style={{
        display: 'flex',
        flexDirection: 'column',
        alignItems: 'center',
        gap: 12,
        padding: 16,
        backgroundColor: 'var(--color-bg-card)',
        border: '1px solid var(--color-border-subtle)',
        borderRadius: 'var(--radius-md)',
      }}
    >
      <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', width: '100%' }}>
        <h3 style={{ fontSize: 13, fontWeight: 700, margin: 0, color: 'var(--color-text-muted)', display: 'flex', alignItems: 'center', gap: 6 }}>
          <Keyboard size={16} /> {t('dpad.title')}
        </h3>
        <div style={{ display: 'flex', gap: 4, alignItems: 'center' }}>
          {[0.25, 0.5, 1.0].map((spd) => (
            <button
              key={spd}
              onClick={() => onSpeedChange && onSpeedChange(spd)}
              style={{
                padding: '2px 6px',
                fontSize: 10,
                borderRadius: 4,
                backgroundColor: speed === spd ? 'var(--color-primary)' : 'var(--color-bg-surface)',
                color: speed === spd ? '#090d16' : 'var(--color-text-muted)',
                border: '1px solid var(--color-border-subtle)',
                cursor: 'pointer',
              }}
            >
              {spd}x
            </button>
          ))}
        </div>
      </div>

      {/* 3x3 Grid of Buttons.
          RTL rework 2, item 1 (safety): the grid is a dir="ltr" island in
          EVERY locale — physical driving directions must never mirror, so the
          left button (◀, +wz turn) is always the physically-left button. */}
      <div
        dir={dpadDirectionAttr(locale)}
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(3, 56px)',
          gridTemplateRows: 'repeat(3, 56px)',
          gap: 8,
          justifyContent: 'center',
          alignItems: 'center',
          userSelect: 'none',
          touchAction: 'none',
        }}
      >
        {/* Row 1 */}
        <div />
        <button
          data-testid="dpad-up"
          disabled={disabled}
          onPointerDown={(e) => { e.preventDefault(); begin('up'); }}
          onPointerUp={() => stopHold(true)}
          onPointerLeave={() => stopHold(true)}
          onPointerCancel={() => stopHold(true)}
          onClick={() => tap('up')}
          style={dirBtnStyle('up')}
        >
          {DPAD_GLYPHS.up}
        </button>
        <div />

        {/* Row 2 */}
        <button
          data-testid="dpad-left"
          disabled={disabled}
          onPointerDown={(e) => { e.preventDefault(); begin('left'); }}
          onPointerUp={() => stopHold(true)}
          onPointerLeave={() => stopHold(true)}
          onPointerCancel={() => stopHold(true)}
          onClick={() => tap('left')}
          style={dirBtnStyle('left')}
        >
          {DPAD_GLYPHS.left}
        </button>
        <button
          data-testid="dpad-stop"
          disabled={disabled}
          onClick={() => { stopHold(false); onDrive(0, 0); }}
          style={dirBtnStyle('stop')}
        >
          {StopLabel ?? 'STOP'}
        </button>
        <button
          data-testid="dpad-right"
          disabled={disabled}
          onPointerDown={(e) => { e.preventDefault(); begin('right'); }}
          onPointerUp={() => stopHold(true)}
          onPointerLeave={() => stopHold(true)}
          onPointerCancel={() => stopHold(true)}
          onClick={() => tap('right')}
          style={dirBtnStyle('right')}
        >
          {DPAD_GLYPHS.right}
        </button>

        {/* Row 3 */}
        <div />
        <button
          data-testid="dpad-down"
          disabled={disabled}
          onPointerDown={(e) => { e.preventDefault(); begin('down'); }}
          onPointerUp={() => stopHold(true)}
          onPointerLeave={() => stopHold(true)}
          onPointerCancel={() => stopHold(true)}
          onClick={() => tap('down')}
          style={dirBtnStyle('down')}
        >
          {DPAD_GLYPHS.down}
        </button>
        <div />
      </div>

      {/* Item 4: same offline reason pattern as the mode cards. */}
      {disabled && disabledReason && (
        <span
          data-testid="dpad-disabled-reason"
          style={{ fontSize: 11, color: 'var(--color-text-muted)', textAlign: 'center' }}
        >
          {disabledReason}
        </span>
      )}

      {/* Focus & Keyboard Driving Hint.
          Item 1: arrow runs inside the hint are LTR-isolated <bdi> islands. */}
      <div
        data-testid="keys-hint"
        onClick={onFocusPage}
        title={t('dpad.focusTitle')}
        style={{
          cursor: 'pointer',
          fontSize: 12,
          fontWeight: 600,
          padding: '6px 12px',
          borderRadius: 'var(--radius-sm)',
          backgroundColor: keysActive ? 'var(--color-success-bg)' : 'var(--color-bg-surface)',
          border: `1px solid ${keysActive ? 'var(--color-success)' : 'var(--color-border-subtle)'}`,
          color: keysActive ? 'var(--color-success)' : 'var(--color-text-muted)',
          textAlign: 'center',
          transition: 'all 0.15s ease',
        }}
      >
        <BidiText text={keysActive ? t('dpad.driving') : t('dpad.hint')} />
      </div>
    </div>
  );
};

const btnStyle: React.CSSProperties = {
  width: 56,
  height: 56,
  borderRadius: 'var(--radius-sm)',
  backgroundColor: 'var(--color-bg-surface)',
  border: '1px solid var(--color-border-subtle)',
  color: 'var(--color-text-main)',
  fontSize: 18,
  fontWeight: 700,
  display: 'flex',
  alignItems: 'center',
  justifyContent: 'center',
  cursor: 'pointer',
  userSelect: 'none',
  transition: 'background-color 0.1s ease',
};
