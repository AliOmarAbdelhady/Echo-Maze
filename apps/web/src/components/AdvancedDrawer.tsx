import React, { useState } from 'react';
import { Settings, Flame, Layers, ChevronDown, ChevronUp } from 'lucide-react';
import { useI18n, localizeStateWord } from '../i18n';

interface AdvancedDrawerProps {
  showHeatmap: boolean;
  setShowHeatmap: (v: boolean) => void;
  source: string;
  onModeToggle: () => void;
  mazeActive: boolean;
  mazeAlgo: string;
  setMazeAlgo: (v: any) => void;
  mazeStage: string;
  onMazeToggle: () => void;
  onMazeSolve: () => void;
  leaseRemainingMs: number;
  onAcquireLease: () => void;
  onReleaseLease: () => void;
  telemetry: any;
  isWheelSlip: boolean;
}

export const AdvancedDrawer: React.FC<AdvancedDrawerProps> = ({
  showHeatmap,
  setShowHeatmap,
  source,
  onModeToggle,
  mazeActive,
  mazeAlgo,
  setMazeAlgo,
  mazeStage,
  onMazeToggle,
  onMazeSolve,
  leaseRemainingMs,
  onAcquireLease,
  onReleaseLease,
  telemetry,
  isWheelSlip,
}) => {
  const { t, locale } = useI18n();
  const [isOpen, setIsOpen] = useState(true);

  return (
    <div
      data-testid="advanced-section"
      style={{
        backgroundColor: 'var(--color-bg-surface)',
        border: '1px solid var(--color-border)',
        borderRadius: 'var(--radius-md)',
        overflow: 'hidden',
        marginTop: 8,
      }}
    >
      {/* Drawer Toggle Header */}
      <button
        onClick={() => setIsOpen(!isOpen)}
        style={{
          width: '100%',
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'space-between',
          padding: '12px 18px',
          backgroundColor: 'var(--color-bg-card)',
          border: 'none',
          color: 'var(--color-text-muted)',
          cursor: 'pointer',
          fontSize: 13,
          fontWeight: 700,
        }}
      >
        <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
          <Settings size={16} color="var(--color-primary)" />
          <span>{t('advanced.title')}</span>
        </div>
        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          <span style={{ fontSize: 11, color: 'var(--color-text-dim)' }}>
            {isOpen ? t('advanced.collapse') : t('advanced.expand')}
          </span>
          {isOpen ? <ChevronUp size={16} /> : <ChevronDown size={16} />}
        </div>
      </button>

      {/* Drawer Content */}
      <div
        style={{
          display: isOpen ? 'flex' : 'none',
          flexDirection: 'column',
          gap: 16,
          padding: 16,
        }}
      >
        {/* Top Controls Row: Heatmap + Source */}
        <div style={{ display: 'flex', flexWrap: 'wrap', gap: 10, alignItems: 'center' }}>
          <button
            id="btn-toggle-heatmap"
            data-testid="toggle-heatmap"
            onClick={() => setShowHeatmap(!showHeatmap)}
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 6,
              padding: '6px 14px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 12,
              fontWeight: 600,
              backgroundColor: showHeatmap ? 'var(--color-primary-subtle)' : 'var(--color-bg-card)',
              color: showHeatmap ? 'var(--color-primary)' : 'var(--color-text-muted)',
              border: `1px solid ${showHeatmap ? 'var(--color-primary)' : 'var(--color-border-subtle)'}`,
              cursor: 'pointer',
              minHeight: 38,
            }}
          >
            <Layers size={15} />
            {showHeatmap ? t('advanced.heatmapOn') : t('advanced.heatmapOff')}
          </button>

          <button
            onClick={onModeToggle}
            style={{
              padding: '6px 14px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 12,
              fontWeight: 600,
              backgroundColor: 'var(--color-bg-card)',
              color: 'var(--color-accent)',
              border: '1px solid var(--color-border-subtle)',
              cursor: 'pointer',
              minHeight: 38,
            }}
          >
            {t('advanced.source', { source })}
          </button>

          {/* Teleop Control Lease Status Card */}
          <div
            data-testid="teleop-lease-card"
            style={{
              backgroundColor: 'var(--color-bg-card)',
              border: '1px solid var(--color-border-subtle)',
              padding: '6px 12px',
              borderRadius: 'var(--radius-sm)',
              display: 'flex',
              alignItems: 'center',
              gap: 12,
              fontSize: 12,
            }}
          >
            <div>
              <span style={{ color: 'var(--color-text-dim)', fontSize: 10, display: 'block' }}>{t('advanced.lease')}</span>
              <span
                data-testid="teleop-lease-status"
                style={{
                  fontWeight: 700,
                  color: leaseRemainingMs > 0 ? 'var(--color-success)' : 'var(--color-warning)',
                }}
              >
                {leaseRemainingMs > 0 ? t('advanced.leaseHeld', { s: (leaseRemainingMs / 1000).toFixed(1) }) : t('advanced.leaseExpired')}
              </span>
            </div>
            <div style={{ display: 'flex', gap: 6 }}>
              <button
                data-testid="btn-acquire-lease"
                onClick={onAcquireLease}
                style={{
                  backgroundColor: 'var(--color-primary)',
                  color: '#090d16',
                  fontWeight: 700,
                  padding: '4px 10px',
                  borderRadius: 4,
                  border: 'none',
                  cursor: 'pointer',
                  fontSize: 11,
                  minHeight: 32,
                }}
              >
                {t('advanced.acquire')}
              </button>
              <button
                data-testid="btn-release-lease"
                onClick={onReleaseLease}
                style={{
                  backgroundColor: 'var(--color-bg-surface)',
                  color: 'var(--color-text-muted)',
                  fontWeight: 600,
                  padding: '4px 10px',
                  borderRadius: 4,
                  border: '1px solid var(--color-border-subtle)',
                  cursor: 'pointer',
                  fontSize: 11,
                  minHeight: 32,
                }}
              >
                {t('advanced.release')}
              </button>
            </div>
          </div>
        </div>

        {/* Autonomous Micromouse Maze Mode Box */}
        <div
          style={{
            backgroundColor: 'var(--color-bg-card)',
            border: '1px solid var(--color-border-subtle)',
            borderRadius: 'var(--radius-sm)',
            padding: 14,
            display: 'flex',
            flexDirection: 'column',
            gap: 12,
          }}
        >
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
            <span
              data-testid="maze-status"
              style={{
                fontSize: 13,
                fontWeight: 700,
                color:
                  mazeStage === 'SOLVED'
                    ? 'var(--color-success)'
                    : mazeStage === 'SPEED_RUN'
                    ? 'var(--color-accent)'
                    : mazeStage === 'EXPLORING'
                    ? 'var(--color-warning)'
                    : 'var(--color-text-muted)',
              }}
            >
              {t('advanced.stage', { stage: localizeStateWord(mazeStage, locale, t) })}
            </span>
            {mazeStage === 'SOLVED' && (
              <span
                data-testid="maze-solved-badge"
                style={{
                  backgroundColor: 'var(--color-success-bg)',
                  border: '1px solid var(--color-success)',
                  color: 'var(--color-success)',
                  padding: '2px 8px',
                  borderRadius: 4,
                  fontSize: 11,
                  fontWeight: 800,
                }}
              >
                {t('advanced.solved')}
              </span>
            )}
          </div>

          <div style={{ display: 'flex', flexWrap: 'wrap', gap: 10, alignItems: 'center' }}>
            <label style={{ fontSize: 12, color: 'var(--color-text-muted)', display: 'inline-flex', alignItems: 'center', flexWrap: 'wrap', gap: 8, maxWidth: '100%' }}>
              <span>{t('advanced.algorithm')}</span>
              <select
                value={mazeAlgo}
                onChange={(e) => setMazeAlgo(e.target.value)}
                style={{
                  backgroundColor: 'var(--color-bg-surface)',
                  color: 'var(--color-text-main)',
                  minHeight: 38,
                  lineHeight: 1.5,
                  padding: '4px 10px',
                  borderRadius: 'var(--radius-sm)',
                  border: '1px solid var(--color-border-subtle)',
                  fontSize: 12,
                  maxWidth: '100%',
                }}
              >
                <option value="FLOOD_FILL">{t('advanced.algorithmFloodFill')}</option>
                <option value="PLEDGE">{t('advanced.algorithmPledge')}</option>
                <option value="WALL_LEFT">{t('advanced.algorithmWallLeft')}</option>
                <option value="WALL_RIGHT">{t('advanced.algorithmWallRight')}</option>
              </select>
            </label>

            <button
              data-testid="btn-maze-toggle"
              onClick={onMazeToggle}
              style={{
                padding: '8px 16px',
                borderRadius: 'var(--radius-sm)',
                fontWeight: 700,
                fontSize: 13,
                backgroundColor: mazeActive ? 'var(--color-danger)' : 'var(--color-warning)',
                color: '#090d16',
                border: 'none',
                cursor: 'pointer',
                display: 'flex',
                alignItems: 'center',
                gap: 6,
                minHeight: 38,
              }}
            >
              <Flame size={16} />
              {mazeActive ? t('advanced.mazeAbort') : t('advanced.mazeStart')}
            </button>

            <button
              data-testid="btn-maze-solve"
              onClick={onMazeSolve}
              style={{
                padding: '8px 14px',
                borderRadius: 'var(--radius-sm)',
                fontWeight: 700,
                fontSize: 13,
                backgroundColor: 'var(--color-bg-surface)',
                color: 'var(--color-success)',
                border: '1px solid var(--color-success)',
                cursor: 'pointer',
                minHeight: 38,
              }}
            >
              {t('advanced.solve')}
            </button>
          </div>
        </div>

        {/* Diagnostic Raw Telemetry */}
        <div
          style={{
            display: 'grid',
            gridTemplateColumns: 'repeat(auto-fit, minmax(130px, 1fr))',
            gap: 10,
          }}
        >
          <div style={{ backgroundColor: 'var(--color-bg-card)', padding: 10, borderRadius: 'var(--radius-sm)' }}>
            <span style={{ fontSize: 10, color: 'var(--color-text-dim)' }}>{t('advanced.encoderTicks')}</span>
            <p style={{ margin: '4px 0 0 0', fontWeight: 700, color: 'var(--color-text-main)', fontFamily: 'var(--font-family-mono)', fontSize: 12 }}>
              {telemetry.ticksL} / {telemetry.ticksR}
            </p>
          </div>

          <div style={{ backgroundColor: 'var(--color-bg-card)', padding: 10, borderRadius: 'var(--radius-sm)' }}>
            <span style={{ fontSize: 10, color: 'var(--color-text-dim)' }}>
              {t('advanced.pwmApplied')}{telemetry.pwmSource === 'requested' ? t('advanced.pwmRequested') : ''}
            </span>
            <p
              data-testid={telemetry.manualBlocked ? 'pwm-applied-blocked' : 'pwm-applied'}
              style={{
                margin: '4px 0 0 0',
                fontWeight: 700,
                color: telemetry.manualBlocked ? 'var(--color-warning, #d19a0a)' : 'var(--color-text-main)',
                fontFamily: 'var(--font-family-mono)',
                fontSize: 12,
              }}
            >
              {telemetry.pwmL} / {telemetry.pwmR}
              {telemetry.manualBlocked ? t('advanced.forwardBlocked') : ''}
            </p>
          </div>

          <div style={{ backgroundColor: 'var(--color-bg-card)', padding: 10, borderRadius: 'var(--radius-sm)' }}>
            <span style={{ fontSize: 10, color: 'var(--color-text-dim)' }}>{t('advanced.faultMask')}</span>
            <p style={{ margin: '4px 0 0 0', fontWeight: 700, color: telemetry.fault === 0 ? 'var(--color-success)' : 'var(--color-danger)', fontFamily: 'var(--font-family-mono)', fontSize: 12 }}>
              0x{telemetry.fault.toString(16).padStart(2, '0').toUpperCase()} {telemetry.fault === 0 ? t('advanced.nominal') : t('advanced.faultActive')}
            </p>
          </div>

          <div style={{ backgroundColor: 'var(--color-bg-card)', padding: 10, borderRadius: 'var(--radius-sm)' }}>
            <span style={{ fontSize: 10, color: 'var(--color-text-dim)' }}>{t('advanced.traction')}</span>
            <p style={{ margin: '4px 0 0 0', fontWeight: 700, color: isWheelSlip ? 'var(--color-warning)' : 'var(--color-success)', fontSize: 12 }}>
              {isWheelSlip ? t('advanced.slipDetected') : t('advanced.tractionOk')}
            </p>
          </div>
        </div>
      </div>
    </div>
  );
};
