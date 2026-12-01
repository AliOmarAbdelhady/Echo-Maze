import React, { useState } from 'react';
import {
  AlertTriangle,
  AlertOctagon,
  CheckCircle2,
  Info,
  RotateCcw,
  ChevronDown,
  ChevronUp,
  ArrowRight,
} from 'lucide-react';
import type { FriendlyStatus, ScanProgress } from '../statusMapping';
import type { TelemetryFreshness } from '../telemetryFormat';
import { useI18n, localizeStateWord } from '../i18n';

interface StatusBannerProps {
  status: FriendlyStatus;
  autonomy: {
    mode: string;
    stage: string;
    faultReason: string;
    goal: { row: number; col: number } | null;
    scan?: ScanProgress | null;
  };
  robotCell: {
    row: number;
    col: number;
    heading: number;
    label: string;
    inside: boolean;
    provisional: boolean;
  };
  selectedCell: { row: number; col: number } | null;
  autonomyError: string;
  /** Drives the honest 'TELEMETRY: OK / STALE / NO DATA' details chip. */
  telemetryFreshness?: TelemetryFreshness;
  /** Rework 3 item 1: false until a real pose frame arrived — the details
   *  chip then shows an explicit unknown instead of the (0,0) placeholder. */
  poseKnown?: boolean;
  onRecoverClick: () => void;
}

export const StatusBanner: React.FC<StatusBannerProps> = ({
  status,
  autonomy,
  robotCell,
  selectedCell,
  autonomyError,
  telemetryFreshness = 'live',
  poseKnown = true,
  onRecoverClick,
}) => {
  const { t, locale } = useI18n();
  const [showDetails, setShowDetails] = useState(false);

  // Theme styling based on severity
  const severityStyles = {
    danger: {
      bg: 'var(--color-danger-bg)',
      border: 'var(--color-danger-border)',
      color: 'var(--color-danger)',
      icon: <AlertOctagon size={28} color="var(--color-danger)" />,
    },
    warning: {
      bg: 'var(--color-warning-bg)',
      border: 'var(--color-warning-border)',
      color: 'var(--color-warning)',
      icon: <AlertTriangle size={28} color="var(--color-warning)" />,
    },
    success: {
      bg: 'var(--color-success-bg)',
      border: 'var(--color-success-border)',
      color: 'var(--color-success)',
      icon: <CheckCircle2 size={28} color="var(--color-success)" />,
    },
    info: {
      bg: 'var(--color-primary-subtle)',
      border: 'var(--color-primary-border)',
      color: 'var(--color-primary)',
      icon: <Info size={28} color="var(--color-primary)" />,
    },
  }[status.severity];

  return (
    <section
      data-testid="status-banner"
      role="status"
      aria-live="polite"
      style={{
        position: 'relative',
        zIndex: 1,
        display: 'flex',
        flexDirection: 'column',
        gap: 10,
        backgroundColor: severityStyles.bg,
        border: `1.5px solid ${severityStyles.border}`,
        borderRadius: 'var(--radius-md)',
        padding: '14px 18px',
        boxShadow: status.severity === 'danger' ? 'var(--shadow-glow-danger)' : 'var(--shadow-sm)',
        transition: 'all 0.25s ease-in-out',
      }}
    >
      {/* Top Banner Row: Icon + Headline & Plain Text + Actions */}
      <div
        style={{
          display: 'flex',
          flexWrap: 'wrap',
          alignItems: 'center',
          justifyContent: 'space-between',
          gap: 14,
        }}
      >
        <div style={{ display: 'flex', alignItems: 'center', gap: 14, flex: 1, minWidth: 260 }}>
          <div style={{ flexShrink: 0 }}>{severityStyles.icon}</div>
          <div style={{ display: 'flex', flexDirection: 'column', gap: 2 }}>
            <div
              data-testid="status-banner-title"
              style={{
                fontSize: 16,
                fontWeight: 800,
                color: severityStyles.color,
                letterSpacing: '0.02em',
              }}
            >
              {status.headline}
            </div>
            <div
              data-testid="status-banner-msg"
              style={{
                fontSize: 14,
                fontWeight: 500,
                color: 'var(--color-text-main)',
              }}
            >
              {status.description}
            </div>
            <div
              data-testid="status-banner-next"
              style={{
                fontSize: 12,
                color: 'var(--color-text-muted)',
                display: 'flex',
                alignItems: 'center',
                gap: 5,
                marginTop: 2,
              }}
            >
              <ArrowRight size={13} color="var(--color-text-dim)" />
              <span>{t('banner.nextStep')} <strong>{status.nextAction}</strong></span>
            </div>
          </div>
        </div>

        {/* Action Controls in Banner */}
        <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
          {status.requiresRecover && (
            <button
              data-testid="btn-recover"
              onClick={onRecoverClick}
              style={{
                display: 'flex',
                alignItems: 'center',
                gap: 8,
                padding: '10px 18px',
                borderRadius: 'var(--radius-sm)',
                fontSize: 14,
                fontWeight: 800,
                backgroundColor: 'var(--color-danger)',
                color: '#ffffff',
                border: 'none',
                cursor: 'pointer',
                boxShadow: 'var(--shadow-glow-danger)',
                minHeight: 44,
              }}
            >
              <RotateCcw size={18} />
              {t('banner.recover')}
            </button>
          )}

          <button
            data-testid="status-details-toggle"
            onClick={() => setShowDetails(!showDetails)}
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 4,
              padding: '6px 10px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 12,
              fontWeight: 600,
              backgroundColor: 'var(--color-bg-surface)',
              color: 'var(--color-text-muted)',
              border: '1px solid var(--color-border-subtle)',
              cursor: 'pointer',
              minHeight: 36,
            }}
          >
            {t('banner.details')} {showDetails ? <ChevronUp size={14} /> : <ChevronDown size={14} />}
          </button>
        </div>
      </div>

      {/* Action / Autonomy Error Alert */}
      {autonomyError && (
        <div
          data-testid="autonomy-error"
          role="alert"
          style={{
            padding: '8px 12px',
            borderRadius: 'var(--radius-sm)',
            backgroundColor: 'rgba(239, 68, 68, 0.25)',
            border: '1px solid var(--color-danger)',
            color: '#fecaca',
            fontSize: 12,
            fontWeight: 600,
          }}
        >
          ⚠️ {autonomyError}
        </div>
      )}

      {/* Raw Technical Details Toggle Area */}
      <div
        data-testid="status-details-content"
        style={{
          display: showDetails ? 'flex' : 'none',
          flexWrap: 'wrap',
          alignItems: 'center',
          gap: 12,
          padding: '8px 12px',
          backgroundColor: 'var(--color-bg-surface)',
          border: '1px solid var(--color-border-subtle)',
          borderRadius: 'var(--radius-sm)',
          fontSize: 11,
          fontFamily: 'var(--font-family-mono)',
        }}
      >
        <span
          data-testid="autonomy-status"
          style={{
            fontWeight: 700,
            color:
              autonomy.stage === 'FAULT'
                ? 'var(--color-danger)'
                : ['ESCAPED', 'ARRIVED', 'COMPLETED', 'SOLVED', 'SCAN_COMPLETE'].includes(autonomy.stage)
                ? 'var(--color-success)'
                : 'var(--color-warning)',
          }}
        >
          {t('banner.modeStage', {
            // Rework 2 item 8: mode/stage words translate to MSA in Arabic.
            mode: localizeStateWord(autonomy.mode, locale, t),
            stage: localizeStateWord(autonomy.stage, locale, t),
          })}
        </span>

        <span data-testid="robot-cell" style={{ color: !poseKnown ? 'var(--color-text-dim)' : robotCell.provisional ? 'var(--color-warning)' : 'var(--color-success)' }}>
          {poseKnown
            ? <>{robotCell.provisional ? t('banner.positionEstimated') : 'A:'} ({robotCell.row},{robotCell.col}) {robotCell.label}{robotCell.inside ? '' : t('banner.outside')}</>
            : t('banner.positionUnknown')}
        </span>

        <span data-testid="selected-cell" style={{ color: 'var(--color-danger)' }}>
          {selectedCell ? t('banner.targetSet', { cell: `(${selectedCell.row},${selectedCell.col})` }) : t('banner.targetNone')}
        </span>

        {/* Honest telemetry chip (Defect 1): never claims OK with no data. */}
        <span
          data-testid="telemetry-state"
          style={{ color: telemetryFreshness === 'live' ? 'var(--color-text-dim)' : 'var(--color-warning)' }}
        >
          {telemetryFreshness === 'live' ? t('banner.telemetryOk') : telemetryFreshness === 'stale' ? t('banner.telemetryStale') : t('banner.telemetryNone')}
        </span>

        {autonomy.stage === 'FAULT' && autonomy.faultReason && (
          <span data-testid="autonomy-fault" style={{ color: 'var(--color-danger)', fontWeight: 600 }}>
            {t('banner.fault', { reason: autonomy.faultReason })}
          </span>
        )}
      </div>

      </section>
  );
};
