import React from 'react';
import { Compass, Navigation, Crosshair, Radar } from 'lucide-react';
import type { ScanProgress } from '../statusMapping';
import { scanChipParts } from '../statusMapping';
import { useI18n } from '../i18n';
import { disabledButtonVisual } from '../buttonStates';
import { isScanParkingStage, modeRequestBusy } from '../interactionPolicy';

interface ModeCardsProps {
  currentMode: string;
  stage: string;
  /** The car is placed (or the brain already knows where it is). Missions arm the car themselves (2026-12-09). */
  isReady: boolean;
  /** False while the UI bridge is offline: motion commands cannot reach the
   *  robot, so the mode buttons render disabled with an offline reason
   *  (Defect 4). Handlers themselves are untouched. */
  canCommand: boolean;
  selectedCell: { row: number; col: number } | null;
  goalCell: { row: number; col: number } | null;
  scan?: ScanProgress | null;
  onEscape: () => void;
  onManual: () => void;
  onAutonomousGo: () => void;
  onScanStart?: () => void;
  onScanStop?: () => void;
  pendingMode?: string | null;
  modeSwitchNotice?: string;
}

/** Inline arrow for the "A → B" label (Defect 6): the → text glyph falls back
 *  to dots in some font stacks; an SVG arrow renders identically everywhere. */
const ArrowGlyph: React.FC = () => (
  <svg width="14" height="14" viewBox="0 0 16 16" fill="none" aria-hidden="true" style={{ flexShrink: 0 }}>
    <path d="M2 8h11" stroke="currentColor" strokeWidth="2" strokeLinecap="round" />
    <path d="M9 3.5 13.5 8 9 12.5" stroke="currentColor" strokeWidth="2" strokeLinecap="round" strokeLinejoin="round" />
  </svg>
);

export const ModeCards: React.FC<ModeCardsProps> = ({
  currentMode,
  stage,
  isReady,
  canCommand,
  selectedCell,
  goalCell,
  scan,
  onEscape,
  onManual,
  onAutonomousGo,
  onScanStart,
  onScanStop,
  pendingMode = null,
  modeSwitchNotice = '',
}) => {
  const { t } = useI18n();
  const isEscapeActive = currentMode === 'ESCAPE' && ['ESCAPING', 'CONFIRMING_EXIT'].includes(stage);
  const escaped = currentMode === 'ESCAPE' && stage === 'ESCAPED';
  const isManualActive = currentMode === 'MANUAL';
  const isAutoActive = currentMode === 'A_TO_B' && ['PLANNING', 'TRACKING_PATH', 'NAVIGATING'].includes(stage);
  const arrived = currentMode === 'A_TO_B' && stage === 'ARRIVED'
    && (!selectedCell || (selectedCell.row === goalCell?.row && selectedCell.col === goalCell?.col));

  const isScanning = stage === 'SCANNING';
  const isStopping = stage === 'SCAN_STOPPING';
  const isPaused = stage === 'SCAN_PAUSED';
  const isScanActive = currentMode === 'SCAN' || ['SCANNING', 'SCAN_STOPPING', 'SCAN_PAUSED', 'SCAN_COMPLETE', 'SCAN_INCOMPLETE'].includes(stage);

  // Defect 4: reason text under a disabled button — offline outranks arming.
  const commandReason = !canCommand
    ? t('modes.offlineReason')
    : !isReady
      ? t('modes.requiresArmed')
      : null;

  return (
    <div
      style={{
        display: 'grid',
        gridTemplateColumns: 'repeat(auto-fit, minmax(240px, 1fr))',
        gap: 14,
      }}
    >
      {(pendingMode || modeSwitchNotice) && (
        <div
          data-testid="mode-switch-status"
          role="status"
          aria-live="polite"
          style={{ gridColumn: '1 / -1', padding: 12, borderRadius: 'var(--radius-sm)', background: 'var(--color-primary-subtle)', border: '1px solid var(--color-primary)', color: 'var(--color-text-main)', fontWeight: 700, textAlign: 'center' }}
        >
          {pendingMode
            ? t(isScanParkingStage(stage) ? 'modes.switching' : 'modes.starting', { mode: pendingMode === 'A_TO_B' ? t('modes.goTitle') : pendingMode === 'ESCAPE' ? t('modes.escapeTitle') : pendingMode === 'MANUAL' ? t('modes.manualTitle') : t('modes.scanTitle') })
            : modeSwitchNotice}
        </div>
      )}
      {/* Card 1: Escape the maze */}
      <div
        data-testid="card-escape"
        style={{
          display: 'flex',
          flexDirection: 'column',
          justifyContent: 'space-between',
          gap: 12,
          padding: 16,
          backgroundColor: isEscapeActive ? 'rgba(245, 158, 11, 0.08)' : 'var(--color-bg-card)',
          border: `1.5px solid ${isEscapeActive ? 'var(--color-warning)' : 'var(--color-border-subtle)'}`,
          borderRadius: 'var(--radius-md)',
          boxShadow: isEscapeActive ? '0 0 12px rgba(245, 158, 11, 0.25)' : 'none',
          transition: 'all 0.2s ease',
        }}
      >
        <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
              <Compass size={20} color="var(--color-warning)" />
              <h3 style={{ fontSize: 15, fontWeight: 700, margin: 0, color: 'var(--color-text-main)' }}>
                {t('modes.escapeTitle')}
              </h3>
            </div>
            {isEscapeActive && (
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 800,
                  padding: '2px 6px',
                  borderRadius: 4,
                  backgroundColor: 'var(--color-warning-bg)',
                  color: 'var(--color-warning)',
                  border: '1px solid var(--color-warning)',
                }}
              >
                {t('modes.active')}
              </span>
            )}
          </div>
          <p style={{ fontSize: 12, color: 'var(--color-text-muted)', margin: 0, lineHeight: 1.4 }}>
            {t('modes.escapeDescription')}
          </p>
        </div>

        <button
          data-testid="btn-escape"
          onClick={onEscape}
          disabled={escaped || isEscapeActive || !isReady || !canCommand || modeRequestBusy(pendingMode)}
          aria-busy={isEscapeActive || pendingMode === 'ESCAPE'}
          title={!canCommand ? t('modes.offlineReason') : escaped ? t('modes.escapedTitle') : !isReady ? t('modes.armFirst') : t('modes.escapeStartTitle')}
          style={{
            minHeight: 44,
            padding: '10px 16px',
            borderRadius: 'var(--radius-sm)',
            fontSize: 13,
            fontWeight: 700,
            // Rework 2 item 5: clearly-distinct disabled look (transparent +
            // dashed token border + reduced opacity) instead of the slate fill
            // that read like the outlined MANUAL button at 1440px.
            ...(!isReady || !canCommand
              ? disabledButtonVisual
              : {
                  backgroundColor: escaped ? 'var(--color-success-bg)' : isEscapeActive ? '#d97706' : '#f59e0b',
                  color: escaped ? 'var(--color-success)' : '#090d16',
                  border: 'none',
                }),
            cursor: !isReady || !canCommand || escaped || isEscapeActive ? 'not-allowed' : 'pointer',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            gap: 6,
            transition: 'background-color 0.15s ease',
          }}
        >
          <Compass size={16} />
          {escaped ? t('modes.escaped') : isEscapeActive ? t('modes.escapeRunning') : t('modes.escape')}
        </button>
        {commandReason && (
          <span style={{ fontSize: 11, color: 'var(--color-text-muted)', textAlign: 'center' }}>
            {commandReason}
          </span>
        )}
      </div>

      {/* Card 2: Scan the maze */}
      <div
        data-testid="card-scan"
        style={{
          display: 'flex',
          flexDirection: 'column',
          justifyContent: 'space-between',
          gap: 12,
          padding: 16,
          backgroundColor: isScanActive ? 'rgba(14, 165, 233, 0.08)' : 'var(--color-bg-card)',
          border: `1.5px solid ${isScanActive ? 'var(--color-primary)' : 'var(--color-border-subtle)'}`,
          borderRadius: 'var(--radius-md)',
          boxShadow: isScanActive ? 'var(--shadow-glow-primary)' : 'none',
          transition: 'all 0.2s ease',
        }}
      >
        <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
              <Radar size={20} color="var(--color-primary)" />
              <h3 style={{ fontSize: 15, fontWeight: 700, margin: 0, color: 'var(--color-text-main)' }}>
                {t('modes.scanTitle')}
              </h3>
            </div>
            {isScanActive && (
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 800,
                  padding: '2px 6px',
                  borderRadius: 4,
                  backgroundColor: 'var(--color-primary-subtle)',
                  color: 'var(--color-primary)',
                  border: '1px solid var(--color-primary)',
                }}
              >
                {isStopping ? t('modes.stopping') : isPaused ? t('modes.paused') : isScanning ? t('modes.scanning') : t('modes.active')}
              </span>
            )}
          </div>
          <p style={{ fontSize: 12, color: 'var(--color-text-muted)', margin: 0, lineHeight: 1.4 }}>
            {t('modes.scanDescription')}
          </p>
          <div
            data-testid="scan-progress"
            style={{
              fontSize: 12,
              fontWeight: 600,
              color: 'var(--color-text-muted)',
              display: 'flex',
              alignItems: 'center',
              gap: 6,
              flexWrap: 'wrap',
              marginTop: 4,
            }}
          >
            {/* Rework 3 item 1: numbers only from a real scan payload — with
                no scan object the chips say "no data", never a fake 0. */}
            {(() => {
              const parts = scanChipParts(scan);
              return (
                <>
                  <span>{parts.coverage !== null ? t('modes.coverage', { n: parts.coverage }) : t('modes.coverageUnknown')}</span>
                  <span>·</span>
                  <span>{parts.frontiers !== null ? t('modes.frontiers', { n: parts.frontiers }) : t('modes.frontiersUnknown')}</span>
                  {parts.walls !== null && parts.walls > 0 && (
                    <>
                      <span>·</span>
                      <span>{t('modes.walls', { n: parts.walls })}</span>
                    </>
                  )}
                </>
              );
            })()}
          </div>
        </div>

        <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
          <button
            data-testid="btn-scan"
            onClick={onScanStart}
            disabled={!isReady || !canCommand || isScanning || isStopping || Boolean(pendingMode)}
            title={
              !canCommand
                ? t('modes.offlineReason')
                : !isReady
                ? t('modes.armFirst')
                : isStopping
                ? t('modes.scanStoppingTitle')
                : isScanning
                ? t('modes.scanRunningTitle')
                : isPaused
                ? t('modes.scanResumeTitle')
                : t('modes.scanStartTitle')
            }
            style={{
              flex: 1,
              minHeight: 44,
              padding: '10px 16px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 13,
              fontWeight: 700,
              ...(!isReady || !canCommand || isScanning || isStopping
                ? disabledButtonVisual
                : {
                    backgroundColor: 'var(--color-primary)',
                    color: '#090d16',
                    border: 'none',
                  }),
              cursor: !isReady || !canCommand || isScanning || isStopping ? 'not-allowed' : 'pointer',
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
              gap: 6,
              transition: 'background-color 0.15s ease',
            }}
          >
            <Radar size={16} />
            {isPaused ? t('modes.resumeScan') : t('modes.startScan')}
          </button>

          <button
            data-testid="btn-stop-scan"
            onClick={onScanStop}
            disabled={!isScanning || Boolean(pendingMode)}
            title={!isScanning ? t('modes.stopScanIdleTitle') : t('modes.stopScanTitle')}
            style={{
              minHeight: 44,
              padding: '10px 16px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 13,
              fontWeight: 700,
              ...(isScanning
                ? {
                    backgroundColor: 'rgba(239, 68, 68, 0.15)',
                    color: 'var(--color-danger)',
                    border: '1px solid var(--color-danger)',
                  }
                : disabledButtonVisual),
              cursor: isScanning ? 'pointer' : 'not-allowed',
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
              gap: 6,
              transition: 'all 0.15s ease',
            }}
          >
            {t('modes.stopScan')}
          </button>
        </div>
        {commandReason && (
          <span style={{ fontSize: 11, color: 'var(--color-text-muted)', textAlign: 'center' }}>
            {commandReason}
          </span>
        )}
      </div>

      {/* Card 2: Drive with arrow keys */}
      <div
        data-testid="card-manual"
        style={{
          display: 'flex',
          flexDirection: 'column',
          justifyContent: 'space-between',
          gap: 12,
          padding: 16,
          backgroundColor: isManualActive ? 'rgba(14, 165, 233, 0.08)' : 'var(--color-bg-card)',
          border: `1.5px solid ${isManualActive ? 'var(--color-primary)' : 'var(--color-border-subtle)'}`,
          borderRadius: 'var(--radius-md)',
          boxShadow: isManualActive ? 'var(--shadow-glow-primary)' : 'none',
          transition: 'all 0.2s ease',
        }}
      >
        <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
              <Navigation size={20} color="var(--color-primary)" />
              <h3 style={{ fontSize: 15, fontWeight: 700, margin: 0, color: 'var(--color-text-main)' }}>
                {t('modes.manualTitle')}
              </h3>
            </div>
            {isManualActive && (
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 800,
                  padding: '2px 6px',
                  borderRadius: 4,
                  backgroundColor: 'var(--color-primary-subtle)',
                  color: 'var(--color-primary)',
                  border: '1px solid var(--color-primary)',
                }}
              >
                {t('modes.active')}
              </span>
            )}
          </div>
          <p style={{ fontSize: 12, color: 'var(--color-text-muted)', margin: 0, lineHeight: 1.4 }}>
            {t('modes.manualDescription')}
          </p>
        </div>

        <button
          data-testid="btn-manual"
          onClick={onManual}
          disabled={!canCommand || Boolean(pendingMode)}
          title={!isReady ? t('modes.armFirst') : t('modes.manualTitleAttr')}
          style={{
            minHeight: 44,
            padding: '10px 16px',
            borderRadius: 'var(--radius-sm)',
            fontSize: 13,
            fontWeight: 700,
            backgroundColor: isManualActive ? 'var(--color-border-subtle)' : 'var(--color-bg-surface)',
            color: 'var(--color-text-main)',
            border: '1px solid var(--color-border-subtle)',
            cursor: 'pointer',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            gap: 6,
          }}
        >
          <Navigation size={16} />
          {t('modes.manual')}
        </button>
      </div>

      {/* Card 3: Go to a cell (click the map) */}
      <div
        data-testid="card-autonomous"
        style={{
          display: 'flex',
          flexDirection: 'column',
          justifyContent: 'space-between',
          gap: 12,
          padding: 16,
          backgroundColor: isAutoActive ? 'rgba(14, 165, 233, 0.08)' : 'var(--color-bg-card)',
          border: `1.5px solid ${isAutoActive ? 'var(--color-primary)' : 'var(--color-border-subtle)'}`,
          borderRadius: 'var(--radius-md)',
          boxShadow: isAutoActive ? 'var(--shadow-glow-primary)' : 'none',
          transition: 'all 0.2s ease',
        }}
      >
        <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
              <Crosshair size={20} color="#f43f5e" />
              <h3 style={{ fontSize: 15, fontWeight: 700, margin: 0, color: 'var(--color-text-main)' }}>
                {t('modes.goTitle')}
              </h3>
            </div>
            {selectedCell && (
              <span
                style={{
                  fontSize: 11,
                  fontWeight: 700,
                  padding: '2px 8px',
                  borderRadius: 4,
                  backgroundColor: 'rgba(244, 63, 94, 0.15)',
                  color: '#f43f5e',
                  border: '1px solid rgba(244, 63, 94, 0.4)',
                }}
              >
                {t('modes.targetChip', { row: selectedCell.row, col: selectedCell.col })}
              </span>
            )}
          </div>
          <p style={{ fontSize: 12, color: 'var(--color-text-muted)', margin: 0, lineHeight: 1.4 }}>
            {isAutoActive ? t('modes.drivingToB') : arrived ? t('modes.arrivedAtB') : selectedCell
              ? t('modes.targetSelected', { row: selectedCell.row, col: selectedCell.col })
              : t('modes.noTarget')}
          </p>
        </div>

        <button
          data-testid="btn-autonomous"
          /* Rework 3 (found by the e2e suite): the raw onClick prop passed the
             click EVENT as the goal argument, so goal_cell serialized as {}
             and the bridge answered 400 "Bad Request or Validation Error".
             Call with no argument so the default (selectedCell) applies. */
          onClick={() => onAutonomousGo()}
          aria-busy={isAutoActive || pendingMode === 'A_TO_B'}
          disabled={isAutoActive || !canCommand || Boolean(pendingMode)}
          title={
            !canCommand
              ? t('modes.offlineReason')
              : !selectedCell
              ? t('modes.goPickTitle')
              : !isReady
              ? t('modes.armFirst')
              : t('modes.goToTitle', { row: selectedCell.row, col: selectedCell.col })
          }
          style={{
            minHeight: 44,
            padding: '10px 16px',
            borderRadius: 'var(--radius-sm)',
            fontSize: 13,
            fontWeight: 700,
            ...(selectedCell && canCommand
              ? {
                  backgroundColor: 'var(--color-primary)',
                  color: '#090d16',
                  border: 'none',
                }
              : disabledButtonVisual),
            cursor: selectedCell && canCommand ? 'pointer' : 'not-allowed',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            gap: 6,
            transition: 'all 0.15s ease',
          }}
        >
          <Crosshair size={16} />
          {selectedCell ? (
            t('modes.goTo', { row: selectedCell.row, col: selectedCell.col })
          ) : (
            // Defect 6: SVG arrow (font-stable) + AA disabled label color.
            // Rework 2 item 2: dir="ltr" + unicode-bidi isolate — route labels
            // always read A→B, never mirrored as "B → A" in Arabic/RTL, while
            // keeping the localized word ("ذاتي") outside the LTR island so it
            // stays next to the button icon in RTL.
            <>
              <span>{t('modes.autonomousLabel')}</span>
              <span
                dir="ltr"
                style={{ display: 'inline-flex', alignItems: 'center', gap: 6, unicodeBidi: 'isolate' }}
              >
                A <ArrowGlyph /> B
              </span>
            </>
          )}
        </button>
        {commandReason && (
          <span style={{ fontSize: 11, color: 'var(--color-text-muted)', textAlign: 'center' }}>
            {commandReason}
          </span>
        )}
      </div>
    </div>
  );
};
