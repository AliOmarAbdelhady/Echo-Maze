import React from 'react';
import { Trophy, Play, XCircle, Zap, Bot, User } from 'lucide-react';
import { useI18n } from '../i18n';
import { BidiText } from './BidiText';
import {
  formatTime,
  leaderboard,
  type CompactRun,
} from '../../../../packages/wow-core/src/ghostRace.js';

export interface GhostPanelProps {
  bestRobotRun: CompactRun | null;
  runs: CompactRun[];
  racing: boolean;
  raceElapsedMs: number;
  splitMs: number;
  lastRaceResult: { humanMs: number; robotMs: number; aheadMs: number } | null;
  onStartRace: () => void;
  onCancelRace: () => void;
  robotCell: { row: number; col: number; heading: number };
}

export function GhostPanel({
  bestRobotRun,
  runs,
  racing,
  raceElapsedMs,
  splitMs,
  lastRaceResult,
  onStartRace,
  onCancelRace,
  robotCell,
}: GhostPanelProps) {
  const { t } = useI18n();
  const lb = leaderboard(runs, 5);

  const splitFormatted =
    splitMs > 0
      ? `+${(splitMs / 1000).toFixed(1)}s`
      : `${(splitMs / 1000).toFixed(1)}s`;

  return (
    <section data-testid="ghost-panel" style={styles.panel}>
      {/* Header */}
      <div style={styles.header}>
        <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
          <Trophy size={18} color="var(--color-accent, #38bdf8)" />
          <span style={styles.title}>{t('ghost.title')}</span>
          <span style={styles.badge}>{t('ghost.badge')}</span>
        </div>
        {racing && (
          <span
            style={{
              fontSize: 11,
              fontWeight: 800,
              color: '#38bdf8',
              backgroundColor: 'rgba(56, 189, 248, 0.15)',
              padding: '2px 8px',
              borderRadius: 4,
              animation: 'pulse 1.5s infinite',
            }}
          >
            {t('ghost.liveTrial')}
          </span>
        )}
      </div>

      {/* Target Course & Best Robot Info */}
      {bestRobotRun ? (
        <div style={styles.courseCard}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
            <span style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>
              <BidiText
                text={t('ghost.course', {
                  from: `(${bestRobotRun.startCell.row},${bestRobotRun.startCell.col})`,
                  to: `(${bestRobotRun.goalCell.row},${bestRobotRun.goalCell.col})`,
                })}
              />
            </span>
            <span style={{ fontSize: 12, fontWeight: 700, color: '#38bdf8' }}>
              {t('ghost.record', { time: formatTime(bestRobotRun.durationMs) })}
            </span>
          </div>
          <div style={{ fontSize: 11, color: 'var(--color-text-dim)', marginTop: 2 }}>
            {t('ghost.youAreAt', { row: robotCell.row, col: robotCell.col })}
          </div>

          {/* Action Button: Race the robot */}
          <div style={{ display: 'flex', gap: 8, marginTop: 8 }}>
            {!racing ? (
              <button
                data-testid="ghost-start"
                type="button"
                onClick={onStartRace}
                style={styles.startButton}
              >
                <Play size={15} />
                {t('ghost.race')}
              </button>
            ) : (
              <button
                type="button"
                onClick={onCancelRace}
                style={styles.cancelButton}
              >
                <XCircle size={15} />
                {t('ghost.cancelRace')}
              </button>
            )}
          </div>
        </div>
      ) : (
        <div style={styles.hintCard}>
          <Bot size={16} color="var(--color-text-dim)" />
          {/* Rework 2 item 2: only the A→B route run is an LTR island; the
              Arabic sentence itself keeps natural RTL flow (the old whole-
              sentence dir="ltr" bdi scrambled the Arabic punctuation). */}
          <span>
            <BidiText text={t('ghost.hint')} />
          </span>
        </div>
      )}

      {/* Active Race Status / Split */}
      {racing && (
        <div style={styles.activeRaceCard}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'baseline' }}>
            <span style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>{t('ghost.yourTime')}</span>
            <span style={{ fontSize: 18, fontWeight: 800, fontFamily: 'var(--font-family-mono)' }}>
              {formatTime(raceElapsedMs)}
            </span>
          </div>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'baseline', marginTop: 4 }}>
            <span style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>{t('ghost.split')}</span>
            <span
              data-testid="ghost-split"
              style={{
                fontSize: 16,
                fontWeight: 800,
                fontFamily: 'var(--font-family-mono)',
                color: splitMs >= 0 ? '#4ade80' : '#f87171',
              }}
            >
              {splitFormatted}
            </span>
          </div>
          <div style={{ fontSize: 11, color: 'var(--color-text-dim)', marginTop: 4 }}>
            {t('ghost.driveToCell', { row: bestRobotRun?.goalCell.row ?? 0, col: bestRobotRun?.goalCell.col ?? 0 })}
          </div>
        </div>
      )}

      {/* Last Result */}
      {!racing && lastRaceResult && (
        <div
          style={{
            ...styles.resultCard,
            borderColor: lastRaceResult.aheadMs >= 0 ? '#4ade80' : '#f87171',
            backgroundColor:
              lastRaceResult.aheadMs >= 0
                ? 'rgba(74, 222, 128, 0.1)'
                : 'rgba(248, 113, 113, 0.1)',
          }}
        >
          <div style={{ display: 'flex', alignItems: 'center', gap: 6, fontWeight: 700, fontSize: 13 }}>
            <Zap size={16} color={lastRaceResult.aheadMs >= 0 ? '#4ade80' : '#f87171'} />
            <span>
              {lastRaceResult.aheadMs >= 0
                ? t('ghost.beat', { time: `${(lastRaceResult.aheadMs / 1000).toFixed(1)}s` })
                : t('ghost.robotWon', { time: `${(Math.abs(lastRaceResult.aheadMs) / 1000).toFixed(1)}s` })}
            </span>
          </div>
          <div style={{ display: 'flex', justifyContent: 'space-between', fontSize: 11, color: 'var(--color-text-muted)', marginTop: 4 }}>
            <span>{t('ghost.humanTime', { time: formatTime(lastRaceResult.humanMs) })}</span>
            <span>{t('ghost.robotTime', { time: formatTime(lastRaceResult.robotMs) })}</span>
          </div>
        </div>
      )}

      {/* Leaderboard */}
      <div data-testid="ghost-leaderboard" style={styles.leaderboardSection}>
        <div style={{ fontSize: 11, fontWeight: 700, color: 'var(--color-text-dim)', textTransform: 'uppercase', letterSpacing: 0.5, marginBottom: 6 }}>
          {t('ghost.leaderboard')}
        </div>

        {lb.robot.length === 0 && lb.human.length === 0 ? (
          <div style={{ fontSize: 12, color: 'var(--color-text-muted)', fontStyle: 'italic' }}>
            {t('ghost.noRuns')}
          </div>
        ) : (
          <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
            {/* Combine and sort runs */}
            {[...lb.robot, ...lb.human]
              .sort((a, b) => a.durationMs - b.durationMs)
              .slice(0, 5)
              .map((run, idx) => {
                const isHuman = run.runner === 'human';
                return (
                  <div
                    key={run.id || `${run.runner}_${idx}`}
                    style={{
                      display: 'flex',
                      alignItems: 'center',
                      justifyContent: 'space-between',
                      padding: '4px 8px',
                      borderRadius: 4,
                      backgroundColor: 'rgba(255, 255, 255, 0.03)',
                      fontSize: 12,
                    }}
                  >
                    <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
                      <span style={{ fontWeight: 800, color: idx === 0 ? '#fbbf24' : 'var(--color-text-dim)', width: 14 }}>
                        #{idx + 1}
                      </span>
                      {isHuman ? (
                        <span style={{ display: 'flex', alignItems: 'center', gap: 4, color: '#38bdf8' }}>
                          <User size={13} /> {t('ghost.human')}
                        </span>
                      ) : (
                        <span style={{ display: 'flex', alignItems: 'center', gap: 4, color: '#818cf8' }}>
                          <Bot size={13} /> {t('ghost.robot')}
                        </span>
                      )}
                    </div>
                    <span style={{ fontFamily: 'var(--font-family-mono)', fontWeight: 700 }}>
                      {formatTime(run.durationMs)}
                    </span>
                  </div>
                );
              })}
          </div>
        )}
      </div>
    </section>
  );
}

const styles: Record<string, React.CSSProperties> = {
  panel: {
    display: 'flex',
    flexDirection: 'column',
    gap: 10,
    border: '1px solid var(--color-border-subtle)',
    borderRadius: 'var(--radius-md)',
    background: 'var(--color-bg-card)',
    padding: '12px 14px',
  },
  header: {
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  title: {
    fontWeight: 800,
    fontSize: 14,
    color: 'var(--color-text-main)',
  },
  badge: {
    fontSize: 10,
    fontWeight: 600,
    color: 'var(--color-text-dim)',
    backgroundColor: 'rgba(255, 255, 255, 0.05)',
    padding: '2px 6px',
    borderRadius: 4,
  },
  courseCard: {
    display: 'flex',
    flexDirection: 'column',
    padding: '8px 10px',
    borderRadius: 6,
    backgroundColor: 'var(--color-bg-surface, #141d2d)',
    border: '1px solid var(--color-border-subtle)',
  },
  hintCard: {
    display: 'flex',
    alignItems: 'center',
    gap: 8,
    padding: '8px 10px',
    borderRadius: 6,
    backgroundColor: 'var(--color-bg-surface, #141d2d)',
    fontSize: 12,
    color: 'var(--color-text-muted)',
  },
  startButton: {
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    width: '100%',
    padding: '8px 12px',
    borderRadius: 6,
    border: 'none',
    backgroundColor: '#0284c7',
    color: '#ffffff',
    fontWeight: 700,
    fontSize: 13,
    cursor: 'pointer',
    transition: 'background-color 0.15s ease',
  },
  cancelButton: {
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    width: '100%',
    padding: '8px 12px',
    borderRadius: 6,
    border: '1px solid var(--color-danger, #ef4444)',
    backgroundColor: 'transparent',
    color: 'var(--color-danger, #ef4444)',
    fontWeight: 700,
    fontSize: 13,
    cursor: 'pointer',
  },
  activeRaceCard: {
    display: 'flex',
    flexDirection: 'column',
    padding: '10px 12px',
    borderRadius: 6,
    backgroundColor: 'rgba(56, 189, 248, 0.08)',
    border: '1px solid rgba(56, 189, 248, 0.3)',
  },
  resultCard: {
    display: 'flex',
    flexDirection: 'column',
    padding: '8px 10px',
    borderRadius: 6,
    border: '1px solid',
  },
  leaderboardSection: {
    display: 'flex',
    flexDirection: 'column',
    borderTop: '1px solid var(--color-border-subtle)',
    paddingTop: 8,
  },
};
