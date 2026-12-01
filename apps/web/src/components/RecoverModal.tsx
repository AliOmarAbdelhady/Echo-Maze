import React, { useState, useEffect } from 'react';
import { RotateCcw, Check, X } from 'lucide-react';
import { useI18n } from '../i18n';

interface RecoverModalProps {
  isOpen: boolean;
  onClose: () => void;
  gatewayBase: string;
  currentCell: { row: number; col: number; heading: number };
  maxRows: number;
  maxCols: number;
  /** False after manual driving (brain pose_known): the last known cell may be
   *  stale and must NOT be prefilled — the user has to enter the real position
   *  (or use the simulator position). Owner complaint + design decision, 2026-11-18. */
  poseKnown?: boolean;
  onRecoverSuccess: () => void;
  onError: (msg: string) => void;
}

export type RecoverStep = 'IDLE' | 'DISARMING' | 'ASK_POSITION' | 'PLACING' | 'ARMING' | 'DONE' | 'ERROR';

// Owner item 8 (2026-11-18, owner test: "after a stop, PLACE ROBOT at (0,0)
// while the car was elsewhere -> escape fails"): the position form is
// PREFILLED with the last known pose, offers the simulator's ground-truth
// position when one exists (sim stacks only - /api/sim/pose reports
// unavailable on a real robot), and asks for an explicit confirmation when
// the entered cell disagrees with the last known cell by >= 1 cell.
interface SimPoseInfo {
  available: boolean;
  row?: number;
  col?: number;
  heading?: number;
  heading_label?: string;
  reason?: string;
}

// Recover must follow the robot's CONFIRMED state, not the HTTP status of a
// command (measured 2026-11-17/18, S-ESTOP GUI runs): a command can be
// transmitted while the firmware has not reached the state yet, and an ARM
// sent in that window is rejected ERR_BAD_STATE with no retry. Each step now
// waits for /api/status to confirm the state, and ARM retries within bounds.
const STATUS_POLL_MS = 200;
const STATE_CONFIRM_TIMEOUT_MS = 5000;
const ARM_MAX_ATTEMPTS = 5;

/** Poll /api/status until robot_state === wanted on two consecutive polls
 *  (guards against the optimistic 1 s state_hold after DISARM), bounded by timeout. */
const waitForRobotState = async (
  gatewayBase: string,
  wanted: string,
  timeoutMs: number = STATE_CONFIRM_TIMEOUT_MS,
): Promise<void> => {
  const deadline = Date.now() + timeoutMs;
  let stable = 0;
  let last = 'unknown';
  while (Date.now() < deadline) {
    try {
      const res = await fetch(`${gatewayBase}/api/status`);
      if (res.ok) {
        const data = await res.json().catch(() => ({}));
        last = String(data.robot_state || 'unknown');
        stable = last === wanted ? stable + 1 : 0;
        if (stable >= 2) return;
      }
    } catch {
      // transient network error: keep polling until the deadline
    }
    await new Promise((r) => setTimeout(r, STATUS_POLL_MS));
  }
  throw new Error(`the robot did not confirm state ${wanted} in time (last seen: ${last})`);
};

export const RecoverModal: React.FC<RecoverModalProps> = ({
  isOpen,
  onClose,
  gatewayBase,
  currentCell,
  maxRows,
  maxCols,
  poseKnown = true,
  onRecoverSuccess,
  onError,
}) => {
  const { t } = useI18n();
  const [step, setStep] = useState<RecoverStep>('IDLE');
  const [row, setRow] = useState<number>(currentCell.row ?? 0);
  const [col, setCol] = useState<number>(currentCell.col ?? 0);
  const [heading, setHeading] = useState<number>(currentCell.heading ?? 0);
  const [statusMsg, setStatusMsg] = useState<string>('');
  const [errorMsg, setErrorMsg] = useState<string>('');
  const [simPose, setSimPose] = useState<SimPoseInfo | null>(null);
  const [mismatchConfirmed, setMismatchConfirmed] = useState<boolean>(false);
  // False while the position form is empty (pose unknown after manual driving):
  // nothing to prefill, so the user (or the simulator button) must supply it.
  const [entered, setEntered] = useState<boolean>(true);

  // When modal opens, initialize and execute Step 1: DISARM
  useEffect(() => {
    if (!isOpen) {
      setStep('IDLE');
      setErrorMsg('');
      setStatusMsg('');
      setSimPose(null);
      setMismatchConfirmed(false);
      setEntered(true);
      return;
    }

    setRow(currentCell.row ?? 0);
    setCol(currentCell.col ?? 0);
    setHeading(currentCell.heading ?? 0);
    setMismatchConfirmed(false);
    // Stale-belief guard: after manual driving the brain says pose_known=false and the
    // last known cell must NOT be offered as a prefill (it is exactly how the owner was
    // misled: prefill (0,0) while the car stood at (3,0)).
    setEntered(poseKnown);
    // Probe the simulator ground truth (sim stacks only; on a real robot the
    // endpoint answers available:false and the button never renders).
    fetch(`${gatewayBase}/api/sim/pose`)
      .then((r) => (r.ok ? r.json() : { available: false }))
      .then((d: SimPoseInfo) => setSimPose(d))
      .catch(() => setSimPose({ available: false }));
    runDisarmStep();
  }, [isOpen]);

  const useSimulatorPosition = () => {
    if (!simPose?.available || simPose.row === undefined || simPose.col === undefined) return;
    setRow(simPose.row);
    setCol(simPose.col);
    setHeading(simPose.heading ?? 0);
    setMismatchConfirmed(false);
    setEntered(true);
    setStatusMsg(
      t('recover.takenFromSimulator', { row: simPose.row, col: simPose.col, label: simPose.heading_label ?? '?' }),
    );
  };

  // The entered cell disagrees with the last known cell (Manhattan >= 1):
  // require one explicit confirmation before realign (owner item 8). With an
  // unknown pose there is nothing trusted to disagree with.
  const cellMismatch = poseKnown &&
    Math.abs((row ?? 0) - (currentCell.row ?? 0)) + Math.abs((col ?? 0) - (currentCell.col ?? 0)) >= 1;

  // Step 1: Disarm to unlatch E-STOP or fault, then WAIT for the confirmed
  // DISARMED state before offering the next step (an ARM that races a
  // mid-transition robot is rejected ERR_BAD_STATE - measured 2026-11-17).
  const runDisarmStep = async () => {
    setStep('DISARMING');
    setStatusMsg(t('recover.disarming'));
    setErrorMsg('');
    try {
      const res = await fetch(`${gatewayBase}/api/disarm`, { method: 'POST' });
      if (!res.ok) {
        const data = await res.json().catch(() => ({}));
        throw new Error(data.detail || `DISARM failed (HTTP ${res.status})`);
      }
      setStatusMsg(t('recover.waitingDisarmed'));
      await waitForRobotState(gatewayBase, 'DISARMED');
      // Confirmed disarmed, now ask where the robot is
      setStep('ASK_POSITION');
      setStatusMsg(t('recover.askPosition'));
    } catch (err: any) {
      const msg = err.message || t('recover.cannotReach');
      setErrorMsg(msg);
      onError(msg);
      setStep('ERROR');
    }
  };

  // Step 2 & 3: User confirms position -> realign -> arm (confirmed, bounded retry)
  const handleConfirmAndResume = async () => {
    // Mismatch guard (owner item 8): the first click on a disagreeing cell
    // only arms the warning; the second click (or the explicit confirm) proceeds.
    if (cellMismatch && !mismatchConfirmed) {
      setMismatchConfirmed(true);
      return;
    }
    // 2. Realign
    setStep('PLACING');
    setStatusMsg(t('recover.placing', { row, col }));
    setErrorMsg('');
    try {
      const realignRes = await fetch(`${gatewayBase}/api/brain/realign`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          start_row: row,
          start_col: col,
          start_heading: heading,
        }),
      });
      if (!realignRes.ok) {
        const data = await realignRes.json().catch(() => ({}));
        throw new Error(data.detail || `Place robot failed (HTTP ${realignRes.status})`);
      }

      // 3. Arm - bounded retry: a rejected ARM leaves the robot disarmed; wait
      // for the confirmed DISARMED state, then try again. Never an infinite loop.
      setStep('ARMING');
      setStatusMsg(t('recover.arming'));
      let lastErr = '';
      for (let attempt = 1; attempt <= ARM_MAX_ATTEMPTS; attempt++) {
        try {
          const armRes = await fetch(`${gatewayBase}/api/arm`, { method: 'POST' });
          if (armRes.ok) {
            setStatusMsg(t('recover.waitingArmed'));
            await waitForRobotState(gatewayBase, 'ARMED');
            setStep('DONE');
            setStatusMsg(t('recover.done'));
            onRecoverSuccess();
            setTimeout(() => {
              onClose();
            }, 1200);
            return;
          }
          const data = await armRes.json().catch(() => ({}));
          lastErr = data.detail || `ARM failed (HTTP ${armRes.status})`;
        } catch (err: any) {
          lastErr = err.message || 'ARM request failed';
        }
        if (attempt < ARM_MAX_ATTEMPTS) {
          setStatusMsg(
            t('recover.armRetry', { attempt, max: ARM_MAX_ATTEMPTS, error: lastErr }),
          );
          try {
            await waitForRobotState(gatewayBase, 'DISARMED', 2000);
          } catch {
            // still mid-transition: the next attempt is bounded anyway
          }
        }
      }
      throw new Error(t('recover.armFailed', { max: ARM_MAX_ATTEMPTS, error: lastErr }));
    } catch (err: any) {
      const msg = err.message || 'Recovery failed';
      setErrorMsg(msg);
      onError(msg);
      setStep('ERROR');
    }
  };

  if (!isOpen) return null;

  return (
    <div
      data-testid="recover-modal"
      style={{
        position: 'fixed',
        top: 0,
        left: 0,
        right: 0,
        bottom: 0,
        backgroundColor: 'rgba(9, 13, 22, 0.85)',
        backdropFilter: 'blur(6px)',
        zIndex: 9999,
        display: 'flex',
        alignItems: 'center',
        justifyContent: 'center',
        padding: 16,
      }}
    >
      <div
        data-testid="recover-panel"
        style={{
          width: '100%',
          maxWidth: 480,
          backgroundColor: 'var(--color-bg-surface)',
          border: '1.5px solid var(--color-danger-border)',
          borderRadius: 'var(--radius-lg)',
          padding: 24,
          boxShadow: 'var(--shadow-glow-danger)',
          display: 'flex',
          flexDirection: 'column',
          gap: 18,
        }}
      >
        {/* Header */}
        <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
          <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
            <div
              style={{
                width: 36,
                height: 36,
                borderRadius: '50%',
                backgroundColor: 'var(--color-danger-bg)',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'center',
              }}
            >
              <RotateCcw size={20} color="var(--color-danger)" />
            </div>
            <div>
              <h2 style={{ fontSize: 16, fontWeight: 800, margin: 0, color: 'var(--color-text-main)' }}>
                {t('recover.title')}
              </h2>
              <p style={{ fontSize: 12, color: 'var(--color-text-muted)', margin: 0 }}>
                {t('recover.subtitle')}
              </p>
            </div>
          </div>
          <button
            onClick={onClose}
            style={{
              background: 'none',
              border: 'none',
              color: 'var(--color-text-dim)',
              cursor: 'pointer',
              padding: 4,
            }}
          >
            <X size={20} />
          </button>
        </div>

        {/* Steps Progress */}
        <div style={{ display: 'flex', flexDirection: 'column', gap: 8 }}>
          {/* Step 1 */}
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 10,
              fontSize: 13,
              color: step === 'DISARMING' ? 'var(--color-primary)' : step !== 'IDLE' ? 'var(--color-success)' : 'var(--color-text-dim)',
            }}
          >
            <div
              style={{
                width: 22,
                height: 22,
                borderRadius: '50%',
                backgroundColor: step !== 'IDLE' && step !== 'DISARMING' ? 'var(--color-success)' : 'var(--color-bg-card)',
                color: '#090d16',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'center',
                fontSize: 11,
                fontWeight: 700,
              }}
            >
              {step !== 'IDLE' && step !== 'DISARMING' ? <Check size={14} strokeWidth={3} /> : '1'}
            </div>
            <span>{t('recover.step1')}</span>
          </div>

          {/* Step 2 */}
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 10,
              fontSize: 13,
              color: step === 'ASK_POSITION' || step === 'PLACING' ? 'var(--color-primary)' : ['ARMING', 'DONE'].includes(step) ? 'var(--color-success)' : 'var(--color-text-dim)',
            }}
          >
            <div
              style={{
                width: 22,
                height: 22,
                borderRadius: '50%',
                backgroundColor: ['ARMING', 'DONE'].includes(step) ? 'var(--color-success)' : step === 'ASK_POSITION' || step === 'PLACING' ? 'var(--color-primary)' : 'var(--color-bg-card)',
                color: '#090d16',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'center',
                fontSize: 11,
                fontWeight: 700,
              }}
            >
              {['ARMING', 'DONE'].includes(step) ? <Check size={14} strokeWidth={3} /> : '2'}
            </div>
            <span>{t('recover.step2')}</span>
          </div>

          {/* Step 3 */}
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 10,
              fontSize: 13,
              color: step === 'ARMING' ? 'var(--color-primary)' : step === 'DONE' ? 'var(--color-success)' : 'var(--color-text-dim)',
            }}
          >
            <div
              style={{
                width: 22,
                height: 22,
                borderRadius: '50%',
                backgroundColor: step === 'DONE' ? 'var(--color-success)' : step === 'ARMING' ? 'var(--color-primary)' : 'var(--color-bg-card)',
                color: '#090d16',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'center',
                fontSize: 11,
                fontWeight: 700,
              }}
            >
              {step === 'DONE' ? <Check size={14} strokeWidth={3} /> : '3'}
            </div>
            <span>{t('recover.step3')}</span>
          </div>
        </div>

        {/* Position Confirmation Form (Shown during Step 2) */}
        {(step === 'ASK_POSITION' || step === 'PLACING' || step === 'ARMING') && (
          <div
            style={{
              backgroundColor: 'var(--color-bg-card)',
              borderRadius: 'var(--radius-sm)',
              padding: 16,
              border: '1px solid var(--color-border-subtle)',
              display: 'flex',
              flexDirection: 'column',
              gap: 12,
            }}
          >
            <p style={{ fontSize: 13, fontWeight: 600, margin: 0, color: 'var(--color-text-main)' }}>
              {t('recover.where')}
            </p>
            {poseKnown ? (
              <p style={{ fontSize: 12, color: 'var(--color-text-muted)', margin: 0 }}>
                {t('recover.lastKnown', { row: currentCell.row ?? 0, col: currentCell.col ?? 0 })}
              </p>
            ) : (
              <p
                data-testid="recover-pose-unknown"
                style={{
                  fontSize: 12,
                  fontWeight: 600,
                  color: 'var(--color-warning, #e6a700)',
                  backgroundColor: 'var(--color-bg-card)',
                  border: '1px solid var(--color-warning, #e6a700)',
                  borderRadius: 'var(--radius-sm)',
                  padding: '8px 10px',
                  margin: 0,
                }}
              >
                {t('recover.poseUnknown')}
              </p>
            )}
            {simPose?.available && (
              <button
                data-testid="recover-use-sim-pos"
                onClick={useSimulatorPosition}
                style={{
                  padding: '8px 14px',
                  borderRadius: 'var(--radius-sm)',
                  fontSize: 12,
                  fontWeight: 700,
                  backgroundColor: 'var(--color-bg-card)',
                  color: 'var(--color-primary)',
                  border: '1.5px solid var(--color-primary)',
                  cursor: 'pointer',
                  alignSelf: 'flex-start',
                  minHeight: 40,
                }}
              >
                {t('recover.useSimulator', { row: simPose.row ?? 0, col: simPose.col ?? 0, label: simPose.heading_label ?? '?' })}
              </button>
            )}
            {step === 'ASK_POSITION' && cellMismatch && (
              <div
                data-testid="recover-mismatch-warning"
                style={{
                  fontSize: 12,
                  fontWeight: 600,
                  color: 'var(--color-warning, #e6a700)',
                  backgroundColor: 'var(--color-bg-card)',
                  border: '1px solid var(--color-warning, #e6a700)',
                  borderRadius: 'var(--radius-sm)',
                  padding: '8px 10px',
                }}
              >
                {mismatchConfirmed
                  ? t('recover.mismatchConfirmed', { row, col, lastRow: currentCell.row ?? 0, lastCol: currentCell.col ?? 0 })
                  : t('recover.mismatch', { row, col, lastRow: currentCell.row ?? 0, lastCol: currentCell.col ?? 0 })}
              </div>
            )}
            <div style={{ display: 'flex', flexWrap: 'wrap', gap: 12, alignItems: 'center' }}>
              <label style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>
                {t('recover.row')}
                <input
                  type="number"
                  min={0}
                  max={maxRows - 1}
                  value={entered ? row : ''}
                  data-testid={entered ? undefined : 'recover-row-empty'}
                  onChange={(e) => { setRow(Number(e.target.value || 0)); setMismatchConfirmed(false); setEntered(true); }}
                  style={{
                    width: 56,
                    padding: '6px 8px',
                    marginLeft: 6,
                    borderRadius: 'var(--radius-sm)',
                    backgroundColor: 'var(--color-bg-surface)',
                    border: '1px solid var(--color-border-subtle)',
                    color: 'var(--color-text-main)',
                    textAlign: 'center',
                  }}
                />
              </label>

              <label style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>
                {t('recover.col')}
                <input
                  type="number"
                  min={0}
                  max={maxCols - 1}
                  value={entered ? col : ''}
                  data-testid={entered ? undefined : 'recover-col-empty'}
                  onChange={(e) => { setCol(Number(e.target.value || 0)); setMismatchConfirmed(false); setEntered(true); }}
                  style={{
                    width: 56,
                    padding: '6px 8px',
                    marginLeft: 6,
                    borderRadius: 'var(--radius-sm)',
                    backgroundColor: 'var(--color-bg-surface)',
                    border: '1px solid var(--color-border-subtle)',
                    color: 'var(--color-text-main)',
                    textAlign: 'center',
                  }}
                />
              </label>

              <label style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>
                {t('recover.facing')}
                <select
                  value={heading}
                  onChange={(e) => setHeading(Number(e.target.value))}
                  style={{
                    padding: '6px 10px',
                    marginLeft: 6,
                    borderRadius: 'var(--radius-sm)',
                    backgroundColor: 'var(--color-bg-surface)',
                    border: '1px solid var(--color-border-subtle)',
                    color: 'var(--color-text-main)',
                  }}
                >
                  <option value={0}>{t('stepper.north')}</option>
                  <option value={1}>{t('stepper.east')}</option>
                  <option value={2}>{t('stepper.south')}</option>
                  <option value={3}>{t('stepper.west')}</option>
                </select>
              </label>
            </div>
          </div>
        )}

        {/* Live Status / Error Message */}
        {statusMsg && (
          <div style={{ fontSize: 13, color: step === 'DONE' ? 'var(--color-success)' : 'var(--color-primary)', fontWeight: 500 }}>
            {statusMsg}
          </div>
        )}
        {errorMsg && (
          <div style={{ fontSize: 13, color: 'var(--color-danger)', fontWeight: 600 }}>
            ⚠️ {errorMsg}
          </div>
        )}

        {/* Bottom Action Buttons */}
        <div style={{ display: 'flex', justifyContent: 'flex-end', gap: 10, marginTop: 4 }}>
          <button
            onClick={onClose}
            style={{
              padding: '8px 16px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 13,
              fontWeight: 600,
              backgroundColor: 'var(--color-bg-card)',
              color: 'var(--color-text-muted)',
              border: '1px solid var(--color-border-subtle)',
              cursor: 'pointer',
              minHeight: 44,
            }}
          >
            {t('recover.cancel')}
          </button>

          {step === 'ASK_POSITION' && (
            <button
              data-testid="recover-confirm-btn"
              onClick={handleConfirmAndResume}
              disabled={!entered}
              style={{
                padding: '8px 20px',
                borderRadius: 'var(--radius-sm)',
                fontSize: 13,
                fontWeight: 700,
                backgroundColor: mismatchConfirmed && cellMismatch ? 'var(--color-danger)' : 'var(--color-primary)',
                color: mismatchConfirmed && cellMismatch ? '#ffffff' : '#090d16',
                border: 'none',
                cursor: entered ? 'pointer' : 'not-allowed',
                opacity: entered ? 1 : 0.45,
                minHeight: 44,
              }}
            >
              {cellMismatch && !mismatchConfirmed
                ? t('recover.checkMismatch')
                : mismatchConfirmed && cellMismatch
                  ? t('recover.confirmMismatch', { row, col })
                  : t('recover.confirm')}
            </button>
          )}

          {step === 'ERROR' && (
            <button
              onClick={runDisarmStep}
              style={{
                padding: '8px 20px',
                borderRadius: 'var(--radius-sm)',
                fontSize: 13,
                fontWeight: 700,
                backgroundColor: 'var(--color-danger)',
                color: '#ffffff',
                border: 'none',
                cursor: 'pointer',
                minHeight: 44,
              }}
            >
              {t('recover.retry')}
            </button>
          )}
        </div>
      </div>
    </div>
  );
};
