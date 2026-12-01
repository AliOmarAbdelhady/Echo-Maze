import React, { useEffect, useState } from 'react';
import {
  Modal,
  View,
  Text,
  TouchableOpacity,
  TextInput,
  StyleSheet,
} from 'react-native';
import { theme } from '../theme';
import { api } from '../logic/api';
import {
  executeDisarmStep,
  executePlacementAndArm,
  isCellMismatch,
} from '../logic/recoverFlow';
import type { RecoverStep, SimPoseInfo } from '../logic/types';

export interface RecoverModalProps {
  isOpen: boolean;
  onClose: () => void;
  gatewayBase: string;
  currentCell: { row: number; col: number; heading: number };
  maxRows: number;
  maxCols: number;
  poseKnown?: boolean;
  initialStep?: RecoverStep;
  onRecoverSuccess: () => void;
  onError: (msg: string) => void;
  onEstop?: () => void;
}

export const RecoverModal: React.FC<RecoverModalProps> = ({
  isOpen,
  onClose,
  gatewayBase,
  currentCell,
  maxRows,
  maxCols,
  poseKnown = true,
  initialStep,
  onRecoverSuccess,
  onError,
  onEstop,
}) => {
  const [step, setStep] = useState<RecoverStep>(initialStep || 'IDLE');
  const [row, setRow] = useState<number>(currentCell.row ?? 0);
  const [col, setCol] = useState<number>(currentCell.col ?? 0);
  const [heading, setHeading] = useState<number>(currentCell.heading ?? 0);
  const [statusMsg, setStatusMsg] = useState<string>('');
  const [errorMsg, setErrorMsg] = useState<string>('');
  const [simPose, setSimPose] = useState<SimPoseInfo | null>(null);
  const [mismatchConfirmed, setMismatchConfirmed] = useState<boolean>(false);
  const [entered, setEntered] = useState<boolean>(poseKnown);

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
    setEntered(poseKnown);

    // Probe simulator ground truth
    api
      .fetchSimPose(gatewayBase)
      .then((d) => setSimPose(d))
      .catch(() => setSimPose({ available: false }));

    if (initialStep === 'ASK_POSITION') {
      setStep('ASK_POSITION');
      setStatusMsg(
        poseKnown
          ? 'Step 1 complete: Disarmed. Where is the robot positioned now?'
          : 'Position unknown after manual driving: enter where the car really is.',
      );
    } else if (initialStep === 'ARMING') {
      setStep('ARMING');
      setStatusMsg('Motors arming (attempt 1/5)... Waiting for confirmed ARMED state.');
    } else {
      // Execute step 1: Disarm
      runDisarmStep();
    }
  }, [isOpen, initialStep, currentCell.row, currentCell.col, currentCell.heading, poseKnown, gatewayBase]);

  const runDisarmStep = async () => {
    try {
      await executeDisarmStep(gatewayBase, {
        onStepChange: setStep,
        onStatusMsg: setStatusMsg,
        onErrorMsg: (err) => {
          setErrorMsg(err);
          if (err) onError(err);
        },
      });
    } catch (err: any) {
      // Error callback already called in executeDisarmStep
    }
  };

  const useSimulatorPosition = () => {
    if (!simPose?.available || simPose.row === undefined || simPose.col === undefined) return;
    setRow(simPose.row);
    setCol(simPose.col);
    setHeading(simPose.heading ?? 0);
    setMismatchConfirmed(false);
    setEntered(true);
    setStatusMsg(
      `Position taken from the simulator: (${simPose.row}, ${simPose.col}) facing ${simPose.heading_label ?? '?'}.`,
    );
  };

  const handleConfirmAndResume = async () => {
    if (cellMismatch && !mismatchConfirmed) {
      setMismatchConfirmed(true);
      return;
    }

    try {
      await executePlacementAndArm({
        gatewayBase,
        row,
        col,
        heading,
        onStepChange: setStep,
        onStatusMsg: setStatusMsg,
        onErrorMsg: (err) => {
          setErrorMsg(err);
          if (err) onError(err);
        },
        onRecoverSuccess: () => {
          onRecoverSuccess();
          onClose();
        },
      });
    } catch (err: any) {
      // Handled in callback
    }
  };

  const headingNames = ['N', 'E', 'S', 'W'];
  const cellMismatch = poseKnown && isCellMismatch(row, col, currentCell.row ?? 0, currentCell.col ?? 0);

  return (
    <Modal
      visible={isOpen}
      transparent
      animationType="fade"
      onRequestClose={onClose}
    >
      <View style={styles.overlay}>
        <View testID="recover-panel" style={styles.modalContent}>
          {/* Header */}
          <View style={styles.header}>
            <View style={styles.titleRow}>
              <Text style={styles.icon}>🔄</Text>
              <Text style={styles.title}>Guided Safety Recovery</Text>
            </View>
            <View style={styles.headerActions}>
              {Boolean(onEstop) && (
                <TouchableOpacity
                  testID="btn-estop-modal"
                  accessibilityRole="button"
                  accessibilityLabel="E-STOP inside recovery modal"
                  onPress={onEstop}
                  style={styles.estopModalBtn}
                >
                  <Text style={styles.estopModalText}>🛑 E-STOP</Text>
                </TouchableOpacity>
              )}
              <TouchableOpacity
                testID="recover-close-btn"
                accessibilityLabel="Close"
                onPress={onClose}
                style={styles.closeBtn}
              >
                <Text style={styles.closeBtnText}>✕</Text>
              </TouchableOpacity>
            </View>
          </View>

          {/* Stepper Progress */}
          <View style={styles.stepsRow}>
            <View
              style={[
                styles.stepChip,
                step === 'DISARMING' && styles.stepChipActive,
                (step === 'ASK_POSITION' || step === 'PLACING' || step === 'ARMING' || step === 'DONE') &&
                  styles.stepChipDone,
              ]}
            >
              <Text style={styles.stepChipText}>1. Disarm</Text>
            </View>

            <View
              style={[
                styles.stepChip,
                (step === 'ASK_POSITION' || step === 'PLACING') && styles.stepChipActive,
                (step === 'ARMING' || step === 'DONE') && styles.stepChipDone,
              ]}
            >
              <Text style={styles.stepChipText}>2. Place Robot</Text>
            </View>

            <View
              style={[
                styles.stepChip,
                step === 'ARMING' && styles.stepChipActive,
                step === 'DONE' && styles.stepChipDone,
              ]}
            >
              <Text style={styles.stepChipText}>3. Re-Arm</Text>
            </View>
          </View>

          {/* Position Confirmation Form */}
          {(step === 'ASK_POSITION' || step === 'PLACING' || step === 'ARMING') && (
            <View style={styles.formContainer}>
              <Text style={styles.formHeadline}>Where is the robot located right now?</Text>
              {poseKnown ? (
                <Text style={styles.formNotice}>
                  Last known position (prefilled): ({currentCell.row ?? 0}, {currentCell.col ?? 0}) — check that it matches where the robot physically stands.
                </Text>
              ) : (
                <Text
                  testID="recover-pose-unknown"
                  style={styles.poseUnknownNotice}
                >
                  Position unknown after manual driving: enter where the car really is
                </Text>
              )}

              {simPose?.available && (
                <TouchableOpacity
                  testID="recover-use-sim-pos"
                  accessibilityLabel="Use simulator position"
                  onPress={useSimulatorPosition}
                  style={styles.simPosBtn}
                >
                  <Text style={styles.simPosBtnText}>
                    Use simulator position ({simPose.row}, {simPose.col} facing {simPose.heading_label})
                  </Text>
                </TouchableOpacity>
              )}

              {step === 'ASK_POSITION' && cellMismatch && (
                <View testID="recover-mismatch-warning" style={styles.mismatchWarning}>
                  <Text style={styles.mismatchText}>
                    ⚠️ Mismatch with brain's last known cell ({currentCell.row ?? 0}, {currentCell.col ?? 0}).
                    Ensure the robot physically sits in ({row}, {col}).
                  </Text>
                </View>
              )}

              <View style={styles.inputsRow}>
                <View style={styles.inputItem}>
                  <Text style={styles.inputLabel}>Row:</Text>
                  <TextInput
                    testID={poseKnown || entered ? 'recover-row' : 'recover-row-empty'}
                    accessibilityLabel="Recover row"
                    keyboardType="numeric"
                    value={poseKnown || entered ? String(row) : ''}
                    placeholder="Row"
                    placeholderTextColor={theme.colors.textMuted}
                    onChangeText={(val) => {
                      const num = parseInt(val, 10);
                      if (!isNaN(num) && num >= 0 && num < maxRows) {
                        setRow(num);
                        setEntered(true);
                        setMismatchConfirmed(false);
                      } else if (val === '') {
                        setEntered(false);
                      }
                    }}
                    style={styles.coordInput}
                  />
                </View>

                <View style={styles.inputItem}>
                  <Text style={styles.inputLabel}>Col:</Text>
                  <TextInput
                    testID={poseKnown || entered ? 'recover-col' : 'recover-col-empty'}
                    accessibilityLabel="Recover col"
                    keyboardType="numeric"
                    value={poseKnown || entered ? String(col) : ''}
                    placeholder="Col"
                    placeholderTextColor={theme.colors.textMuted}
                    onChangeText={(val) => {
                      const num = parseInt(val, 10);
                      if (!isNaN(num) && num >= 0 && num < maxCols) {
                        setCol(num);
                        setEntered(true);
                        setMismatchConfirmed(false);
                      } else if (val === '') {
                        setEntered(false);
                      }
                    }}
                    style={styles.coordInput}
                  />
                </View>

                <View style={styles.inputItem}>
                  <Text style={styles.inputLabel}>Facing:</Text>
                  <View style={styles.facingRow}>
                    {headingNames.map((dir, idx) => (
                      <TouchableOpacity
                        key={dir}
                        testID={`recover-heading-${dir}`}
                        accessibilityRole="button"
                        accessibilityLabel={`Facing ${dir}`}
                        onPress={() => {
                          setHeading(idx);
                          setMismatchConfirmed(false);
                        }}
                        style={[
                          styles.facingBtn,
                          heading === idx && styles.facingBtnActive,
                        ]}
                      >
                        <Text
                          style={[
                            styles.facingBtnText,
                            heading === idx && styles.facingBtnTextActive,
                          ]}
                        >
                          {dir}
                        </Text>
                      </TouchableOpacity>
                    ))}
                  </View>
                </View>
              </View>
            </View>
          )}

          {/* Status and Error Messages */}
          {Boolean(statusMsg) && (
            <Text
              testID="recover-status-msg"
              style={[
                styles.statusMsg,
                step === 'DONE' && { color: theme.colors.success },
              ]}
            >
              {statusMsg}
            </Text>
          )}

          {Boolean(errorMsg) && (
            <Text testID="recover-error-msg" style={styles.errorMsg}>
              ⚠️ {errorMsg}
            </Text>
          )}

          {/* Actions */}
          <View style={styles.bottomActions}>
            <TouchableOpacity
              testID="recover-cancel-btn"
              onPress={onClose}
              style={styles.cancelBtn}
            >
              <Text style={styles.cancelBtnText}>Cancel</Text>
            </TouchableOpacity>

            {step === 'ASK_POSITION' && (
              <TouchableOpacity
                testID="recover-confirm-btn"
                disabled={!entered}
                accessibilityState={{ disabled: !entered }}
                onPress={handleConfirmAndResume}
                style={[
                  styles.confirmBtn,
                  !entered && styles.confirmBtnDisabled,
                  mismatchConfirmed && cellMismatch && styles.confirmBtnMismatch,
                ]}
              >
                <Text
                  style={[
                    styles.confirmBtnText,
                    !entered && { color: theme.colors.textDim },
                    mismatchConfirmed && cellMismatch && { color: '#ffffff' },
                  ]}
                >
                  {cellMismatch && !mismatchConfirmed
                    ? 'Check Position Mismatch'
                    : mismatchConfirmed && cellMismatch
                    ? `Yes — Place at (${row}, ${col}) & Re-Arm`
                    : 'Confirm Placement & Re-Arm'}
                </Text>
              </TouchableOpacity>
            )}

            {step === 'ERROR' && (
              <TouchableOpacity
                testID="btn-recover-retry"
                onPress={runDisarmStep}
                style={styles.retryBtn}
              >
                <Text style={styles.retryBtnText}>Retry Recovery</Text>
              </TouchableOpacity>
            )}
          </View>
        </View>
      </View>
    </Modal>
  );
};

const styles = StyleSheet.create({
  overlay: {
    flex: 1,
    backgroundColor: 'rgba(0, 0, 0, 0.75)',
    justifyContent: 'center',
    alignItems: 'center',
    padding: 16,
  },
  modalContent: {
    width: '100%',
    maxWidth: 420,
    backgroundColor: theme.colors.bgSurface,
    borderRadius: theme.radius.lg,
    borderWidth: 1.5,
    borderColor: theme.colors.borderSubtle,
    padding: 18,
    gap: 14,
  },
  header: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  headerActions: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  estopModalBtn: {
    minHeight: 44,
    minWidth: 44,
    paddingHorizontal: 12,
    backgroundColor: theme.colors.danger,
    borderRadius: theme.radius.sm,
    justifyContent: 'center',
    alignItems: 'center',
  },
  estopModalText: {
    color: '#ffffff',
    fontSize: 12,
    fontWeight: '800',
    letterSpacing: 0.5,
  },
  titleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  icon: {
    fontSize: 20,
  },
  title: {
    fontSize: 16,
    fontWeight: '800',
    color: theme.colors.textMain,
  },
  closeBtn: {
    width: 44,
    height: 44,
    borderRadius: 22,
    backgroundColor: theme.colors.bgCard,
    justifyContent: 'center',
    alignItems: 'center',
  },
  closeBtnText: {
    color: theme.colors.textMuted,
    fontSize: 14,
    fontWeight: '700',
  },
  stepsRow: {
    flexDirection: 'row',
    gap: 6,
  },
  stepChip: {
    flex: 1,
    paddingVertical: 8,
    paddingHorizontal: 8,
    borderRadius: 4,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    alignItems: 'center',
  },
  stepChipActive: {
    backgroundColor: theme.colors.primarySubtle,
    borderColor: theme.colors.primary,
  },
  stepChipDone: {
    backgroundColor: theme.colors.successBg,
    borderColor: theme.colors.success,
  },
  stepChipText: {
    fontSize: 11,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  formContainer: {
    backgroundColor: theme.colors.bgCard,
    borderRadius: theme.radius.sm,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    padding: 12,
    gap: 10,
  },
  formHeadline: {
    fontSize: 13,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  formNotice: {
    fontSize: 11,
    color: theme.colors.textMuted,
    lineHeight: 15,
  },
  poseUnknownNotice: {
    fontSize: 12,
    fontWeight: '600',
    color: theme.colors.warning,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.warning,
    borderRadius: theme.radius.sm,
    padding: 8,
  },
  simPosBtn: {
    minHeight: 44,
    paddingHorizontal: 12,
    borderRadius: theme.radius.sm,
    borderWidth: 1.5,
    borderColor: theme.colors.primary,
    backgroundColor: theme.colors.bgSurface,
    justifyContent: 'center',
    alignItems: 'center',
    alignSelf: 'flex-start',
  },
  simPosBtnText: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.primary,
  },
  mismatchWarning: {
    padding: 8,
    borderRadius: theme.radius.sm,
    backgroundColor: 'rgba(245, 158, 11, 0.15)',
    borderWidth: 1,
    borderColor: theme.colors.warning,
  },
  mismatchText: {
    fontSize: 12,
    fontWeight: '600',
    color: theme.colors.warning,
    lineHeight: 16,
  },
  inputsRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 10,
    flexWrap: 'wrap',
  },
  inputItem: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  inputLabel: {
    fontSize: 12,
    color: theme.colors.textMuted,
  },
  coordInput: {
    width: 48,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    color: theme.colors.textMain,
    textAlign: 'center',
    fontSize: 13,
    fontWeight: '600',
  },
  facingRow: {
    flexDirection: 'row',
    gap: 4,
  },
  facingBtn: {
    minWidth: 44,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
    paddingHorizontal: 6,
  },
  facingBtnActive: {
    backgroundColor: theme.colors.primary,
    borderColor: theme.colors.primary,
  },
  facingBtnText: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  facingBtnTextActive: {
    color: '#090d16',
  },
  statusMsg: {
    fontSize: 12,
    fontWeight: '600',
    color: theme.colors.primary,
  },
  errorMsg: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.danger,
  },
  bottomActions: {
    flexDirection: 'row',
    justifyContent: 'flex-end',
    gap: 8,
    marginTop: 4,
  },
  cancelBtn: {
    minHeight: 44,
    paddingHorizontal: 16,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  cancelBtnText: {
    fontSize: 13,
    fontWeight: '600',
    color: theme.colors.textMuted,
  },
  confirmBtn: {
    minHeight: 44,
    paddingHorizontal: 16,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.primary,
    justifyContent: 'center',
    alignItems: 'center',
  },
  confirmBtnDisabled: {
    opacity: 0.45,
  },
  confirmBtnMismatch: {
    backgroundColor: theme.colors.danger,
  },
  confirmBtnText: {
    fontSize: 13,
    fontWeight: '700',
    color: '#090d16',
  },
  retryBtn: {
    minHeight: 44,
    paddingHorizontal: 16,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.danger,
    justifyContent: 'center',
    alignItems: 'center',
  },
  retryBtnText: {
    fontSize: 13,
    fontWeight: '700',
    color: '#ffffff',
  },
});

export default RecoverModal;
