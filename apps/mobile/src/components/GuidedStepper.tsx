import React from 'react';
import {
  View,
  Text,
  TextInput,
  TouchableOpacity,
  StyleSheet,
} from 'react-native';
import { theme } from '../theme';

export interface GuidedStepperProps {
  isArmed: boolean;
  hasPlacedRobot: boolean;
  currentMode: string;
  placeRow: string;
  setPlaceRow: (val: string) => void;
  placeCol: string;
  setPlaceCol: (val: string) => void;
  placeHeading: number;
  setPlaceHeading: (val: number) => void;
  placeMsg: string;
  isPlacing: boolean;
  isArming?: boolean;
  onPlaceRobot: () => void;
  onArmToggle: () => void;
  maxRows?: number;
  maxCols?: number;
}

export const GuidedStepper: React.FC<GuidedStepperProps> = ({
  isArmed,
  hasPlacedRobot,
  currentMode,
  placeRow,
  setPlaceRow,
  placeCol,
  setPlaceCol,
  placeHeading,
  setPlaceHeading,
  placeMsg,
  isPlacing,
  isArming,
  onPlaceRobot,
  onArmToggle,
  maxRows,
  maxCols,
}) => {
  // Step 1: Place robot (Marked complete if motors are armed or if user placed robot)
  const step1Done = isArmed || hasPlacedRobot;
  const step1Active = !isArmed && !hasPlacedRobot;

  // Step 2: Arm motors (Marked complete if motors are armed)
  const step2Done = isArmed;
  const step2Active = !isArmed && hasPlacedRobot;

  // Step 3: Choose mode
  const activeModes = ['ESCAPE', 'A_TO_B', 'EXPLORING', 'TRACKING_PATH', 'NAVIGATING', 'SPEED_RUN', 'ARRIVED', 'ESCAPED', 'SOLVED', 'COMPLETED', 'MANUAL'];
  const isModeActive = activeModes.includes((currentMode || '').toUpperCase());
  const step3Done = isArmed && isModeActive && currentMode !== 'IDLE';
  const step3Active = isArmed && !step3Done;

  const headingNames = ['N', 'E', 'S', 'W'];

  return (
    <View testID="guided-stepper" style={styles.container}>
      {/* 3-Step Indicator Bar */}
      <View style={styles.stepsRow}>
        {/* Step 1 */}
        <View
          testID="step-place-robot"
          style={[
            styles.stepPill,
            step1Active && styles.stepPillActive,
            step1Done && styles.stepPillDone,
          ]}
        >
          <View
            style={[
              styles.stepBadge,
              step1Done && styles.stepBadgeDone,
              step1Active && styles.stepBadgeActive,
            ]}
          >
            <Text style={styles.stepBadgeText}>{step1Done ? '✓' : '1'}</Text>
          </View>
          <View style={styles.stepTextContainer}>
            <Text style={[styles.stepTitle, step1Active && styles.stepTitleActive]}>
              1. Place robot
            </Text>
            <Text style={styles.stepSubtitle}>
              {step1Done ? 'Placed' : 'Set cell & dir'}
            </Text>
          </View>
        </View>

        {/* Step 2 */}
        <View
          testID="step-arm-motors"
          style={[
            styles.stepPill,
            step2Active && styles.stepPillActive,
            step2Done && styles.stepPillDone,
          ]}
        >
          <View
            style={[
              styles.stepBadge,
              step2Done && styles.stepBadgeDone,
              step2Active && styles.stepBadgeActive,
            ]}
          >
            <Text style={styles.stepBadgeText}>{step2Done ? '✓' : '2'}</Text>
          </View>
          <View style={styles.stepTextContainer}>
            <Text style={[styles.stepTitle, step2Active && styles.stepTitleActive]}>
              2. Arm motors
            </Text>
            <Text style={styles.stepSubtitle}>
              {step2Done ? 'Motors armed' : 'Click to arm'}
            </Text>
          </View>
        </View>

        {/* Step 3 */}
        <View
          testID="step-choose-mode"
          style={[
            styles.stepPill,
            step3Active && styles.stepPillActive,
            step3Done && styles.stepPillDone,
          ]}
        >
          <View
            style={[
              styles.stepBadge,
              step3Done && styles.stepBadgeDone,
              step3Active && styles.stepBadgeActive,
            ]}
          >
            <Text style={styles.stepBadgeText}>{step3Done ? '✓' : '3'}</Text>
          </View>
          <View style={styles.stepTextContainer}>
            <Text style={[styles.stepTitle, step3Active && styles.stepTitleActive]}>
              3. Choose mode
            </Text>
            <Text style={styles.stepSubtitle}>
              {step3Done ? 'Mode active' : 'Pick mode'}
            </Text>
          </View>
        </View>
      </View>

      {/* Place Robot Interactive Form - Only visible before ARM */}
      {!isArmed && (
        <View testID="place-robot" style={styles.formContainer}>
          <Text style={styles.formTitle}>📍 1. PLACE ROBOT (before ARM)</Text>

          <View style={styles.inputsRow}>
            <View style={styles.inputGroup}>
              <Text style={styles.inputLabel}>Row</Text>
              <TextInput
                testID="place-row"
                accessibilityLabel="Place row"
                keyboardType="numeric"
                value={placeRow}
                onChangeText={setPlaceRow}
                placeholder="0"
                placeholderTextColor={theme.colors.textMuted}
                style={styles.textInput}
              />
            </View>

            <View style={styles.inputGroup}>
              <Text style={styles.inputLabel}>Col</Text>
              <TextInput
                testID="place-col"
                accessibilityLabel="Place col"
                keyboardType="numeric"
                value={placeCol}
                onChangeText={setPlaceCol}
                placeholder="0"
                placeholderTextColor={theme.colors.textMuted}
                style={styles.textInput}
              />
            </View>

            <View style={styles.inputGroup}>
              <Text style={styles.inputLabel}>Facing</Text>
              <View testID="place-heading" style={styles.headingButtonsRow}>
                {headingNames.map((dir, idx) => (
                  <TouchableOpacity
                    key={dir}
                    testID={`place-heading-${dir}`}
                    accessibilityLabel={`Facing ${dir}`}
                    onPress={() => setPlaceHeading(idx)}
                    style={[
                      styles.headingBtn,
                      placeHeading === idx && styles.headingBtnActive,
                    ]}
                  >
                    <Text
                      style={[
                        styles.headingBtnText,
                        placeHeading === idx && styles.headingBtnTextActive,
                      ]}
                    >
                      {dir}
                    </Text>
                  </TouchableOpacity>
                ))}
              </View>
            </View>
          </View>

          <View style={styles.actionsRow}>
            <TouchableOpacity
              testID="btn-place-robot"
              accessibilityLabel="PLACE ROBOT"
              disabled={isPlacing}
              onPress={onPlaceRobot}
              style={[
                styles.placeBtn,
                isPlacing && { opacity: 0.6 },
              ]}
            >
              <Text style={styles.placeBtnText}>
                {isPlacing ? 'PLACING...' : 'PLACE ROBOT'}
              </Text>
            </TouchableOpacity>

            <TouchableOpacity
              testID="btn-arm"
              accessibilityLabel="ARM MOTORS"
              disabled={isArming}
              onPress={onArmToggle}
              style={styles.armBtn}
            >
              <Text style={styles.armBtnText}>ARM MOTORS</Text>
            </TouchableOpacity>
          </View>

          {Boolean(placeMsg) && (
            <Text testID="place-robot-msg" style={styles.placeSuccessMsg}>
              {placeMsg}
            </Text>
          )}
        </View>
      )}
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    marginVertical: 6,
    gap: 10,
  },
  stepsRow: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    gap: 4,
  },
  stepPill: {
    flex: 1,
    flexDirection: 'column',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 3,
    paddingVertical: 6,
    paddingHorizontal: 2,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1.5,
    borderColor: theme.colors.borderSubtle,
  },
  stepPillActive: {
    borderColor: theme.colors.primary,
    backgroundColor: theme.colors.primarySubtle,
  },
  stepPillDone: {
    borderColor: theme.colors.success,
    backgroundColor: theme.colors.successBg,
  },
  stepBadge: {
    width: 20,
    height: 20,
    borderRadius: 10,
    backgroundColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  stepBadgeActive: {
    backgroundColor: theme.colors.primary,
  },
  stepBadgeDone: {
    backgroundColor: theme.colors.success,
  },
  stepBadgeText: {
    fontSize: 10,
    fontWeight: '700',
    color: '#090d16',
  },
  stepTextContainer: {
    alignItems: 'center',
    justifyContent: 'center',
  },
  stepTitle: {
    fontSize: 11,
    fontWeight: '700',
    color: theme.colors.textMuted,
    textAlign: 'center',
  },
  stepTitleActive: {
    color: theme.colors.textMain,
    fontWeight: '800',
  },
  stepSubtitle: {
    fontSize: 9,
    color: theme.colors.textDim,
    textAlign: 'center',
  },
  formContainer: {
    padding: 12,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    gap: 10,
  },
  formTitle: {
    fontSize: 13,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  inputsRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 12,
    flexWrap: 'wrap',
  },
  inputGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  inputLabel: {
    fontSize: 12,
    color: theme.colors.textMuted,
  },
  textInput: {
    width: 50,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    color: theme.colors.textMain,
    textAlign: 'center',
    fontSize: 14,
    fontWeight: '600',
    paddingHorizontal: 4,
  },
  headingButtonsRow: {
    flexDirection: 'row',
    gap: 4,
  },
  headingBtn: {
    minWidth: 44,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
    paddingHorizontal: 8,
  },
  headingBtnActive: {
    backgroundColor: theme.colors.primary,
    borderColor: theme.colors.primary,
  },
  headingBtnText: {
    fontSize: 13,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  headingBtnTextActive: {
    color: '#090d16',
  },
  actionsRow: {
    flexDirection: 'row',
    gap: 10,
    marginTop: 4,
  },
  placeBtn: {
    flex: 1,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.primary,
    justifyContent: 'center',
    alignItems: 'center',
  },
  placeBtnText: {
    fontSize: 13,
    fontWeight: '700',
    color: '#090d16',
  },
  armBtn: {
    flex: 1,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.success,
    justifyContent: 'center',
    alignItems: 'center',
  },
  armBtnText: {
    fontSize: 13,
    fontWeight: '700',
    color: '#090d16',
  },
  placeSuccessMsg: {
    fontSize: 12,
    fontWeight: '600',
    color: theme.colors.success,
  },
});

export default GuidedStepper;
