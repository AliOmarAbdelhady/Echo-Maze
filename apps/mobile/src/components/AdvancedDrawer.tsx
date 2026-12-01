import React, { useState } from 'react';
import { View, Text, TouchableOpacity, StyleSheet } from 'react-native';
import { theme } from '../theme';
import type { MazeAlgorithm, TelemetryData } from '../logic/types';

export interface AdvancedDrawerProps {
  mazeActive: boolean;
  mazeAlgo: MazeAlgorithm;
  setMazeAlgo: (algo: MazeAlgorithm) => void;
  mazeStage: string;
  onMazeToggle: () => void;
  onMazeSolve: () => void;
  leaseRemainingMs: number;
  onAcquireLease: () => void;
  onReleaseLease: () => void;
  telemetry: TelemetryData;
  isWheelSlip?: boolean;
  showHeatmap?: boolean;
  onToggleHeatmap?: () => void;
  hapticsEnabled?: boolean;
  onToggleHaptics?: () => void;
}

export const AdvancedDrawer: React.FC<AdvancedDrawerProps> = ({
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
  isWheelSlip = false,
  showHeatmap = false,
  onToggleHeatmap,
  hapticsEnabled = true,
  onToggleHaptics,
}) => {
  const [isOpen, setIsOpen] = useState(false);

  const algorithms: Array<{ key: MazeAlgorithm; label: string }> = [
    { key: 'FLOOD_FILL', label: 'Flood-Fill' },
    { key: 'PLEDGE', label: 'Pledge' },
    { key: 'WALL_LEFT', label: 'Wall-Left' },
    { key: 'WALL_RIGHT', label: 'Wall-Right' },
  ];

  return (
    <View testID="advanced-section" style={styles.container}>
      <TouchableOpacity
        testID="advanced-toggle"
        onPress={() => setIsOpen(!isOpen)}
        style={styles.drawerHeader}
      >
        <View style={styles.titleRow}>
          <Text style={styles.icon}>⚙️</Text>
          <Text style={styles.title}>ADVANCED HUD & MICROMOUSE</Text>
        </View>
        <Text style={styles.toggleLabel}>{isOpen ? "Collapse" : "Expand"}</Text>
      </TouchableOpacity>

      {isOpen && (
        <View style={styles.content}>
          <TouchableOpacity testID="haptics-toggle" accessibilityRole="switch" accessibilityState={{ checked: hapticsEnabled }} onPress={onToggleHaptics} style={styles.heatmapToggleBtn}>
            <Text style={styles.heatmapToggleText}>HAPTICS: {hapticsEnabled ? 'ON' : 'OFF'}</Text>
          </TouchableOpacity>
          <TouchableOpacity
            testID="toggle-heatmap"
            accessibilityRole="button"
            accessibilityLabel={`Toggle heatmap overlay, currently ${showHeatmap ? 'on' : 'off'}`}
            onPress={onToggleHeatmap}
            style={[styles.heatmapToggleBtn, showHeatmap && styles.heatmapToggleBtnActive]}
          >
            <Text style={[styles.heatmapToggleText, showHeatmap && styles.heatmapToggleTextActive]}>
              HEATMAP OVERLAY: {showHeatmap ? 'ON' : 'OFF'}
            </Text>
          </TouchableOpacity>

          {/* Teleoperation Lease Section */}
          <View testID="teleop-lease-card" style={styles.box}>
            <View style={styles.rowBetween}>
              <Text style={styles.boxTitle}>TELEOP CONTROL LEASE</Text>
              <Text
                testID="teleop-lease-status"
                style={[
                  styles.leaseStatus,
                  leaseRemainingMs > 0 ? styles.leaseActive : styles.leaseExpired,
                ]}
              >
                {leaseRemainingMs > 0
                  ? `LEASE HELD (${(leaseRemainingMs / 1000).toFixed(1)}s)`
                  : 'LEASE EXPIRED'}
              </Text>
            </View>
            <View style={styles.leaseBtnRow}>
              <TouchableOpacity
                testID="btn-acquire-lease"
                accessibilityRole="button"
                accessibilityLabel="Acquire teleop control lease"
                onPress={onAcquireLease}
                style={styles.acquireBtn}
              >
                <Text style={styles.acquireBtnText}>ACQUIRE</Text>
              </TouchableOpacity>
              <TouchableOpacity
                testID="btn-release-lease"
                accessibilityRole="button"
                accessibilityLabel="Release teleop control lease"
                onPress={onReleaseLease}
                style={styles.releaseBtn}
              >
                <Text style={styles.releaseBtnText}>RELEASE</Text>
              </TouchableOpacity>
            </View>
          </View>

          {/* Autonomous Micromouse Maze Mode Box */}
          <View style={styles.box}>
            <View style={styles.rowBetween}>
              <Text testID="maze-status" style={styles.mazeStatus}>
                STAGE: {mazeStage}
              </Text>
              {mazeStage === 'SOLVED' && (
                <View testID="maze-solved-badge" style={styles.solvedBadge}>
                  <Text style={styles.solvedBadgeText}>SOLVED</Text>
                </View>
              )}
            </View>

            {/* Algorithm Select */}
            <View style={styles.algoSelector}>
              <Text style={styles.inputLabel}>Algorithm:</Text>
              <View style={styles.algoButtons}>
                {algorithms.map((a) => (
                  <TouchableOpacity
                    key={a.key}
                    testID={`algo-${a.key}`}
                    accessibilityRole="button"
                    accessibilityLabel={`Select algorithm ${a.label}`}
                    onPress={() => setMazeAlgo(a.key)}
                    style={[
                      styles.algoBtn,
                      mazeAlgo === a.key && styles.algoBtnActive,
                    ]}
                  >
                    <Text
                      style={[
                        styles.algoBtnText,
                        mazeAlgo === a.key && styles.algoBtnTextActive,
                      ]}
                    >
                      {a.label}
                    </Text>
                  </TouchableOpacity>
                ))}
              </View>
            </View>

            <View style={styles.mazeActionsRow}>
              <TouchableOpacity
                testID="btn-maze-toggle"
                accessibilityRole="button"
                accessibilityLabel={mazeActive ? 'Abort maze mode' : 'Start maze solver'}
                onPress={onMazeToggle}
                style={[
                  styles.mazeToggleBtn,
                  mazeActive ? styles.mazeToggleActive : styles.mazeToggleInactive,
                ]}
              >
                <Text style={styles.mazeToggleText}>
                  {mazeActive ? 'ABORT MAZE MODE' : 'START MAZE SOLVER'}
                </Text>
              </TouchableOpacity>

              <TouchableOpacity
                testID="btn-maze-solve"
                accessibilityRole="button"
                accessibilityLabel="Solve maze from current position"
                onPress={onMazeSolve}
                style={styles.mazeSolveBtn}
              >
                <Text style={styles.mazeSolveText}>SOLVE</Text>
              </TouchableOpacity>
            </View>
          </View>

          {/* Diagnostic Raw Telemetry */}
          <View style={styles.telemetryGrid}>
            <View style={styles.diagCard}>
              <Text style={styles.diagLabel}>ENCODER TICKS</Text>
              <Text style={styles.diagValue}>
                {telemetry.ticksL} / {telemetry.ticksR}
              </Text>
            </View>

            <View style={styles.diagCard}>
              <Text style={styles.diagLabel}>
                PWM APPLIED (L / R){telemetry.pwmSource === 'requested' ? ' (req)' : ''}
              </Text>
              <Text
                testID={telemetry.manualBlocked ? 'pwm-applied-blocked' : 'pwm-applied'}
                style={[
                  styles.diagValue,
                  telemetry.manualBlocked ? styles.colorWarning : null,
                ]}
              >
                {telemetry.pwmL} / {telemetry.pwmR}
                {telemetry.manualBlocked ? ' — FORWARD BLOCKED' : ''}
              </Text>
            </View>

            <View style={styles.diagCard}>
              <Text style={styles.diagLabel}>FAULT MASK</Text>
              <Text
                style={[
                  styles.diagValue,
                  telemetry.fault === 0 ? styles.colorSuccess : styles.colorDanger,
                ]}
              >
                0x{telemetry.fault.toString(16).padStart(2, '0').toUpperCase()}
              </Text>
            </View>

            <View style={styles.diagCard}>
              <Text style={styles.diagLabel}>TRACTION</Text>
              <Text
                style={[
                  styles.diagValue,
                  isWheelSlip ? styles.colorWarning : styles.colorSuccess,
                ]}
              >
                {isWheelSlip ? 'SLIP' : 'OK'}
              </Text>
            </View>
          </View>
        </View>
      )}
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.border,
    borderRadius: theme.radius.md,
    overflow: 'hidden',
    marginVertical: 6,
  },
  drawerHeader: {
    minHeight: 44,
    paddingHorizontal: 14,
    backgroundColor: theme.colors.bgCard,
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  titleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  icon: {
    fontSize: 16,
  },
  title: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  toggleLabel: {
    fontSize: 12,
    color: theme.colors.textDim,
  },
  content: {
    padding: 12,
    gap: 10,
  },
  box: {
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.sm,
    padding: 10,
    gap: 8,
  },
  rowBetween: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  boxTitle: {
    fontSize: 11,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  leaseStatus: {
    fontSize: 11,
    fontWeight: '700',
  },
  leaseActive: {
    color: theme.colors.success,
  },
  leaseExpired: {
    color: theme.colors.warning,
  },
  leaseBtnRow: {
    flexDirection: 'row',
    gap: 6,
  },
  acquireBtn: {
    minHeight: 44,
    minWidth: 44,
    paddingHorizontal: 12,
    borderRadius: 4,
    backgroundColor: theme.colors.primary,
    justifyContent: 'center',
    alignItems: 'center',
  },
  acquireBtnText: {
    fontSize: 11,
    fontWeight: '700',
    color: '#090d16',
  },
  releaseBtn: {
    minHeight: 44,
    minWidth: 44,
    paddingHorizontal: 12,
    borderRadius: 4,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  releaseBtnText: {
    fontSize: 11,
    fontWeight: '600',
    color: theme.colors.textMuted,
  },
  mazeStatus: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  solvedBadge: {
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: 4,
    backgroundColor: theme.colors.successBg,
    borderWidth: 1,
    borderColor: theme.colors.success,
  },
  solvedBadgeText: {
    fontSize: 10,
    fontWeight: '800',
    color: theme.colors.success,
  },
  algoSelector: {
    gap: 6,
  },
  inputLabel: {
    fontSize: 11,
    color: theme.colors.textMuted,
  },
  algoButtons: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 4,
  },
  algoBtn: {
    minHeight: 44,
    minWidth: 44,
    paddingVertical: 6,
    paddingHorizontal: 8,
    borderRadius: 4,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  algoBtnActive: {
    backgroundColor: theme.colors.primary,
    borderColor: theme.colors.primary,
  },
  algoBtnText: {
    fontSize: 11,
    fontWeight: '600',
    color: theme.colors.textMuted,
  },
  algoBtnTextActive: {
    color: '#090d16',
  },
  mazeActionsRow: {
    flexDirection: 'row',
    gap: 8,
  },
  mazeToggleBtn: {
    flex: 1,
    minHeight: 44,
    borderRadius: theme.radius.sm,
    justifyContent: 'center',
    alignItems: 'center',
    paddingHorizontal: 10,
  },
  mazeToggleInactive: {
    backgroundColor: theme.colors.warning,
  },
  mazeToggleActive: {
    backgroundColor: theme.colors.danger,
  },
  mazeToggleText: {
    fontSize: 12,
    fontWeight: '700',
    color: '#090d16',
  },
  mazeSolveBtn: {
    minHeight: 44,
    paddingHorizontal: 14,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.success,
    justifyContent: 'center',
    alignItems: 'center',
  },
  mazeSolveText: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.success,
  },
  heatmapToggleBtn: {
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
    paddingHorizontal: 12,
  },
  heatmapToggleBtnActive: {
    backgroundColor: theme.colors.primarySubtle,
    borderColor: theme.colors.primary,
  },
  heatmapToggleText: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  heatmapToggleTextActive: {
    color: theme.colors.primary,
  },
  telemetryGrid: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 8,
  },
  diagCard: {
    flex: 1,
    minWidth: 100,
    padding: 8,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
  },
  diagLabel: {
    fontSize: 9,
    color: theme.colors.textDim,
  },
  diagValue: {
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.textMain,
    fontFamily: theme.typography.fontFamilyMono,
    marginTop: 2,
  },
  colorSuccess: {
    color: theme.colors.success,
  },
  colorDanger: {
    color: theme.colors.danger,
  },
  colorWarning: {
    color: theme.colors.warning,
  },
});

export default AdvancedDrawer;
