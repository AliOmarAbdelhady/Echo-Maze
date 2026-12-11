import React from 'react';
import { View, Text, TouchableOpacity, StyleSheet } from 'react-native';
import { theme } from '../theme';
import type { ScanProgress } from '../logic/types';

export interface ModeCardsProps {
  currentMode: string;
  stage?: string;
  isReady: boolean;
  selectedCell: { row: number; col: number } | null;
  goalCell?: { row: number; col: number } | null;
  scan?: ScanProgress | null;
  onEscape: () => void;
  onManual: () => void;
  onAutonomousGo: () => void;
  onScanStart?: () => void;
  onScanStop?: () => void;
  pendingMode?: string | null;
  modeSwitchNotice?: string;
}

export const ModeCards: React.FC<ModeCardsProps> = ({
  currentMode,
  stage = 'IDLE',
  isReady,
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
  const isEscapeActive = currentMode === 'ESCAPE' && ['ESCAPING', 'CONFIRMING_EXIT'].includes(stage);
  const escaped = currentMode === 'ESCAPE' && stage === 'ESCAPED';
  const isManualActive = currentMode === 'MANUAL';
  const isAutoActive = currentMode === 'A_TO_B' && ['PLANNING', 'TRACKING_PATH', 'NAVIGATING'].includes(stage);

  const isScanning = stage === 'SCANNING';
  const isStopping = stage === 'SCAN_STOPPING';
  const isPaused = stage === 'SCAN_PAUSED';
  const isScanActive = currentMode === 'SCAN' || ['SCANNING', 'SCAN_STOPPING', 'SCAN_PAUSED', 'SCAN_COMPLETE', 'SCAN_INCOMPLETE'].includes(stage);

  return (
    <View style={styles.container}>
      {(pendingMode || modeSwitchNotice) && (
        <View testID="mode-switch-status" accessibilityLiveRegion="polite" style={styles.switchStatus}>
          <Text style={styles.switchStatusText}>
            {pendingMode
              ? `${isScanning || isStopping ? 'Stopping scan, then starting' : 'Starting'} ${pendingMode === 'A_TO_B' ? 'Go to cell' : pendingMode.toLowerCase()}...`
              : modeSwitchNotice}
          </Text>
        </View>
      )}
      {/* Card 1: Escape the maze */}
      <View
        testID="card-escape"
        style={[
          styles.card,
          isEscapeActive && styles.cardActiveEscape,
        ]}
      >
        <View style={styles.cardHeader}>
          <View style={styles.titleRow}>
            <Text style={styles.icon}>🧭</Text>
            <Text style={styles.cardTitle}>Escape the maze</Text>
          </View>
          {isEscapeActive && (
            <View style={styles.activeBadgeWarning}>
              <Text style={styles.activeBadgeTextWarning}>ACTIVE</Text>
            </View>
          )}
        </View>

        <Text style={styles.cardDesc}>
          Searches the perimeter with side sonars, detects the exit opening, and drives out.
        </Text>

        <TouchableOpacity
          testID="btn-escape"
          accessibilityLabel="ESCAPE"
          accessibilityState={{ disabled: escaped || isEscapeActive || Boolean(pendingMode) }}
          disabled={escaped || isEscapeActive || Boolean(pendingMode)}
          onPress={onEscape}
          style={[
            styles.actionBtn,
            { backgroundColor: escaped ? theme.colors.successBg : isEscapeActive ? '#d97706' : theme.colors.warning },
          ]}
        >
          <Text style={escaped ? styles.actionBtnTextSuccess : styles.actionBtnTextDark}>
            {escaped ? 'ESCAPED' : isEscapeActive ? 'ESCAPE RUNNING' : 'ESCAPE'}
          </Text>
        </TouchableOpacity>
      </View>

      {/* Card 2: Scan the maze */}
      <View
        testID="card-scan"
        style={[
          styles.card,
          isScanActive && styles.cardActivePrimary,
        ]}
      >
        <View style={styles.cardHeader}>
          <View style={styles.titleRow}>
            <Text style={styles.icon}>📡</Text>
            <Text style={styles.cardTitle}>Scan the maze</Text>
          </View>
          {isScanActive && (
            <View style={styles.activeBadgePrimary}>
              <Text style={styles.activeBadgeTextPrimary}>
                {isStopping ? 'STOPPING' : isPaused ? 'PAUSED' : isScanning ? 'SCANNING' : 'ACTIVE'}
              </Text>
            </View>
          )}
        </View>

        <Text style={styles.cardDesc}>
          Maps the maze and records the exit without leaving.
        </Text>

        <View testID="scan-progress" style={styles.scanProgress}>
          <Text style={styles.scanProgressText}>
            Coverage: {scan?.coverage_pct ?? 0}% · Frontiers: {scan?.frontier_count ?? 0}
            {scan?.wall_edges !== undefined && scan.wall_edges > 0 ? ` · ${scan.wall_edges} walls` : ''}
          </Text>
        </View>

        <View style={styles.scanButtonsRow}>
          <TouchableOpacity
            testID="btn-scan"
            accessibilityLabel={isPaused ? 'Resume scan' : isStopping ? 'Stopping…' : 'Start scan'}
            accessibilityState={{ disabled: !isReady || isScanning || isStopping || Boolean(pendingMode) }}
            disabled={!isReady || isScanning || isStopping || Boolean(pendingMode)}
            onPress={onScanStart}
            style={[
              styles.actionBtn,
              styles.scanStartBtn,
              {
                backgroundColor: isPaused
                  ? theme.colors.primary
                  : isScanning || isStopping
                  ? theme.colors.borderSubtle
                  : theme.colors.primary,
              },
            ]}
          >
            <Text
              style={[
                styles.actionBtnTextDark,
                (isScanning || isStopping) && { color: theme.colors.textDim },
              ]}
            >
              {isStopping ? 'Stopping…' : isPaused ? 'Resume scan' : 'Start scan'}
            </Text>
          </TouchableOpacity>

          <TouchableOpacity
            testID="btn-stop-scan"
            accessibilityLabel="Stop scanning"
            accessibilityState={{ disabled: !isScanning || Boolean(pendingMode) }}
            disabled={!isScanning || Boolean(pendingMode)}
            onPress={onScanStop}
            style={[
              styles.actionBtn,
              styles.scanStopBtn,
              {
                backgroundColor: isScanning ? 'rgba(239, 68, 68, 0.15)' : theme.colors.bgSurface,
                borderColor: isScanning ? theme.colors.danger : theme.colors.borderSubtle,
              },
            ]}
          >
            <Text
              style={[
                styles.scanStopText,
                { color: isScanning ? theme.colors.danger : theme.colors.textDim },
              ]}
            >
              Stop scanning
            </Text>
          </TouchableOpacity>
        </View>
      </View>

      {/* Card 3: Drive with arrow keys / D-pad */}
      <View
        testID="card-manual"
        style={[
          styles.card,
          isManualActive && styles.cardActivePrimary,
        ]}
      >
        <View style={styles.cardHeader}>
          <View style={styles.titleRow}>
            <Text style={styles.icon}>🕹️</Text>
            <Text style={styles.cardTitle}>Drive manually</Text>
          </View>
          {isManualActive && (
            <View style={styles.activeBadgePrimary}>
              <Text style={styles.activeBadgeTextPrimary}>ACTIVE</Text>
            </View>
          )}
        </View>

        <Text style={styles.cardDesc}>
          Direct control: use on-screen D-pad buttons below to steer and move.
        </Text>

        <TouchableOpacity
          testID="btn-manual"
          accessibilityLabel="MANUAL"
          accessibilityState={{ disabled: Boolean(pendingMode) }}
          disabled={Boolean(pendingMode)}
          onPress={onManual}
          style={[
            styles.actionBtn,
            styles.manualBtn,
            isManualActive && styles.manualBtnActive,
          ]}
        >
          <Text style={styles.actionBtnTextLight}>MANUAL</Text>
        </TouchableOpacity>
      </View>

      {/* Card 4: Go to a cell (click the map) */}
      <View
        testID="card-autonomous"
        style={[
          styles.card,
          isAutoActive && styles.cardActivePrimary,
        ]}
      >
        <View style={styles.cardHeader}>
          <View style={styles.titleRow}>
            <Text style={styles.icon}>🎯</Text>
            <Text style={styles.cardTitle}>Go to a cell (A→B)</Text>
          </View>
          {selectedCell && (
            <View style={styles.targetBadge}>
              <Text style={styles.targetBadgeText}>
                B: ({selectedCell.row},{selectedCell.col})
              </Text>
            </View>
          )}
        </View>

        <Text style={styles.cardDesc}>
          {selectedCell
            ? `Target cell (${selectedCell.row}, ${selectedCell.col}) selected. Tap button to drive.`
            : 'Tap any cell on the 2D map to set destination B.'}
        </Text>

        <TouchableOpacity
          testID="btn-autonomous"
          accessibilityLabel="AUTONOMOUS"
          accessibilityHint={selectedCell ? 'Starts navigation to the selected cell' : 'Choose a cell on the map, then press again'}
          accessibilityState={{ disabled: Boolean(pendingMode) }}
          disabled={Boolean(pendingMode)}
          onPress={onAutonomousGo}
          style={[
            styles.actionBtn,
            {
              backgroundColor: selectedCell
                ? theme.colors.primary
                : theme.colors.borderSubtle,
            },
          ]}
        >
          <Text
            style={[
              styles.actionBtnTextDark,
              !selectedCell && { color: theme.colors.textDim },
            ]}
          >
            {selectedCell
              ? `Go to (${selectedCell.row}, ${selectedCell.col})`
              : 'AUTONOMOUS A→B'}
          </Text>
        </TouchableOpacity>
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    gap: 10,
    marginVertical: 6,
  },
  switchStatus: {
    padding: 12,
    borderRadius: theme.radius.md,
    backgroundColor: theme.colors.primarySubtle,
    borderWidth: 1,
    borderColor: theme.colors.primaryBorder,
  },
  switchStatusText: {
    color: theme.colors.textMain,
    fontWeight: '700',
    textAlign: 'center',
  },
  card: {
    padding: 14,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1.5,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.md,
    gap: 10,
  },
  cardActiveEscape: {
    borderColor: theme.colors.warning,
    backgroundColor: 'rgba(245, 158, 11, 0.08)',
  },
  cardActivePrimary: {
    borderColor: theme.colors.primary,
    backgroundColor: 'rgba(14, 165, 233, 0.08)',
  },
  cardHeader: {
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
    fontSize: 18,
  },
  cardTitle: {
    fontSize: 15,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  cardDesc: {
    fontSize: 12,
    color: theme.colors.textMuted,
    lineHeight: 16,
  },
  scanProgress: {
    flexDirection: 'row',
    alignItems: 'center',
    flexWrap: 'wrap',
    marginTop: 2,
  },
  scanProgressText: {
    fontSize: 12,
    fontWeight: '600',
    color: theme.colors.textMuted,
  },
  scanButtonsRow: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    alignItems: 'center',
    gap: 8,
  },
  scanStartBtn: {
    flex: 1,
    minWidth: 130,
  },
  scanStopBtn: {
    minWidth: 120,
    paddingHorizontal: 14,
    borderWidth: 1,
  },
  scanStopText: {
    fontSize: 13,
    fontWeight: '700',
  },
  actionBtn: {
    minHeight: 44,
    borderRadius: theme.radius.sm,
    justifyContent: 'center',
    alignItems: 'center',
    paddingHorizontal: 16,
  },
  actionBtnTextDark: {
    fontSize: 13,
    fontWeight: '700',
    color: '#090d16',
  },
  actionBtnTextLight: {
    fontSize: 13,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  actionBtnTextSuccess: {
    fontSize: 13,
    fontWeight: '700',
    color: theme.colors.success,
  },
  manualBtn: {
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
  },
  manualBtnActive: {
    backgroundColor: theme.colors.borderSubtle,
  },
  activeBadgeWarning: {
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: 4,
    backgroundColor: theme.colors.warningBg,
    borderWidth: 1,
    borderColor: theme.colors.warning,
  },
  activeBadgeTextWarning: {
    fontSize: 10,
    fontWeight: '800',
    color: theme.colors.warning,
  },
  activeBadgePrimary: {
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: 4,
    backgroundColor: theme.colors.primarySubtle,
    borderWidth: 1,
    borderColor: theme.colors.primary,
  },
  activeBadgeTextPrimary: {
    fontSize: 10,
    fontWeight: '800',
    color: theme.colors.primary,
  },
  targetBadge: {
    paddingHorizontal: 8,
    paddingVertical: 2,
    borderRadius: 4,
    backgroundColor: 'rgba(244, 63, 94, 0.15)',
    borderWidth: 1,
    borderColor: 'rgba(244, 63, 94, 0.4)',
  },
  targetBadgeText: {
    fontSize: 11,
    fontWeight: '700',
    color: '#f43f5e',
  },
});

export default ModeCards;
