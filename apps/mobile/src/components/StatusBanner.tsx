import React, { useState } from 'react';
import { View, Text, TouchableOpacity, StyleSheet } from 'react-native';
import { theme } from '../theme';
import type { FriendlyStatus, ScanProgress } from '../logic/types';

export interface StatusBannerProps {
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
    label?: string;
    inside?: boolean;
  };
  selectedCell: { row: number; col: number } | null;
  autonomyError: string;
  onRecoverClick: () => void;
}

export const StatusBanner: React.FC<StatusBannerProps> = ({
  status,
  autonomy,
  robotCell,
  selectedCell,
  autonomyError,
  onRecoverClick,
}) => {
  const [showDetails, setShowDetails] = useState(false);

  const severityStyles = {
    danger: {
      bg: theme.colors.dangerBg,
      border: theme.colors.dangerBorder,
      color: theme.colors.danger,
      icon: '🛑',
    },
    warning: {
      bg: theme.colors.warningBg,
      border: theme.colors.warningBorder,
      color: theme.colors.warning,
      icon: '⚠️',
    },
    success: {
      bg: theme.colors.successBg,
      border: theme.colors.successBorder,
      color: theme.colors.success,
      icon: '✅',
    },
    info: {
      bg: theme.colors.primarySubtle,
      border: theme.colors.primaryBorder,
      color: theme.colors.primary,
      icon: 'ℹ️',
    },
  }[status.severity] || {
    bg: theme.colors.primarySubtle,
    border: theme.colors.primaryBorder,
    color: theme.colors.primary,
    icon: 'ℹ️',
  };

  return (
    <View
      testID="status-banner"
      accessibilityRole="alert"
      accessibilityLiveRegion="polite"
      style={[
        styles.container,
        {
          backgroundColor: severityStyles.bg,
          borderColor: severityStyles.border,
        },
      ]}
    >
      <View style={styles.headerRow}>
        <View style={styles.titleGroup}>
          <Text style={styles.icon}>{severityStyles.icon}</Text>
          <View style={styles.textContainer}>
            <Text
              testID="status-banner-title"
              style={[styles.title, { color: severityStyles.color }]}
            >
              {status.headline}
            </Text>
            <Text testID="status-banner-msg" style={styles.description}>
              {status.description}
            </Text>
            <Text testID="status-banner-next" style={styles.nextStep}>
              Next step: <Text style={styles.bold}>{status.nextAction}</Text>
            </Text>
          </View>
        </View>

        <View style={styles.actionButtons}>
          {status.requiresRecover && (
            <TouchableOpacity
              testID="btn-recover"
              accessibilityLabel="Recover"
              onPress={onRecoverClick}
              style={styles.recoverBtn}
            >
              <Text style={styles.recoverBtnText}>🔄 Recover</Text>
            </TouchableOpacity>
          )}

          <TouchableOpacity
            testID="status-details-toggle"
            accessibilityLabel="Toggle details"
            onPress={() => setShowDetails(!showDetails)}
            style={styles.detailsToggleBtn}
          >
            <Text style={styles.detailsToggleText}>
              {showDetails ? 'Details (Less)' : 'Details (More)'}
            </Text>
          </TouchableOpacity>
        </View>
      </View>

      {Boolean(autonomyError) && (
        <View style={styles.errorBox}>
          <Text testID="autonomy-error" style={styles.errorText}>
            {autonomyError}
          </Text>
        </View>
      )}

      <View
        testID="status-details-content"
        style={[styles.detailsContent, !showDetails && { height: 0, opacity: 0, overflow: 'hidden', padding: 0 }]}
      >
        <Text
          testID="autonomy-status"
          style={[
            styles.detailMono,
            {
              color:
                autonomy.stage === 'FAULT'
                  ? theme.colors.danger
                  : ['ESCAPED', 'ARRIVED', 'COMPLETED', 'SOLVED', 'SCAN_COMPLETE'].includes(autonomy.stage)
                  ? theme.colors.success
                  : theme.colors.warning,
              fontWeight: '700',
            },
          ]}
        >
          MODE: {autonomy.mode} · STAGE: {autonomy.stage}
        </Text>

        <Text testID="robot-cell" style={[styles.detailMono, { color: theme.colors.success }]}>
          A: ({robotCell.row},{robotCell.col}) {robotCell.label ?? ''}
          {robotCell.inside === false ? ' (outside)' : ''}
        </Text>

        <Text testID="selected-cell" style={[styles.detailMono, { color: theme.colors.accent }]}>
          B: {selectedCell ? `(${selectedCell.row},${selectedCell.col})` : 'click a cell'}
        </Text>

        {autonomy.stage === 'FAULT' && Boolean(autonomy.faultReason) && (
          <Text
            testID="autonomy-fault"
            style={[styles.detailMono, { color: theme.colors.danger, fontWeight: '700' }]}
          >
            FAULT: {autonomy.faultReason} — re-arm to continue
          </Text>
        )}
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    borderWidth: 1.5,
    borderRadius: theme.radius.md,
    padding: 12,
    marginVertical: 6,
    gap: 8,
  },
  headerRow: {
    flexDirection: 'column',
    gap: 10,
  },
  titleGroup: {
    flexDirection: 'row',
    alignItems: 'flex-start',
    gap: 10,
  },
  icon: {
    fontSize: 24,
    marginTop: 2,
  },
  textContainer: {
    flex: 1,
    gap: 2,
  },
  title: {
    fontSize: 16,
    fontWeight: '800',
    letterSpacing: 0.2,
  },
  description: {
    fontSize: 13,
    fontWeight: '500',
    color: theme.colors.textMain,
    lineHeight: 18,
  },
  nextStep: {
    fontSize: 12,
    color: theme.colors.textMuted,
    marginTop: 2,
  },
  bold: {
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  actionButtons: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
    marginTop: 4,
  },
  recoverBtn: {
    minHeight: 44,
    paddingHorizontal: 16,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.danger,
    justifyContent: 'center',
    alignItems: 'center',
  },
  recoverBtnText: {
    color: '#ffffff',
    fontSize: 14,
    fontWeight: '800',
  },
  detailsToggleBtn: {
    minHeight: 44,
    paddingHorizontal: 12,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  detailsToggleText: {
    color: theme.colors.textMuted,
    fontSize: 12,
    fontWeight: '600',
  },
  errorBox: {
    padding: 8,
    borderRadius: theme.radius.sm,
    backgroundColor: 'rgba(239, 68, 68, 0.25)',
    borderWidth: 1,
    borderColor: theme.colors.danger,
  },
  errorText: {
    color: '#fecaca',
    fontSize: 12,
    fontWeight: '600',
  },
  detailsContent: {
    padding: 8,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.sm,
    gap: 4,
  },
  detailsHidden: {
    display: 'none',
  },
  detailMono: {
    fontSize: 11,
    fontFamily: theme.typography.fontFamilyMono,
  },
});

export default StatusBanner;
