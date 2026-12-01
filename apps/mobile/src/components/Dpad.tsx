import React, { useRef, useEffect } from 'react';
import { View, Text, TouchableOpacity, StyleSheet } from 'react-native';
import { theme } from '../theme';

export interface DpadProps {
  onDrive: (vx: number, wz: number) => void;
  speed: number;
  onSpeedChange?: (spd: number) => void;
  keysActive?: boolean;
  onFocusPage?: () => void;
}

export const Dpad: React.FC<DpadProps> = ({
  onDrive,
  speed,
  onSpeedChange,
  keysActive = false,
  onFocusPage,
}) => {
  const timerRef = useRef<any>(null);
  const activeDirRef = useRef<{ vx: number; wz: number } | null>(null);
  const turnGain = 3;

  const startHold = (vx: number, wz: number) => {
    stopHold(false);
    activeDirRef.current = { vx, wz };
    onDrive(vx, wz);
    timerRef.current = setInterval(() => {
      if (activeDirRef.current) {
        onDrive(activeDirRef.current.vx, activeDirRef.current.wz);
      }
    }, 100);
  };

  const stopHold = (sendZero: boolean = true) => {
    if (timerRef.current !== null) {
      clearInterval(timerRef.current);
      timerRef.current = null;
    }
    if (activeDirRef.current !== null) {
      activeDirRef.current = null;
      if (sendZero) {
        onDrive(0, 0);
      }
    }
  };

  useEffect(() => {
    return () => {
      if (timerRef.current !== null) {
        clearInterval(timerRef.current);
      }
    };
  }, []);

  return (
    <View testID="dpad-container" style={styles.container}>
      <View style={styles.header}>
        <Text style={styles.title}>🕹️ TELEOPERATION D-PAD</Text>
        <View style={styles.speedRow}>
          {[0.25, 0.5, 1.0].map((spd) => (
            <TouchableOpacity
              key={spd}
              testID={`speed-${spd}`}
              accessibilityRole="button"
              accessibilityLabel={`Set teleop speed to ${spd}x`}
              onPress={() => onSpeedChange && onSpeedChange(spd)}
              style={[
                styles.speedBtn,
                speed === spd && styles.speedBtnActive,
              ]}
            >
              <Text
                style={[
                  styles.speedText,
                  speed === spd && styles.speedTextActive,
                ]}
              >
                {spd}x
              </Text>
            </TouchableOpacity>
          ))}
        </View>
      </View>

      {/* 3x3 Grid of Buttons */}
      <View style={styles.gridContainer}>
        {/* Row 1 */}
        <View style={styles.gridRow}>
          <View style={styles.btnPlaceholder} />
          <TouchableOpacity
            testID="dpad-up"
            accessibilityLabel="Up"
            onPressIn={() => startHold(speed, 0)}
            onPressOut={() => stopHold(true)}
            onPress={() => onDrive(speed, 0)}
            style={styles.dpadBtn}
          >
            <Text style={styles.dpadArrow}>▲</Text>
          </TouchableOpacity>
          <View style={styles.btnPlaceholder} />
        </View>

        {/* Row 2 */}
        <View style={styles.gridRow}>
          <TouchableOpacity
            testID="dpad-left"
            accessibilityLabel="Left"
            onPressIn={() => startHold(0, speed * turnGain)}
            onPressOut={() => stopHold(true)}
            onPress={() => onDrive(0, speed * turnGain)}
            style={styles.dpadBtn}
          >
            <Text style={styles.dpadArrow}>◀</Text>
          </TouchableOpacity>
          <TouchableOpacity
            testID="dpad-stop"
            accessibilityLabel="Stop"
            onPress={() => {
              stopHold(false);
              onDrive(0, 0);
            }}
            style={[styles.dpadBtn, styles.stopBtn]}
          >
            <Text style={styles.stopText}>STOP</Text>
          </TouchableOpacity>
          <TouchableOpacity
            testID="dpad-right"
            accessibilityLabel="Right"
            onPressIn={() => startHold(0, -speed * turnGain)}
            onPressOut={() => stopHold(true)}
            onPress={() => onDrive(0, -speed * turnGain)}
            style={styles.dpadBtn}
          >
            <Text style={styles.dpadArrow}>▶</Text>
          </TouchableOpacity>
        </View>

        {/* Row 3 */}
        <View style={styles.gridRow}>
          <View style={styles.btnPlaceholder} />
          <TouchableOpacity
            testID="dpad-down"
            accessibilityLabel="Down"
            onPressIn={() => startHold(-speed, 0)}
            onPressOut={() => stopHold(true)}
            onPress={() => onDrive(-speed, 0)}
            style={styles.dpadBtn}
          >
            <Text style={styles.dpadArrow}>▼</Text>
          </TouchableOpacity>
          <View style={styles.btnPlaceholder} />
        </View>
      </View>

      <TouchableOpacity
        testID="keys-hint"
        onPress={onFocusPage}
        style={[
          styles.hintBox,
          keysActive && styles.hintBoxActive,
        ]}
      >
        <Text
          style={[
            styles.hintText,
            keysActive && styles.hintTextActive,
          ]}
        >
          {keysActive ? 'DRIVING ACTIVE' : 'Hold arrows to drive · Stop on release'}
        </Text>
      </TouchableOpacity>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    padding: 14,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.md,
    alignItems: 'center',
    gap: 12,
  },
  header: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    justifyContent: 'space-between',
    alignItems: 'center',
    gap: 8,
    width: '100%',
  },
  title: {
    flexShrink: 1,
    fontSize: 12,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  speedRow: {
    flexDirection: 'row',
    gap: 4,
  },
  speedBtn: {
    minHeight: 44,
    minWidth: 44,
    paddingHorizontal: 8,
    borderRadius: 4,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  speedBtnActive: {
    backgroundColor: theme.colors.primary,
    borderColor: theme.colors.primary,
  },
  speedText: {
    fontSize: 11,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  speedTextActive: {
    color: '#090d16',
  },
  gridContainer: {
    alignItems: 'center',
    gap: 8,
  },
  gridRow: {
    flexDirection: 'row',
    gap: 8,
  },
  btnPlaceholder: {
    width: 56,
    height: 56,
  },
  dpadBtn: {
    width: 56,
    height: 56,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  dpadArrow: {
    fontSize: 20,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  stopBtn: {
    backgroundColor: 'rgba(239, 68, 68, 0.15)',
    borderWidth: 1.5,
    borderColor: theme.colors.danger,
  },
  stopText: {
    fontSize: 12,
    fontWeight: '800',
    color: theme.colors.danger,
  },
  hintBox: {
    width: '100%',
    minHeight: 36,
    paddingHorizontal: 12,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    justifyContent: 'center',
    alignItems: 'center',
  },
  hintBoxActive: {
    backgroundColor: theme.colors.successBg,
    borderColor: theme.colors.success,
  },
  hintText: {
    fontSize: 11,
    fontWeight: '600',
    color: theme.colors.textMuted,
  },
  hintTextActive: {
    color: theme.colors.success,
  },
});

export default Dpad;
