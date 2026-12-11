import React, { useEffect, useRef, useState } from 'react';
import { AppState, Pressable, StyleSheet, Text, View } from 'react-native';
import { theme } from '../theme';
import { HornHold } from '../logic/horn';

export interface HornButtonProps {
  /** POST /api/horn {on}: true at press and every 150 ms while held, false at release. */
  onHorn: (on: boolean) => void;
  disabled?: boolean;
}

/** Car horn: sounds while the button is held, stops when the finger lifts. */
export const HornButton: React.FC<HornButtonProps> = ({ onHorn, disabled = false }) => {
  const [held, setHeld] = useState(false);
  const onHornRef = useRef(onHorn);
  onHornRef.current = onHorn;
  const hornRef = useRef<HornHold | null>(null);
  if (hornRef.current === null) {
    hornRef.current = new HornHold({ send: (on) => onHornRef.current(on) });
  }

  const press = () => {
    if (disabled) return;
    hornRef.current?.press();
    setHeld(true);
  };
  const release = () => {
    hornRef.current?.release();
    setHeld(false);
  };

  // The app going to the background, going offline, or unmounting always stops the horn.
  useEffect(() => {
    const sub = AppState.addEventListener('change', (next) => {
      if (next !== 'active') release();
    });
    return () => sub.remove();
  }, []); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => { if (disabled) release(); }, [disabled]); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => () => hornRef.current?.release(), []);

  return (
    <Pressable
      testID="horn-button"
      accessibilityRole="button"
      accessibilityLabel="Horn, hold to sound"
      accessibilityState={{ disabled, selected: held }}
      disabled={disabled}
      onPressIn={press}
      onPressOut={release}
      delayLongPress={60000}
      style={[styles.btn, held && styles.btnHeld, disabled && styles.btnDisabled]}
    >
      <Text style={[styles.icon, held && styles.textHeld]}>📯</Text>
      <View>
        <Text style={[styles.label, held && styles.textHeld, disabled && styles.textDisabled]}>
          {held ? 'HONKING…' : 'HORN'}
        </Text>
        <Text style={[styles.hint, held && styles.textHeld, disabled && styles.textDisabled]}>Hold to sound</Text>
      </View>
    </Pressable>
  );
};

const styles = StyleSheet.create({
  btn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 12,
    minHeight: 64,
    marginTop: 12,
    paddingHorizontal: 16,
    borderRadius: theme.radius.md,
    borderWidth: 1.5,
    borderColor: theme.colors.warningBorder,
    backgroundColor: theme.colors.warningBg,
  },
  btnHeld: { backgroundColor: theme.colors.warning, transform: [{ scale: 0.98 }] },
  btnDisabled: { borderColor: theme.colors.borderSubtle, backgroundColor: theme.colors.bgSurface },
  icon: { fontSize: 24 },
  label: { color: theme.colors.warning, fontSize: 16, fontWeight: '800' },
  hint: { color: theme.colors.warning, fontSize: 12, fontWeight: '600', opacity: 0.8 },
  textHeld: { color: theme.colors.bgBase },
  textDisabled: { color: theme.colors.textDim },
});
