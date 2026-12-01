import React, { useState } from 'react';
import { View, Text, TouchableOpacity, Pressable, StyleSheet } from 'react-native';
import { theme } from '../theme';
import { checkManualBlock } from '../logic/teleop';
import { Dpad } from './Dpad';
import { useTiltDrive, type TiltTeleop } from '../logic/useTiltDrive';

interface Props {
  teleop: TiltTeleop;
  frontRangeMm: number;
  disabled?: boolean;
  onDrive: (vx: number, wz: number) => void;
  speed: number;
  onSpeedChange?: (speed: number) => void;
  keysActive?: boolean;
}
export function TiltController({ teleop, frontRangeMm, disabled = false, onDrive, speed, onSpeedChange, keysActive }: Props) {
  const [mode, setMode] = useState<'dpad' | 'tilt'>('dpad');
  const [deadmanHeld, setDeadmanHeld] = useState(false);
  const drive = useTiltDrive({ teleop, deadmanHeld, enabled: mode === 'tilt' && !disabled });
  const toggleMode = (next: 'dpad' | 'tilt') => {
    if (next === mode || (next === 'tilt' && (!drive.sensorAvailable || disabled))) return;
    setDeadmanHeld(false);
    drive.stopNow();
    setMode(next);
  };
  const send = (vx: number, wz: number) => {
    const { blocked } = checkManualBlock(vx, frontRangeMm);
    void teleop.sendDrive(blocked ? 0 : vx, wz);
  };
  return <View style={styles.container}>
    <Text style={styles.title}>MANUAL DRIVE</Text>
    <View style={styles.switchRow}>
      <TouchableOpacity testID="tilt-mode-toggle" accessibilityRole="button" accessibilityState={{ disabled: !drive.sensorAvailable || (disabled && mode === 'dpad') }} disabled={!drive.sensorAvailable || (disabled && mode === 'dpad')} onPress={() => toggleMode(mode === 'dpad' ? 'tilt' : 'dpad')} style={[styles.modeButton, mode === 'dpad' && styles.modeButtonActive, (!drive.sensorAvailable || disabled) && styles.modeButtonDisabled]}>
        <Text style={styles.modeText}>{!drive.sensorAvailable ? 'Tilt needs the new APK' : mode === 'dpad' ? 'D-pad ⇄ Tilt' : 'Tilt ⇄ D-pad'}</Text>
      </TouchableOpacity>
    </View>
    {mode === 'dpad' ? <Dpad onDrive={onDrive} speed={speed} onSpeedChange={onSpeedChange} keysActive={keysActive} /> : mode === 'tilt' && !disabled ? <View style={styles.tiltBody}>
      {drive.panic && <View testID="tilt-panic-banner" style={styles.panicBanner}><Text style={styles.panicText}>Shake stop — release and press again</Text></View>}
      <View style={styles.hud} testID="tilt-angle-hud">
        <Text style={styles.hudText}>Pitch {drive.pitchDeg.toFixed(1)}° · Roll {drive.rollDeg.toFixed(1)}°</Text>
        <Text style={styles.hudText}>vx {drive.vx.toFixed(2)} m/s · wz {drive.wz.toFixed(2)} rad/s</Text>
      </View>
      <View testID="tilt-artificial-horizon" style={styles.horizon}>
        <View style={[styles.horizonDot, { left: `${Math.max(0, Math.min(100, 50 + drive.rollDeg))}%`, top: `${Math.max(0, Math.min(100, 50 - drive.pitchDeg))}%` }]} />
      </View>
      <Pressable testID="tilt-deadman-touchzone" accessibilityRole="button" accessibilityLabel="Hold to drive" onPressIn={() => { if (!drive.panic) setDeadmanHeld(true); }} onPressOut={() => setDeadmanHeld(false)} onResponderTerminate={() => setDeadmanHeld(false)} style={[styles.deadman, deadmanHeld && styles.deadmanHeld, drive.panic && styles.deadmanPanic]}>
        <Text style={styles.deadmanTitle}>Hold to drive</Text>
        <Text style={styles.deadmanHint}>{deadmanHeld ? 'Release to stop' : 'Press and hold, then tilt'}</Text>
      </Pressable>
      <View style={styles.actions}>
        <TouchableOpacity testID="tilt-zero-btn" accessibilityRole="button" accessibilityLabel="Zero tilt calibration" onPress={drive.zeroHere} style={styles.actionButton}><Text style={styles.actionText}>Zero here</Text></TouchableOpacity>
        <TouchableOpacity testID="tilt-reset-zero-btn" accessibilityRole="button" accessibilityLabel="Reset tilt calibration to flat" onPress={drive.resetZero} style={styles.actionButton}><Text style={styles.actionText}>Flat zero</Text></TouchableOpacity>
      </View>
    </View> : <Text style={styles.hint}>{disabled ? 'Manual drive is unavailable while autonomy is active.' : 'Use the D-pad to drive.'}</Text>}
  </View>;
}

const styles = StyleSheet.create({
  container:{backgroundColor:theme.colors.bgCard,borderColor:theme.colors.border,borderWidth:1,borderRadius:theme.radius.lg,padding:16,marginVertical:12},
  title:{color:theme.colors.textMain,fontSize:theme.typography.sizes.lg,fontWeight:'800',marginBottom:10},
  switchRow:{flexDirection:'row',justifyContent:'flex-end'},modeButton:{minHeight:44,paddingHorizontal:14,justifyContent:'center',borderRadius:theme.radius.md,borderWidth:1,borderColor:theme.colors.borderActive,backgroundColor:theme.colors.bgSurface},modeButtonActive:{backgroundColor:theme.colors.primarySubtle},modeButtonDisabled:{opacity:.6},modeText:{color:theme.colors.textMain,fontWeight:'700'},
  tiltBody:{marginTop:12},hud:{backgroundColor:theme.colors.bgSurface,borderRadius:theme.radius.md,padding:10},hudText:{color:theme.colors.textMuted,fontSize:theme.typography.sizes.sm,textAlign:'center',marginVertical:2},
  horizon:{height:112,marginVertical:12,borderRadius:theme.radius.xl,borderColor:theme.colors.borderSubtle,borderWidth:1,backgroundColor:theme.colors.bgBase,overflow:'hidden'},horizonDot:{position:'absolute',width:12,height:12,marginLeft:-6,marginTop:-6,borderRadius:6,backgroundColor:theme.colors.primary,borderColor:theme.colors.textMain,borderWidth:2},
  deadman:{minHeight:92,borderRadius:theme.radius.lg,borderWidth:2,borderColor:theme.colors.primary,backgroundColor:theme.colors.primarySubtle,alignItems:'center',justifyContent:'center'},deadmanHeld:{backgroundColor:theme.colors.primary,borderColor:theme.colors.primaryHover},deadmanPanic:{borderColor:theme.colors.danger},deadmanTitle:{color:theme.colors.textMain,fontWeight:'900',fontSize:theme.typography.sizes.xl},deadmanHint:{color:theme.colors.textMuted,marginTop:5},
  actions:{flexDirection:'row',gap:10,marginTop:12},actionButton:{flex:1,minHeight:44,borderRadius:theme.radius.md,backgroundColor:theme.colors.bgSurface,borderColor:theme.colors.border,borderWidth:1,alignItems:'center',justifyContent:'center'},actionText:{color:theme.colors.textMain,fontWeight:'700'},panicBanner:{backgroundColor:theme.colors.danger,borderRadius:theme.radius.md,padding:10,marginBottom:10},panicText:{color:theme.colors.textMain,fontWeight:'800',textAlign:'center'},hint:{color:theme.colors.textMuted,marginTop:10}
});
