import React, { useState, useEffect, useCallback, useMemo, useRef } from "react";
import {
  StyleSheet,
  Text,
  View,
  TextInput,
  TouchableOpacity,
  ScrollView,
  Image,
} from 'react-native';
import { StatusBar } from 'expo-status-bar';
import {
  SafeAreaProvider,
  SafeAreaView,
  useSafeAreaInsets,
} from 'react-native-safe-area-context';
import { theme } from './src/theme';
import { useRobot, calculateBatterySoc } from './src/logic/useRobot';
import { api } from './src/logic/api';
import { checkManualBlock } from './src/logic/teleop';
import type { MazeAlgorithm, MazeConfig } from './src/logic/types';
import { StatusBanner } from './src/components/StatusBanner';
import { GuidedStepper } from './src/components/GuidedStepper';
import { ModeCards } from './src/components/ModeCards';
import { MazeMap } from './src/components/MazeMap';
import { Dpad } from './src/components/Dpad';
import { TiltController } from './src/components/TiltController';
import { HornButton } from './src/components/HornButton';
import { AdvancedDrawer } from './src/components/AdvancedDrawer';
import { AssistantPanel } from './src/features/assistant/AssistantPanel';

export { calculateBatterySoc };

function CockpitContent() {
  const insets = useSafeAreaInsets();
  const robot = useRobot();
  const {
    hostInput,
    setHostInput,
    saveHost,
    connected,
    gatewayBase,
    telemetry,
    autonomy,
    mazeDims: logicMazeDims,
    robotCell,
    visitedCells,
    selectedCell,
    setSelectedCell,
    mapData,
    fetchMap,
    applyAutonomy,
    hasPlacedRobot,
    setHasPlacedRobot,
    poseKnown,
    setPoseKnown,
    actionError,
    setActionError,
    autonomyError,
    pendingMode,
    modeSwitchNotice,
    manualBlockNotice,
    friendlyStatus,
    emergencyStop,
    mazeConfig,
    saveMaze,
    discovering,
    placeRobot,
    escape,
    manual,
    autonomousGo,
    scanStart,
    scanStop,
    driveHold,
    driveRelease,
    driveTap,
    sendTeleopDrive,
    getTeleopClientId,
  } = robot;

  // Maze algorithm & solver state
  const [mazeActive, setMazeActive] = useState(false);
  const [mazeAlgo, setMazeAlgo] = useState<MazeAlgorithm>('FLOOD_FILL');
  const [showHeatmap, setShowHeatmap] = useState(false);

  // Fallback defaults: Use 0.365 only as fallback until /api/map or maze state answers
  const [mazeSizeLoaded, setMazeSizeLoaded] = useState(false);

  useEffect(() => {
    if (
      ((mapData as any)?.rows && (mapData as any).rows > 0) ||
      (mapData?.data && mapData.data.length > 0) ||
      (autonomy as any)?.maze?.rows
    ) {
      setMazeSizeLoaded(true);
    }
  }, [mapData, autonomy]);

  const applyAutonomyRef = useRef(applyAutonomy);
  useEffect(() => {
    applyAutonomyRef.current = applyAutonomy;
  }, [applyAutonomy]);

  // When connected, fetch autonomy status & maze dimensions via api (bounded once per connection)
  useEffect(() => {
    if (!connected) return;
    let cancelled = false;
    api
      .fetchAutonomy(gatewayBase)
      .then((u) => {
        if (!cancelled && u) {
          applyAutonomyRef.current?.(u);
          if (u.maze?.rows) {
            setMazeSizeLoaded(true);
          }
        }
      })
      .catch(() => {});
    return () => {
      cancelled = true;
    };
  }, [connected, gatewayBase]);

  const effectiveMazeDims = useMemo(() => {
    const r = (autonomy as any)?.maze?.rows ?? logicMazeDims.rows ?? mapData?.height ?? 8;
    const c = (autonomy as any)?.maze?.cols ?? logicMazeDims.cols ?? mapData?.width ?? 8;
    const cellVal = (autonomy as any)?.maze?.cell_size_m ?? logicMazeDims.cell ?? mapData?.resolution ?? 0.35;
    return {
      rows: r,
      cols: c,
      cell: cellVal || 0.35,
    };
  }, [autonomy, mapData, logicMazeDims]);

  // Placement form state for GuidedStepper
  const [placeRow, setPlaceRow] = useState(0);
  const [placeCol, setPlaceCol] = useState(0);
  const [placeHeading, setPlaceHeading] = useState(0);
  const [placePicked, setPlacePicked] = useState(false);
  const [placeMsg, setPlaceMsg] = useState('');
  const [isPlacing, setIsPlacing] = useState(false);
  const [mazeMsg, setMazeMsg] = useState('');
  const [isSavingMaze, setIsSavingMaze] = useState(false);
  const scrollRef = useRef<React.ComponentRef<typeof ScrollView>>(null);
  // The car is placed when the owner set it here or the brain restored/tracks a trusted pose.
  const carPlaced = hasPlacedRobot || (connected && poseKnown);

  const handleEmergencyStop = useCallback(async () => {
    setActionError('');
    try {
      await api.postEstop(gatewayBase);
    } catch (err: any) {
      const detail =
        err?.detail === 'Network request failed' || err?.message === 'Network request failed'
          ? 'Cannot reach gateway'
          : err?.detail || err?.message || 'Cannot reach gateway';
      setActionError(`ESTOP FAILED TO TRANSMIT: ${detail}`);
    }
    // Also post immediate (0, 0) stop to /ws/teleop per safety contract
    api
      .postTeleopDrive(gatewayBase, {
        client_id: 'mobile-estop',
        seq: 0,
        vx: 0,
        wz: 0,
        ttl_ms: 300,
      })
      .catch(() => {});
  }, [gatewayBase, setActionError]);

  // Horn: HornButton calls this with true at press and every 150 ms while held, false at release.
  // Only the first failure of a press is shown, not one per repeat.
  const hornErrorShownRef = useRef(false);
  const handleHorn = useCallback(async (on: boolean) => {
    try {
      await api.postHorn(gatewayBase, on);
      hornErrorShownRef.current = false;
    } catch (err: any) {
      if (on && !hornErrorShownRef.current) {
        hornErrorShownRef.current = true;
        setActionError(`Horn did not sound: ${err?.detail || err?.message || 'cannot reach the gateway'}`);
      }
    }
  }, [gatewayBase, setActionError]);

  const handleDrive = useCallback(
    async (vx: number, wz: number) => {
      if (vx === 0 && wz === 0) {
        driveRelease();
        void sendTeleopDrive(0, 0);
        return;
      }
      try {
        // Same client_id as the TeleopController that sends the drive: a second id would hold the
        // lease and get the controller's own drive commands refused (409).
        const res = await api.postTeleopAcquire(gatewayBase, {
          client_id: getTeleopClientId(),
          duration_ms: 1500,
        });
        if (!res.granted) {
          setActionError(`Teleop lease rejected: ${res.detail || 'Active lease held by another controller'}`);
          return;
        }
      } catch (err: any) {
        const detail = err?.detail || err?.message || 'Cannot reach gateway';
        setActionError(`Teleop lease rejected: ${detail}`);
        return;
      }
      if (vx > 0) driveTap('UP');
      else if (vx < 0) driveTap('DOWN');
      else if (wz > 0) driveTap('LEFT');
      else if (wz < 0) driveTap('RIGHT');
    },
    [gatewayBase, driveRelease, driveTap, setActionError, sendTeleopDrive, getTeleopClientId],
  );

  const handlePlaceRobot = useCallback(async () => {
    setIsPlacing(true);
    setPlaceMsg('');
    const res = await placeRobot(placeRow, placeCol, placeHeading);
    setIsPlacing(false);
    if (res.success) {
      setPlaceMsg(res.message);
    }
  }, [placeRow, placeCol, placeHeading, placeRobot]);

  const handleSaveMaze = useCallback(async (cfg: MazeConfig) => {
    setIsSavingMaze(true);
    setMazeMsg('');
    const res = await saveMaze(cfg);
    setIsSavingMaze(false);
    if (res.success) {
      setMazeMsg(res.message);
      setPlacePicked(false);
      setPlaceMsg('');
    }
  }, [saveMaze]);

  // Maze Mode actions via api layer (Zero direct fetch)
  const handleMazeToggle = useCallback(async () => {
    setActionError('');
    const nextState = !mazeActive;
    try {
      const res = await api.postMazeToggle(gatewayBase, {
        algorithm: mazeAlgo,
        active: nextState,
      });
      setMazeActive(nextState);
      if (res?.message) {
        setActionError(res.message);
      }
    } catch (err: any) {
      const detail = err?.detail || err?.message || 'Cannot reach gateway for maze toggle';
      setActionError(detail);
    }
  }, [gatewayBase, mazeActive, mazeAlgo, setActionError]);

  const handleMazeSolve = useCallback(async () => {
    try {
      await api.postMazeSolve(gatewayBase, { algorithm: mazeAlgo });
    } catch (err: any) {
      const detail = err?.detail || err?.message || 'Maze solve failed';
      setActionError(detail);
    }
  }, [gatewayBase, mazeAlgo, setActionError]);

  // Format action error banner, ensuring teleop lease rejection is clearly identified
  const displayActionError = useMemo(() => {
    if (!actionError) return '';
    if (
      actionError.includes('Active lease held by another controller') &&
      !actionError.startsWith('Teleop lease rejected:')
    ) {
      return `Teleop lease rejected: ${actionError}`;
    }
    return actionError;
  }, [actionError]);

  const isArmed = (telemetry.state || '').toUpperCase() === 'ARMED';

  return (
    <SafeAreaView edges={['top', 'left', 'right']} style={styles.safeArea}>
      {/* Android is always edge-to-edge since SDK 54: status bar colour/translucency props are gone; SafeAreaView paints behind it. */}
      <StatusBar style="light" />

      {/* Cockpit Top Header */}
      <View style={styles.cockpitHeader}>
        <View style={styles.headerLeft}>
          <View style={styles.headerTitleRow}>
            <Image
              source={require('./assets/icon.png')}
              style={styles.headerLogo}
              resizeMode="contain"
              accessibilityLabel="EchoMaze Logo"
            />
            <Text
              style={styles.appTitle}
              numberOfLines={1}
              ellipsizeMode="tail"
              maxFontSizeMultiplier={1.2}
            >
              EchoMaze Cockpit
            </Text>
          </View>
          <View style={styles.statusBadges}>
            <View
              testID="connection-status-pill"
              style={[
                styles.connBadge,
                connected ? styles.connOnline : styles.connOffline,
              ]}
            >
              <Text style={styles.connBadgeText}>
                {connected ? 'ONLINE' : discovering ? 'SEARCHING...' : 'OFFLINE'}
              </Text>
            </View>

            <View
              testID="robot-state-pill"
              style={[
                styles.stateBadge,
                isArmed
                  ? styles.stateArmed
                  : (telemetry.state as string) === 'FAULT_ESTOP' || telemetry.state === 'FAULT'
                  ? styles.stateFault
                  : styles.stateDisarmed,
              ]}
            >
              <Text style={styles.stateBadgeText}>
                {carStateLabel(telemetry.state)}
              </Text>
            </View>

            <View testID="battery-voltage">
              <Text
                testID="battery-level"
                style={styles.batteryText}
                numberOfLines={1}
                ellipsizeMode="tail"
                maxFontSizeMultiplier={1.2}
              >
                {connected && telemetry.batteryMv
                  ? ['🔋 ', telemetry.batteryPct, '% · ', telemetry.batteryMv, ' mV']
                  : '🔋 --% · -- mV'}
              </Text>
            </View>
          </View>
        </View>

        {/* E-STOP Header Button */}
        <TouchableOpacity
          testID="btn-estop"
          accessibilityLabel="E-STOP"
          onPress={handleEmergencyStop}
          style={styles.estopHeaderBtn}
        >
          <Text style={styles.estopText}>🛑 E-STOP</Text>
        </TouchableOpacity>
      </View>

      <ScrollView
        ref={scrollRef}
        style={styles.scrollView}
        keyboardShouldPersistTaps="handled"
        keyboardDismissMode="on-drag"
        contentContainerStyle={[
          styles.scrollContent,
          { paddingBottom: Math.max(104, 80 + insets.bottom) },
        ]}
      >
        {/* Host Input & Gateway Config */}
        <View style={styles.hostRow}>
          <View style={styles.hostInputRow}>
            <Text style={styles.hostLabel}>GATEWAY:</Text>
            <TextInput
              testID="host-input"
              accessibilityLabel="Gateway host"
              value={hostInput}
              onChangeText={setHostInput}
              onSubmitEditing={() => { void saveHost(); }}
              onBlur={() => { void saveHost(); }}
              placeholder="echomaze.local:8080"
              placeholderTextColor={theme.colors.textMuted}
              style={styles.hostInput}
              autoCapitalize="none"
              autoCorrect={false}
            />
          </View>
          <View style={styles.hostButtonsRow}>
            <TouchableOpacity
              testID="btn-save-host"
              accessibilityRole="button"
              accessibilityLabel="Save gateway host"
              onPress={() => { void saveHost(); }}
              style={styles.saveHostBtn}
            >
              <Text style={styles.saveHostText}>SAVE HOST</Text>
            </TouchableOpacity>
            <TouchableOpacity
              testID="btn-maze-mode"
              accessibilityRole="button"
              accessibilityLabel="Toggle maze mode"
              onPress={handleMazeToggle}
              style={styles.mazeModeHeaderBtn}
            >
              <Text style={styles.mazeModeHeaderText}>MAZE MODE</Text>
            </TouchableOpacity>
          </View>
        </View>

        {/* Action Error Banner */}
        {Boolean(displayActionError) && (
          <View testID="action-error" style={styles.actionErrorBox}>
            <Text testID="action-error-text" style={styles.actionErrorText}>
              {['', displayActionError]}
            </Text>
          </View>
        )}

        {/* Live Sonars Triplet */}
        <View style={styles.sonarsRow}>
          <View style={styles.sonarCard}>
            <Text style={styles.sonarLabel}>LEFT SONAR</Text>
            <Text
              testID="sonar-left"
              style={[
                styles.sonarValue,
                connected && telemetry.leftRangeMm != null && telemetry.leftRangeMm > 0 && telemetry.leftRangeMm < 150
                  ? styles.sonarRed
                  : styles.sonarCyan,
              ]}
            >
              {connected && telemetry.leftRangeMm != null && telemetry.leftRangeMm > 0 ? `${telemetry.leftRangeMm} mm` : '-- (no echo)'}
            </Text>
          </View>

          <View style={styles.sonarCard}>
            <Text style={styles.sonarLabel}>FRONT SONAR</Text>
            <Text
              testID="sonar-front"
              style={[
                styles.sonarValue,
                connected && telemetry.rangeMm != null && telemetry.rangeMm > 0 && telemetry.rangeMm < 150
                  ? styles.sonarRed
                  : styles.sonarGreen,
              ]}
            >
              {connected && telemetry.rangeMm != null && telemetry.rangeMm > 0 ? `${telemetry.rangeMm} mm` : '-- (no echo)'}
            </Text>
          </View>

          <View style={styles.sonarCard}>
            <Text style={styles.sonarLabel}>RIGHT SONAR</Text>
            <Text
              testID="sonar-right"
              style={[
                styles.sonarValue,
                connected && telemetry.rightRangeMm != null && telemetry.rightRangeMm > 0 && telemetry.rightRangeMm < 150
                  ? styles.sonarRed
                  : styles.sonarCyan,
              ]}
            >
              {connected && telemetry.rightRangeMm != null && telemetry.rightRangeMm > 0 ? `${telemetry.rightRangeMm} mm` : '-- (no echo)'}
            </Text>
          </View>
        </View>

        {/* Section 1: Friendly Status Banner */}
        <StatusBanner
          status={friendlyStatus}
          autonomy={autonomy}
          robotCell={robotCell}
          selectedCell={selectedCell}
          autonomyError={autonomyError}
        />

        {/* Section 2: Guided Stepper (maze, place the car, mission) */}
        <GuidedStepper
          hasPlacedRobot={carPlaced}
          stage={autonomy.stage}
          rows={effectiveMazeDims.rows}
          cols={effectiveMazeDims.cols}
          mazeConfig={mazeConfig}
          onSaveMaze={handleSaveMaze}
          isSavingMaze={isSavingMaze}
          mazeMsg={mazeMsg}
          placeRow={placeRow}
          placeCol={placeCol}
          placeHeading={placeHeading}
          placePicked={placePicked}
          onPick={(row, col, heading) => {
            setPlaceRow(row);
            setPlaceCol(col);
            setPlaceHeading(heading);
            setPlacePicked(true);
          }}
          onPlaceRobot={handlePlaceRobot}
          placeMsg={placeMsg}
          isPlacing={isPlacing}
        />

        {/* Section 3: Mode Cards (Escape / Scan / Manual / Autonomous A->B) */}
        <ModeCards
          currentMode={autonomy.mode}
          stage={autonomy.stage}
          isReady={carPlaced || isArmed}
          selectedCell={selectedCell}
          goalCell={autonomy.goal}
          scan={autonomy.scan}
          onEscape={escape}
          onManual={manual}
          onAutonomousGo={() => autonomousGo()}
          onScanStart={scanStart}
          onScanStop={scanStop}
          pendingMode={pendingMode}
          modeSwitchNotice={modeSwitchNotice}
        />

        <AssistantPanel
          status={{ row: robotCell?.row, col: robotCell?.col, progress: autonomy.scan?.coverage_pct, batteryPct: telemetry.batteryPct }}
          rows={effectiveMazeDims.rows}
          cols={effectiveMazeDims.cols}
          stop={emergencyStop}
          scan={scanStart}
          escape={escape}
          goto={(row, col) => autonomousGo({ row, col })}
          gatewayBase={gatewayBase}
        />

        {/* Section 4: 2D Occupancy Grid Map */}
        {!mazeSizeLoaded && (
          <Text testID="maze-loading-size" style={styles.mazeLoadingNotice}>
            loading maze size
          </Text>
        )}
        <MazeMap
          mapData={mapData}
          mazeDims={effectiveMazeDims}
          robotPose={robotCell}
          selectedCell={selectedCell}
          goalCell={autonomy.goal ? { row: autonomy.goal.row, col: autonomy.goal.col } : null}
          onSelectCell={setSelectedCell}
          visitedCells={visitedCells}
          telemetry={telemetry}
          loading={!mazeSizeLoaded}
          showHeatmap={showHeatmap}
        />

        {/* Section 5: Manual Teleoperation D-Pad */}
        <TiltController
          teleop={{ sendDrive: (vx, wz) => {
            const { blocked } = checkManualBlock(vx, telemetry.rangeMm);
            robot.sendTeleopDrive(blocked ? 0 : vx, wz);
          } }}
          frontRangeMm={telemetry.rangeMm}
          onDrive={handleDrive}
          speed={robot.teleopSpeed}
          onSpeedChange={robot.setTeleopSpeed}
          keysActive={robot.keysActive}
          // Locked only while a scan is actually running; a finished/failed scan (SCAN_INCOMPLETE,
          // SCAN_COMPLETE, FAULT) leaves mode=SCAN but the gateway accepts manual drive again.
          disabled={autonomy.stage === 'SCAN_STOPPING'}
        />
        <HornButton onHorn={(on) => { void handleHorn(on); }} disabled={!connected} />
        {(() => {
          const telemetryBlocked = telemetry.manualBlocked ?? '';
          const blockedNoticeLive =
            telemetryBlocked !== '' && telemetry.state === 'ARMED' && robot.keysActive
              ? telemetryBlocked === 'obstacle'
                ? 'Forward is blocked by the safety gate: obstacle too close, motors held at 0. Reverse and turns still work.'
                : 'Forward is refused by the robot (motors at 0). Release the key, then turn or reverse.'
              : null;
          const notice = blockedNoticeLive ?? manualBlockNotice;
          if (!notice) return null;
          return (
            <View
              testID={blockedNoticeLive ? 'manual-blocked-live' : 'manual-block-notice'}
              style={styles.manualBlockNoticeBox}
            >
              <Text style={styles.manualBlockNoticeText}>{notice}</Text>
            </View>
          );
        })()}

        {/* Section 6: Advanced HUD Drawer */}
        <AdvancedDrawer
          mazeActive={mazeActive}
          mazeAlgo={mazeAlgo}
          setMazeAlgo={setMazeAlgo}
          mazeStage={autonomy.stage}
          onMazeToggle={handleMazeToggle}
          onMazeSolve={handleMazeSolve}
          leaseRemainingMs={robot.teleopLease ? Math.max(0, robot.teleopLease.expires_at_ms - Date.now()) : 0}
          onAcquireLease={() => {}}
          onReleaseLease={() => {}}
          telemetry={telemetry}
          hapticsEnabled={robot.hapticsEnabled}
          onToggleHaptics={() => robot.setHapticsEnabled(value => !value)}
          isWheelSlip={Boolean(telemetry.wheelSlip)}
          showHeatmap={showHeatmap}
          onToggleHeatmap={() => setShowHeatmap(!showHeatmap)}
        />
      </ScrollView>

      {/* Sticky Bottom E-STOP for Safety */}
      <TouchableOpacity
        testID="btn-estop-mobile"
        accessibilityLabel="Emergency Stop Sticky"
        onPress={handleEmergencyStop}
        style={[
          styles.stickyEstopBtn,
          { bottom: Math.max(12, insets.bottom + 8) },
        ]}
      >
        <Text style={styles.stickyEstopText}>🛑 EMERGENCY STOP</Text>
      </TouchableOpacity>
    </SafeAreaView>
  );
}

const initialWindowMetrics = {
  frame: { x: 0, y: 0, width: 411, height: 914 },
  insets: { top: 32, left: 0, right: 0, bottom: 24 },
};

/** Owner decision 2026-12-09: the car is always armed, so the badge never shows ARM words. */
export function carStateLabel(state?: string | null): string {
  const st = (state || '').toUpperCase();
  if (st === 'ARMED') return 'READY';
  if (st === 'DISARMED' || st === '') return 'STARTING';
  if (st === 'FAULT_LINK') return 'NO LINK';
  if (st === 'FAULT_ESTOP') return 'E-STOP';
  return st;
}

export default function App() {
  return (
    <SafeAreaProvider initialMetrics={initialWindowMetrics}>
      <CockpitContent />
    </SafeAreaProvider>
  );
}

const styles = StyleSheet.create({
  safeArea: {
    flex: 1,
    backgroundColor: theme.colors.bgBase,
  },
  cockpitHeader: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
    paddingHorizontal: 16,
    paddingVertical: 10,
    backgroundColor: theme.colors.bgSurface,
    borderBottomWidth: 1,
    borderBottomColor: theme.colors.border,
  },
  headerLeft: {
    flex: 1,
    minWidth: 0,
    gap: 4,
    marginRight: 8,
  },
  headerTitleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  headerLogo: {
    width: 24,
    height: 24,
    borderRadius: 5,
  },
  appTitle: {
    flexShrink: 1,
    fontSize: 16,
    fontWeight: '900',
    color: theme.colors.textMain,
    letterSpacing: 0.5,
  },
  statusBadges: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
    flexWrap: 'wrap',
  },
  connBadge: {
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: 4,
  },
  connOnline: {
    backgroundColor: theme.colors.successBg,
    borderWidth: 1,
    borderColor: theme.colors.success,
  },
  connOffline: {
    backgroundColor: 'rgba(100, 116, 139, 0.2)',
    borderWidth: 1,
    borderColor: theme.colors.textDim,
  },
  connBadgeText: {
    fontSize: 10,
    fontWeight: '800',
    color: theme.colors.textMain,
  },
  stateBadge: {
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: 4,
  },
  stateArmed: {
    backgroundColor: theme.colors.successBg,
    borderWidth: 1,
    borderColor: theme.colors.success,
  },
  stateDisarmed: {
    backgroundColor: 'rgba(100, 116, 139, 0.2)',
    borderWidth: 1,
    borderColor: theme.colors.textDim,
  },
  stateFault: {
    backgroundColor: theme.colors.dangerBg,
    borderWidth: 1,
    borderColor: theme.colors.danger,
  },
  stateBadgeText: {
    fontSize: 10,
    fontWeight: '800',
    color: theme.colors.textMain,
  },
  batteryText: {
    fontSize: 11,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  estopHeaderBtn: {
    minHeight: 44,
    paddingHorizontal: 16,
    backgroundColor: theme.colors.danger,
    borderRadius: theme.radius.sm,
    justifyContent: 'center',
    alignItems: 'center',
  },
  estopText: {
    color: '#ffffff',
    fontSize: 13,
    fontWeight: '900',
  },
  scrollView: {
    flex: 1,
  },
  scrollContent: {
    padding: 12,
    gap: 10,
    paddingBottom: 96,
  },
  manualBlockNoticeBox: {
    padding: 8,
    borderRadius: theme.radius.sm,
    backgroundColor: 'rgba(245, 158, 11, 0.15)',
    borderWidth: 1,
    borderColor: theme.colors.warning,
  },
  manualBlockNoticeText: {
    color: theme.colors.warning,
    fontSize: 12,
    fontWeight: '600',
  },
  hostRow: {
    flexDirection: 'column',
    gap: 8,
    backgroundColor: theme.colors.bgSurface,
    padding: 10,
    borderRadius: theme.radius.sm,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
  },
  hostInputRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  hostButtonsRow: {
    flexDirection: 'row',
    gap: 8,
  },
  hostLabel: {
    fontSize: 11,
    fontWeight: '700',
    color: theme.colors.textMuted,
  },
  hostInput: {
    flex: 1,
    minHeight: 44,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.sm,
    paddingHorizontal: 10,
    color: theme.colors.textMain,
    fontSize: 13,
  },
  saveHostBtn: {
    flex: 1,
    minHeight: 44,
    paddingHorizontal: 12,
    backgroundColor: theme.colors.primary,
    borderRadius: theme.radius.sm,
    justifyContent: 'center',
    alignItems: 'center',
  },
  saveHostText: {
    color: '#090d16',
    fontSize: 11,
    fontWeight: '800',
  },
  mazeModeHeaderBtn: {
    flex: 1,
    minHeight: 44,
    paddingHorizontal: 12,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.primary,
    borderRadius: theme.radius.sm,
    justifyContent: 'center',
    alignItems: 'center',
  },
  mazeModeHeaderText: {
    color: theme.colors.primary,
    fontSize: 11,
    fontWeight: '800',
  },
  actionErrorBox: {
    padding: 10,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.dangerBg,
    borderWidth: 1.5,
    borderColor: theme.colors.danger,
  },
  actionErrorText: {
    color: '#fecaca',
    fontSize: 12,
    fontWeight: '700',
  },
  sonarsRow: {
    flexDirection: 'row',
    gap: 8,
  },
  sonarCard: {
    flex: 1,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.sm,
    padding: 8,
    alignItems: 'center',
    gap: 4,
  },
  sonarLabel: {
    fontSize: 9,
    fontWeight: '700',
    color: theme.colors.textDim,
  },
  sonarValue: {
    fontSize: 13,
    fontWeight: '800',
    fontFamily: theme.typography.fontFamilyMono,
  },
  sonarGreen: {
    color: theme.colors.success,
  },
  sonarCyan: {
    color: '#06b6d4',
  },
  sonarRed: {
    color: theme.colors.danger,
  },
  mazeLoadingNotice: {
    fontSize: 11,
    fontStyle: 'italic',
    color: theme.colors.warning,
    textAlign: 'center',
    paddingVertical: 2,
  },
  stickyEstopBtn: {
    position: 'absolute',
    bottom: 12,
    left: 12,
    right: 12,
    minHeight: 52,
    backgroundColor: theme.colors.danger,
    borderRadius: theme.radius.md,
    justifyContent: 'center',
    alignItems: 'center',
    shadowColor: '#000',
    shadowOffset: { width: 0, height: 4 },
    shadowOpacity: 0.3,
    shadowRadius: 6,
    elevation: 8,
  },
  stickyEstopText: {
    color: '#ffffff',
    fontSize: 15,
    fontWeight: '900',
    letterSpacing: 0.5,
  },
});
