import { useState, useEffect, useRef, useCallback } from 'react';
import { AppState, Vibration, type AppStateStatus } from 'react-native';
import AsyncStorage from '@react-native-async-storage/async-storage';
import * as Network from 'expo-network';
import type { TelemetryData } from '@rc-car/shared-types';
import {
  INITIAL_RECONNECT_DELAY_MS,
  MAX_RECONNECT_DELAY_MS,
  nextReconnectDelay,
  getGatewayHttpUrl,
  getGatewayWsUrl,
  normalizeHost,
} from '../../connection';
import { api } from './api';
import { getFriendlyStatus } from './statusMapping';
import { hapticsEvents } from './hapticsEvents';
import { executePlaceRobot, validatePlacement } from './placeRobot';
import { discoverGateway } from './discovery';
import { TeleopController, type DpadDirection } from './teleop';
import type {
  AutonomyMode,
  AutonomyStage,
  AutonomyState,
  FriendlyStatus,
  GridCell,
  MapData,
  MazeConfig,
  MazeDimensions,
  RobotPose,
  RequestedMode,
  TeleopLease,
} from './types';

export const ASYNC_STORAGE_HOST_KEY = 'echomaze.gatewayHost';
/** First guess only. The gateway runs on the LAPTOP; `echomaze.local` is the car, which serves no :8080.
 *  When it (or a saved laptop IP that DHCP changed) does not answer, the app finds the laptop on the
 *  Wi-Fi by itself (discovery.ts) and remembers it. */
export const DEFAULT_HOST = 'echomaze.local';
/** Disconnected this long -> look for the laptop on the Wi-Fi; at most one sweep per DISCOVERY_RETRY_MS. */
export const DISCOVERY_AFTER_MS = 4000;
export const DISCOVERY_RETRY_MS = 30000;

export function calculateBatterySoc(mv: number): number {
  const curve: [number, number][] = [
    [8400, 100],
    [8200, 95],
    [8000, 85],
    [7800, 75],
    [7600, 55],
    [7400, 35],
    [7200, 15],
    [7000, 5],
    [6600, 0],
  ];
  if (mv >= 8400) return 100;
  if (mv <= 6600) return 0;
  for (let i = 0; i < curve.length - 1; i++) {
    const [vHigh, pHigh] = curve[i];
    const [vLow, pLow] = curve[i + 1];
    if (mv <= vHigh && mv >= vLow) {
      const fraction = (mv - vLow) / (vHigh - vLow);
      return Math.round(pLow + fraction * (pHigh - pLow));
    }
  }
  return 0;
}

export const INITIAL_TELEMETRY: TelemetryData = {
  ms: 0,
  ack: 0,
  state: 'DISARMED',
  ticksL: 0,
  ticksR: 0,
  rangeMm: 0,
  valid: true,
  fault: 0,
  pwmL: 0,
  pwmR: 0,
  batteryMv: 0,
  batteryPct: 0,
  x: 0,
  y: 0,
  theta: 0,
};

export interface UseRobotOptions {
  initialHost?: string;
  fetchFn?: typeof fetch;
}

export function useRobot(options: UseRobotOptions = {}) {
  const fetchFn = options.fetchFn ?? fetch;

  const [host, setHost] = useState<string>(options.initialHost || DEFAULT_HOST);
  const [hostInput, setHostInput] = useState<string>(options.initialHost || DEFAULT_HOST);
  const [hostLoaded, setHostLoaded] = useState<boolean>(false);
  const [connected, setConnected] = useState<boolean>(false);

  const [telemetry, setTelemetry] = useState<TelemetryData>(INITIAL_TELEMETRY);
  const [autonomy, setAutonomy] = useState<AutonomyState>({
    mode: 'MANUAL',
    stage: 'IDLE',
    faultReason: '',
    goal: null,
    scan: null,
  });
  const [hapticsEnabled, setHapticsEnabled] = useState(true);

  const [mazeDims, setMazeDims] = useState<MazeDimensions>({ rows: 8, cols: 8, cell: 0.35 });
  const [mazeConfig, setMazeConfig] = useState<MazeConfig>({ rows: 8, cols: 8, inner_mm: 350, wall_mm: 15 });
  const [discovering, setDiscovering] = useState<boolean>(false);
  const [poseKnown, setPoseKnown] = useState<boolean>(true);
  const [robotCell, setRobotCell] = useState<RobotPose>({ row: 0, col: 0, heading: 0, label: 'N', inside: true });
  const [visitedCells, setVisitedCells] = useState<Set<string>>(new Set(['0,0']));
  const [selectedCell, setSelectedCell] = useState<GridCell | null>(null);

  const [mapData, setMapData] = useState<MapData | null>(null);
  const [hasPlacedRobot, setHasPlacedRobot] = useState<boolean>(false);
  const [actionError, setActionError] = useState<string>('');
  const [autonomyError, setAutonomyError] = useState<string>('');
  const [pendingMode, setPendingMode] = useState<RequestedMode | null>(null);
  const [modeSwitchNotice, setModeSwitchNotice] = useState<string>('');
  const [postLinkDisarm, setPostLinkDisarm] = useState(false);
  const pendingModeRef = useRef<RequestedMode | null>(null);
  const sawLinkFaultRef = useRef(false);
  const [manualBlockNotice, setManualBlockNotice] = useState<string | null>(null);
  const [teleopSpeed, setTeleopSpeed] = useState<number>(0.5);
  const [teleopLease, setTeleopLease] = useState<TeleopLease | null>(null);
  const [keysActive, setKeysActive] = useState<boolean>(false);

  const gatewayBase = getGatewayHttpUrl(host);
  const teleopRef = useRef<TeleopController | null>(null);

  // Live telemetry for the controller via refs: the controller (and its lease client_id) must
  // survive telemetry updates. Recreating it on every sonar change (20 Hz on the real car) gave each
  // press a new client_id that the still-valid lease of the previous id refused (409) - no motion.
  const robotStateRef = useRef(telemetry.state);
  robotStateRef.current = telemetry.state;
  const frontRangeRef = useRef(telemetry.rangeMm);
  frontRangeRef.current = telemetry.rangeMm;

  // Initialize Teleop Controller (once per gateway)
  useEffect(() => {
    const ctl = new TeleopController({
      gatewayBase,
      getRobotState: () => robotStateRef.current,
      getFrontRangeMm: () => frontRangeRef.current,
      onNotice: (notice) => setManualBlockNotice(notice),
      onError: (err) => setActionError(err),
      fetchFn,
    });
    teleopRef.current = ctl;
    return () => {
      ctl.destroy();
      teleopRef.current = null;
    };
  }, [gatewayBase, fetchFn]);

  // Load saved gateway host from URL params or AsyncStorage
  useEffect(() => {
    let active = true;
    if (typeof window !== 'undefined' && window.location?.search) {
      const p = new URLSearchParams(window.location.search);
      const gw = p.get('gateway');
      if (gw) {
        const norm = normalizeHost(gw);
        setHost(norm);
        setHostInput(norm);
        setHostLoaded(true);
        return;
      }
    }

    AsyncStorage.getItem(ASYNC_STORAGE_HOST_KEY)
      .then((saved) => {
        if (!active) return;
        if (saved?.trim()) {
          const norm = normalizeHost(saved);
          setHost(norm);
          setHostInput(norm);
        }
        setHostLoaded(true);
      })
      .catch(() => setHostLoaded(true));

    return () => {
      active = false;
    };
  }, []);

  const saveHost = useCallback(
    async (newHost?: string) => {
      const target = normalizeHost(newHost ?? hostInput);
      if (!target) return;
      await AsyncStorage.setItem(ASYNC_STORAGE_HOST_KEY, target);
      setHost(target);
      setHostInput(target);
    },
    [hostInput],
  );

  const applyAutonomy = useCallback((u: any) => {
    if (!u) return;
    if (u.mode !== undefined || u.stage !== undefined || u.fault_reason !== undefined || u.goal !== undefined || u.goal_cell !== undefined || u.scan !== undefined) {
      setAutonomy((prev) => {
        const incomingMode = u.mode;
        const incomingStage = u.stage;
        const mode = (incomingMode ?? prev.mode) as AutonomyMode;
        const stage = (incomingStage ?? prev.stage) as AutonomyStage;

        // Progress read from nullable scan object on HTTP/WS with A->B retention
        let scan = prev.scan ?? null;
        if (u.scan !== undefined) {
          if (u.scan !== null) {
            scan = u.scan;
          } else if (prev.scan && (mode === 'A_TO_B' || stage === 'SCAN_COMPLETE' || stage === 'SCAN_PAUSED')) {
            scan = prev.scan;
          } else {
            scan = null;
          }
        }

        const next = {
          mode,
          stage,
          faultReason: u.fault_reason !== undefined ? (u.fault_reason ?? '') : prev.faultReason,
          goal: u.goal !== undefined ? u.goal : (u.goal_cell !== undefined ? u.goal_cell : prev.goal),
          scan,
        };
        if (hapticsEnabled) hapticsEvents(prev, next).forEach(event => Vibration.vibrate(event === 'fault' ? 500 : 35));
        return next;
      });
    }
    if (u.pose && typeof u.pose.row === 'number') {
      const row = u.pose.row;
      const col = u.pose.col;
      const inside = u.pose.inside_maze !== false;
      const known = u.pose.pose_known !== undefined ? Boolean(u.pose.pose_known) : u.pose_known !== undefined ? Boolean(u.pose_known) : true;
      setPoseKnown(known);
      setRobotCell({
        row,
        col,
        heading: u.pose.heading ?? 0,
        label: u.pose.heading_label ?? 'N',
        inside,
      });
      if (inside) {
        setVisitedCells((prev) => {
          const key = `${row},${col}`;
          if (prev.has(key)) return prev;
          const next = new Set(prev);
          next.add(key);
          return next;
        });
      }
    } else if (u.pose_known !== undefined) {
      setPoseKnown(Boolean(u.pose_known));
    }
    if (u.maze && typeof u.maze.rows === 'number') {
      setMazeDims({
        rows: u.maze.rows,
        cols: u.maze.cols,
        cell: u.maze.cell_size_m || 0.365,
      });
    }
  }, [hapticsEnabled]);

  const fetchAutonomy = useCallback(async () => {
    try {
      const data = await api.fetchAutonomy(gatewayBase, fetchFn);
      applyAutonomy(data);
    } catch {
      // Autonomy error silenced
    }
  }, [gatewayBase, fetchFn, applyAutonomy]);

  const fetchMap = useCallback(async () => {
    try {
      const data = await api.fetchMap(gatewayBase, fetchFn);
      setMapData(data);
    } catch {
      // Map error silenced
    }
  }, [gatewayBase, fetchFn]);

  // Telemetry WebSocket lifecycle
  useEffect(() => {
    if (!hostLoaded) return;

    let ws: WebSocket | null = null;
    let retryTimer: any = null;
    let retryDelay = INITIAL_RECONNECT_DELAY_MS;
    let foreground = AppState.currentState === 'active';
    let disposed = false;

    const clearSocket = () => {
      if (retryTimer) clearTimeout(retryTimer);
      retryTimer = null;
      if (ws) {
        ws.onopen = null;
        ws.onmessage = null;
        ws.onerror = null;
        ws.onclose = null;
        ws.close();
        ws = null;
      }
    };

    const connect = () => {
      if (disposed || !foreground || ws) return;
      void fetchAutonomy();
      void fetchMap();
      try {
        const wsUrl = getGatewayWsUrl(host, '/ws/telemetry');
        ws = new WebSocket(wsUrl);

        ws.onopen = () => {
          if (disposed) return;
          retryDelay = INITIAL_RECONNECT_DELAY_MS;
          setConnected(true);
          void fetchAutonomy();
          void fetchMap();
        };

        ws.onmessage = (e) => {
          if (disposed) return;
          try {
            const data = JSON.parse(e.data);

            setTelemetry((prev) => {
              const mv = data.battery_mv ?? data.batteryMv ?? prev.batteryMv;
              const pct = data.battery_pct ?? data.batteryPct ?? (mv !== undefined ? calculateBatterySoc(mv) : prev.batteryPct);
              const next = {
                ...prev,
                ms: data.ms ?? prev.ms,
                ack: data.ack ?? prev.ack,
                state: data.state ?? data.robot_state ?? prev.state,
                ticksL: data.ticks_l ?? data.ticksL ?? prev.ticksL,
                ticksR: data.ticks_r ?? data.ticksR ?? prev.ticksR,
                rangeMm: data.front_range_mm ?? data.range_front_mm ?? data.range_mm ?? data.rangeMm ?? prev.rangeMm,
                leftRangeMm: data.left_range_mm ?? data.range_left_mm ?? data.leftRangeMm ?? prev.leftRangeMm,
                rightRangeMm: data.right_range_mm ?? data.range_right_mm ?? data.rightRangeMm ?? prev.rightRangeMm,
                valid: data.valid !== undefined ? Boolean(data.valid) : prev.valid,
                fault: data.fault ?? data.fault_mask ?? prev.fault,
                pwmL: data.pwm_l ?? data.pwmL ?? prev.pwmL,
                pwmR: data.pwm_r ?? data.pwmR ?? prev.pwmR,
                pwmSource: data.pwm_source ?? data.pwmSource ?? prev.pwmSource,
                manualBlocked: data.manual_blocked ?? data.manualBlocked ?? '',
                batteryMv: mv,
                batteryPct: pct,
                wheelSlip: data.wheel_slip ?? data.wheelSlip ?? prev.wheelSlip,
                x: data.x ?? prev.x,
                y: data.y ?? prev.y,
                theta: data.theta ?? prev.theta,
              };
              const nextState = (next.state || '').toUpperCase();
              if (nextState === 'FAULT_LINK') sawLinkFaultRef.current = true;
              if (sawLinkFaultRef.current && nextState === 'DISARMED') setPostLinkDisarm(true);
              if (nextState === 'ARMED') {
                sawLinkFaultRef.current = false;
                setPostLinkDisarm(false);
              }
              return next;
            });

            if (data.pose) applyAutonomy({ pose: data.pose });
            if (data.goal || data.goal_cell) applyAutonomy({ goal: data.goal ?? data.goal_cell });
            if (data.maze) applyAutonomy({ maze: data.maze });
            if (data.pose_known !== undefined) applyAutonomy({ pose_known: data.pose_known });
            if (data.autonomy) applyAutonomy(data.autonomy);
            if (data.scan !== undefined) applyAutonomy({ scan: data.scan });
            if (data.mode || data.stage) applyAutonomy(data);
          } catch {
            // Ignore telemetry frame parse error
          }
        };

        ws.onerror = () => {
          if (disposed) return;
          setConnected(false);
        };

        ws.onclose = () => {
          if (disposed) return;
          setConnected(false);
          ws = null;
          if (foreground) {
            retryTimer = setTimeout(() => {
              retryDelay = nextReconnectDelay(retryDelay);
              connect();
            }, retryDelay);
          }
        };
      } catch {
        setConnected(false);
        ws = null;
        if (foreground) {
          retryTimer = setTimeout(() => {
            retryDelay = nextReconnectDelay(retryDelay);
            connect();
          }, retryDelay);
        }
      }
    };

    const handleAppStateChange = (nextState: AppStateStatus) => {
      const isForeground = nextState === 'active';
      foreground = isForeground;
      if (isForeground) {
        connect();
      } else {
        clearSocket();
        setConnected(false);
      }
    };

    const subscription = AppState.addEventListener('change', handleAppStateChange);
    connect();

    return () => {
      disposed = true;
      subscription?.remove?.();
      clearSocket();
    };
  }, [host, hostLoaded, fetchAutonomy, fetchMap, applyAutonomy]);

  // Find the laptop gateway when the saved host does not answer ("always offline", 2026-12-09).
  const lastSweepRef = useRef(0);
  useEffect(() => {
    if (!hostLoaded || connected) return;
    let cancelled = false;
    const timer = setTimeout(async () => {
      if (cancelled || Date.now() - lastSweepRef.current < DISCOVERY_RETRY_MS) return;
      lastSweepRef.current = Date.now();
      let phoneIp = '';
      try {
        phoneIp = await Network.getIpAddressAsync();
      } catch {
        return;
      }
      if (cancelled || !phoneIp) return;
      setDiscovering(true);
      try {
        const found = await discoverGateway(phoneIp, fetchFn, { isCancelled: () => cancelled });
        if (found && !cancelled && found !== host) {
          await AsyncStorage.setItem(ASYNC_STORAGE_HOST_KEY, found).catch(() => {});
          setHost(found);
          setHostInput(found);
        }
      } finally {
        setDiscovering(false);
      }
    }, DISCOVERY_AFTER_MS);
    return () => {
      cancelled = true;
      clearTimeout(timer);
    };
  }, [hostLoaded, connected, host, fetchFn]);

  // Owner maze (rows, cols, cell inside, wall): read on connect, saved through the brain.
  const loadMazeConfig = useCallback(async () => {
    try {
      const cfg = await api.getMazeConfig(gatewayBase, fetchFn);
      if (cfg && cfg.rows) setMazeConfig(cfg);
    } catch {
      // gateway not reachable yet: keep the last values
    }
  }, [gatewayBase, fetchFn]);
  useEffect(() => {
    if (connected) void loadMazeConfig();
  }, [connected, loadMazeConfig]);

  const saveMaze = useCallback(
    async (cfg: MazeConfig): Promise<{ success: boolean; message: string }> => {
      setActionError('');
      try {
        const res = await api.postMazeConfig(gatewayBase, cfg, fetchFn);
        setMazeConfig(res);
        setMazeDims((prev) => ({ ...prev, rows: res.rows, cols: res.cols, cell: res.inner_mm / 1000 }));
        setHasPlacedRobot(false);
        setPoseKnown(false);
        const pitch = Math.round(res.pitch_mm ?? res.inner_mm + res.wall_mm);
        return { success: true, message: `Maze saved: ${res.rows} x ${res.cols}, cell ${pitch} mm` };
      } catch (err: any) {
        const detail = err?.detail || err?.message || 'Saving the maze failed';
        setActionError(detail);
        return { success: false, message: detail };
      }
    },
    [gatewayBase, fetchFn],
  );

  // Actions
  const emergencyStop = useCallback(async () => {
    setActionError('');
    try {
      await api.postEstop(gatewayBase, fetchFn);
    } catch (err: any) {
      const detail = err?.detail || err?.message || 'Cannot reach gateway';
      setActionError(`ESTOP FAILED TO TRANSMIT: ${detail}`);
    }
  }, [gatewayBase, fetchFn]);

  const placeRobot = useCallback(
    async (row: number, col: number, heading: number): Promise<{ success: boolean; message: string }> => {
      setActionError('');
      const validation = validatePlacement(row, col, heading, mazeDims.rows, mazeDims.cols);
      if (!validation.valid) {
        const error = validation.error || 'Invalid placement';
        setActionError(error);
        return { success: false, message: error };
      }

      try {
        // The gateway stops any run and turns the motors off before placing (owner decision 2026-12-09).
        const res = await executePlaceRobot(gatewayBase, row, col, heading, fetchFn);
        setHasPlacedRobot(true);
        setPoseKnown(true);
        setRobotCell({ row, col, heading, label: 'N', inside: true });
        return { success: true, message: res.message };
      } catch (err: any) {
        const detail = err?.detail || err?.message || 'Place robot failed';
        setActionError(detail);
        return { success: false, message: detail };
      }
    },
    [gatewayBase, mazeDims.rows, mazeDims.cols, fetchFn],
  );

  const startAutonomy = useCallback(
    async (params: { mode: AutonomyMode; goal_cell?: GridCell }) => {
      const requestedMode = params.mode as RequestedMode;
      if (pendingModeRef.current) return;
      setAutonomyError('');
      setModeSwitchNotice('');
      pendingModeRef.current = requestedMode;
      setPendingMode(requestedMode);
      const parkingScan = ['SCANNING', 'SCAN_STOPPING'].includes(autonomy.stage);
      try {
        const res = await api.postAutonomyStart(gatewayBase, params, fetchFn);
        applyAutonomy(res);
        const label = requestedMode === 'A_TO_B' ? 'Go to cell' : requestedMode === 'ESCAPE' ? 'Escape' : requestedMode === 'MANUAL' ? 'Manual' : 'Scan';
        setModeSwitchNotice(parkingScan ? `Scan parked. ${label} started.` : `${label} started.`);
      } catch (err: any) {
        const detail = err?.detail || err?.message || 'Autonomy request failed';
        setAutonomyError(detail);
      } finally {
        pendingModeRef.current = null;
        setPendingMode(null);
      }
    },
    [gatewayBase, applyAutonomy, fetchFn, autonomy.stage],
  );

  // No ARM button (owner decision 2026-12-09): starting a mission arms the car through the gateway.
  const escape = useCallback(() => startAutonomy({ mode: 'ESCAPE' }), [startAutonomy]);

  const manual = useCallback(() => {
    return startAutonomy({ mode: 'MANUAL' });
  }, [startAutonomy]);

  const autonomousGo = useCallback(
    (cell?: GridCell) => {
      const target = cell ?? selectedCell;
      if (!target) {
        setAutonomyError('Tap a cell on the map, then press Go to cell again.');
        return;
      }
      return startAutonomy({ mode: 'A_TO_B', goal_cell: target });
    },
    [selectedCell, startAutonomy],
  );

  const scanStart = useCallback(async () => startAutonomy({ mode: 'SCAN' }), [startAutonomy]);

  const scanStop = useCallback(async () => {
    setAutonomyError('');
    try {
      const res = await api.postAutonomyStop(gatewayBase, fetchFn);
      applyAutonomy(res);
    } catch (err: any) {
      const detail = err?.detail || err?.message || 'Could not stop scan';
      setAutonomyError(detail);
    }
  }, [gatewayBase, applyAutonomy, fetchFn]);

  const driveHold = useCallback(
    (direction: DpadDirection) => {
      setKeysActive(direction !== 'STOP');
      teleopRef.current?.startHold(direction, teleopSpeed);
    },
    [teleopSpeed],
  );

  const driveRelease = useCallback(() => {
    setKeysActive(false);
    teleopRef.current?.stopHold(true);
  }, []);

  const driveTap = useCallback(
    (direction: DpadDirection) => {
      setKeysActive(direction !== 'STOP');
      teleopRef.current?.singleTap(direction, teleopSpeed);
    },
    [teleopSpeed],
  );

  // Exposes the existing controller path for alternative manual controls; never creates another lease/controller.
  const sendTeleopDrive = useCallback((vx: number, wz: number) => teleopRef.current?.sendDrive(vx, wz), []);
  // The one teleop client_id this app uses, so every lease request comes from the same owner.
  const getTeleopClientId = useCallback(() => teleopRef.current?.getClientId() ?? 'mobile-client', []);

  // Compute friendly status banner
  const friendlyStatus: FriendlyStatus = getFriendlyStatus({
    robotState: telemetry.state,
    mode: autonomy.mode,
    stage: autonomy.stage,
    faultReason: autonomy.faultReason,
    faultMask: telemetry.fault,
    valid: telemetry.valid,
    keysActive,
    manualBlocked: telemetry.manualBlocked,
    selectedCell,
    hasPlacedRobot,
    scan: autonomy.scan,
    sonarMm: { front: telemetry.rangeMm, left: telemetry.leftRangeMm ?? null, right: telemetry.rightRangeMm ?? null },
    postLinkDisarm,
  });

  return {
    host,
    hostInput,
    setHostInput,
    saveHost,
    connected,
    gatewayBase,
    telemetry,
    autonomy,
    hapticsEnabled,
    setHapticsEnabled,
    mazeDims,
    mazeConfig,
    saveMaze,
    discovering,
    robotCell,
    visitedCells,
    selectedCell,
    setSelectedCell,
    mapData,
    fetchMap,
    fetchAutonomy,
    applyAutonomy,
    hasPlacedRobot,
    setHasPlacedRobot,
    poseKnown,
    setPoseKnown,
    actionError,
    setActionError,
    autonomyError,
    setAutonomyError,
    pendingMode,
    modeSwitchNotice,
    postLinkDisarm,
    manualBlockNotice,
    teleopSpeed,
    setTeleopSpeed,
    teleopLease,
    keysActive,
    setKeysActive,
    friendlyStatus,
    emergencyStop,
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
  };
}
