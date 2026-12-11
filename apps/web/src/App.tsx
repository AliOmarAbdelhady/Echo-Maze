import React, { Suspense, useEffect, useRef, useState, useCallback, useMemo } from 'react';
import {
  Layers,
  Battery,
  AlertOctagon,
} from 'lucide-react';
import type { TelemetryData } from '@rc-car/shared-types';
import { ArrowKeyController } from './keyboardDrive';
import { getFriendlyStatus, type ScanProgress } from './statusMapping';
import { fitMazeViewport } from './mazeViewport';
import { GuidedStepper, type MazeForm } from './components/GuidedStepper';
import { StatusBanner } from './components/StatusBanner';
import { ModeCards } from './components/ModeCards';
import { Dpad } from './components/Dpad';
import { HornButton } from './components/HornButton';
import { AssistantPanel } from './components/AssistantPanel';
import { MapLegend } from './components/MapLegend';
import { WhyFeed } from './components/WhyFeed';
import { GhostPanel } from './components/GhostPanel';
import {
  recordRun,
  bestRun,
  compareProgress,
  mazeSignature,
  loadRuns,
  saveRun,
  type CompactRun,
  type RunSample,
} from '../../../packages/wow-core/src/ghostRace.js';
const Maze3DView = React.lazy(() => import('./components/Maze3DView'));
import { AdvancedDrawer } from './components/AdvancedDrawer';
import { useAnnouncer } from './useAnnouncer';
import { useEchoSound } from './useEchoSound';
import { useSentinel } from './useSentinel';
import { isFriendlyScanParkingConflict, isScanParkingStage } from './interactionPolicy';
import { announceEvents } from './announceEvents';
import { downloadMapJson, downloadMapPng, mapExportPayload } from './mapExport';
import { formatBattery, formatSonar, type TelemetryFreshness } from './telemetryFormat';
import { I18nContext, createTranslator, loadStoredLocale, storeLocale, localizeStateWord, useI18n, type Locale } from './i18n';
// @ts-ignore JavaScript module has a colocated declaration consumed by editor tooling.
import { createScanHistory } from './scanHistory.mjs';

// Dynamic Gateway URL resolution
export function getGatewayHttpUrl(): string {
  if (typeof window === 'undefined') return 'http://localhost:8080';
  const params = new URLSearchParams(window.location.search);
  const param = params.get('gateway');
  if (param) return param.replace(/\/+$/, '');
  const envUrl = (import.meta as any).env?.VITE_GATEWAY_URL;
  if (envUrl) return envUrl.replace(/\/+$/, '');
  const host = window.location.hostname || 'localhost';
  return `${window.location.protocol}//${host}:8080`;
}

export function getGatewayWsUrl(path: string): string {
  const httpUrl = getGatewayHttpUrl();
  const wsProto = httpUrl.startsWith('https') ? 'wss' : 'ws';
  const hostPart = httpUrl.replace(/^https?:\/\//, '');
  const cleanPath = path.startsWith('/') ? path : `/${path}`;
  return `${wsProto}://${hostPart}${cleanPath}`;
}

/** A connected link whose frames stop for this long is treated as stale. */
const TELEMETRY_STALE_MS = 5000;

/** Rework 2 item 8: E-STOP stays in Latin script (safety-critical term). In
 *  Arabic the MSA gloss stacks beneath it — the inline mixed-direction form
 *  wrapped across three lines at 360px ("إيقاف E-STOP طارئ") — with the
 *  E-STOP word itself at the same size/weight (prominence unchanged).
 *  Rework 3 item 3: ARM/DISARM get the same treatment (Latin safety word +
 *  stacked Arabic gloss) instead of the leftover English "MOTORS". */
const EstopLabel: React.FC = () => {
  const { locale, t } = useI18n();
  if (locale !== 'ar') return <>{t('header.estop')}</>;
  return (
    <span dir="ltr" style={{ display: 'inline-flex', flexDirection: 'column', alignItems: 'center', lineHeight: 1.35 }}>
      <span>{t('header.estop')}</span>
      <span style={{ fontSize: 10, fontWeight: 700, paddingBottom: 2 }}>{t('header.estopGloss')}</span>
    </span>
  );
};

export default function App() {
  const announcer = useAnnouncer();
  const previousAnnouncement = useRef<{ mode: string; stage: string; faultReason: string; scan: ScanProgress | null }>({ mode: 'MANUAL', stage: 'IDLE', faultReason: '', scan: null });
  // Hardware honesty (BLOCKER fix): the initial telemetry carries NO invented
  // readings. Zero/undefined means "unknown" until a real frame arrives; the
  // header chips and status banner render '— / no data' off these values.
  const [telemetry, setTelemetry] = useState<TelemetryData>({
    ms: 0,
    ack: 0,
    state: 'DISARMED',
    ticksL: 0,
    ticksR: 0,
    rangeMm: 0,
    leftRangeMm: undefined,
    rightRangeMm: undefined,
    valid: false,
    fault: 0,
    pwmL: 0,
    pwmR: 0,
    batteryMv: undefined,
    batteryPct: undefined,
    wheelSlip: false,
    x: 0,
    y: 0,
    theta: 0,
  });

  const sentinel = useSentinel(telemetry, announcer.enabled, announcer.announce);
  // 0 = no telemetry frame was ever received (drives the 'no data' state).
  const [telemetryUpdatedAt, setTelemetryUpdatedAt] = useState(0);
  // One tick per second so chip/banner staleness ages without new frames.
  const [nowTick, setNowTick] = useState(() => Date.now());
  useEffect(() => {
    const timer = window.setInterval(() => setNowTick(Date.now()), 1000);
    return () => window.clearInterval(timer);
  }, []);

  // UI language (Defect 8): 'en' | 'ar' with full RTL + Cairo rendering.
  const [locale, setLocaleState] = useState<Locale>('en');
  useEffect(() => { setLocaleState(loadStoredLocale()); }, []);
  const setLocale = useCallback((next: Locale) => {
    setLocaleState(next);
    storeLocale(next);
  }, []);
  const isRtl = locale === 'ar';
  const t = useMemo(() => createTranslator(locale), [locale]);
  useEffect(() => {
    document.documentElement.lang = locale;
    document.documentElement.dir = isRtl ? 'rtl' : 'ltr';
  }, [locale, isRtl]);
  const i18n = useMemo(() => ({ locale, isRtl, t, setLocale }), [locale, isRtl, t, setLocale]);
  const echoSound = useEchoSound({ frontMm: telemetry.rangeMm, leftMm: telemetry.leftRangeMm ?? null, rightMm: telemetry.rightRangeMm ?? null }, telemetryUpdatedAt);
  const [connected, setConnected] = useState(false);
  const [source, setSource] = useState<'SIMULATION' | 'REAL_HARDWARE'>('SIMULATION');
  const [mazeActive, setMazeActive] = useState(false);
  const [mazeAlgo, setMazeAlgo] = useState<'WALL_LEFT' | 'WALL_RIGHT' | 'PLEDGE' | 'FLOOD_FILL'>('FLOOD_FILL');
  const [mazeStage, setMazeStage] = useState<string>('IDLE');
  const [mapData, setMapData] = useState<any>(null);
  // Compact `agent` field piggybacked on /ws/maze frames (AI agent step c):
  // live status for the assistant action cards / plan / arm confirmations.
  const [agentFrame, setAgentFrame] = useState<{ clients?: number; pending_arm?: boolean; pending_plan?: boolean; last_tool?: { t?: number; tool: string; result?: unknown } | null } | null>(null);

  // Teleop control lease state
  const [teleopLease, setTeleopLease] = useState<{ clientId: string; expiresAtMs: number } | null>(null);
  const [leaseRemainingMs, setLeaseRemainingMs] = useState<number>(0);
  const clientId = useRef<string>(`web_cockpit_${Math.random().toString(36).substring(2, 9)}`);
  const leaseRef = useRef<{ expiresAtMs: number } | null>(null);
  const seqRef = useRef<number>(0);

  // Wavefront Heatmap & Frontier Overlay state
  const [showHeatmap, setShowHeatmap] = useState(false);
  const [view3d, setView3d] = useState(false);
  const [opened3d, setOpened3d] = useState(false);
  const [heatmapData, setHeatmapData] = useState<any>(null);
  const [plannedPath, setPlannedPath] = useState<Array<{ x: number; y: number }>>([]);
  const [teleopSpeed, setTeleopSpeed] = useState<number>(0.5);

  // Stale ordering guard for autonomy HTTP/WS updates
  const lastActionTime = useRef<number>(0);
  const pendingAction = useRef<'START_SCAN' | 'STOP_SCAN' | null>(null);
  const mockUntilRef = useRef<number>(0);

  // Owner modes: MANUAL (arrow keys) | ESCAPE | A_TO_B (click cell B + Autonomous) | SCAN
  const [autonomy, setAutonomy] = useState<{
    mode: string;
    stage: string;
    faultReason: string;
    goal: { row: number; col: number } | null;
    scan: ScanProgress | null;
    decisions: Array<{ seq: number; t_ms: number; action: string; why: string }> ;
    last_decision: { why?: string } | null;
  }>({
    mode: 'MANUAL',
    stage: 'IDLE',
    faultReason: '',
    goal: null,
    scan: null,
    decisions: [],
    last_decision: null,
  });
  useEffect(() => {
    const previous = previousAnnouncement.current;
    announceEvents(previous, autonomy, t).forEach(announcer.announce);
    previousAnnouncement.current = autonomy;
  }, [autonomy, announcer.announce, t]);
  const [poseKnown, setPoseKnown] = useState<boolean>(true);
  // Rework 3 item 1 (honesty): false until the first real pose frame arrives.
  // Until then the default (0,0) cell is a placeholder, NOT a position — the
  // map chip / details row / assistant answers must say "unknown", and the
  // canvas must not paint a robot marker at a made-up cell.
  const [poseEverSeen, setPoseEverSeen] = useState<boolean>(false);
  const [robotCell, setRobotCell] = useState<{ row: number; col: number; heading: number; label: string; inside: boolean; provisional: boolean }>({
    row: 0,
    col: 0,
    heading: 0,
    label: 'N',
    inside: true,
    provisional: false,
  });
  const [mazeDims, setMazeDims] = useState<{ rows: number; cols: number; cell: number }>({ rows: 8, cols: 8, cell: 0.35 });
  const mapView = fitMazeViewport(mazeDims.rows, mazeDims.cols, mazeDims.cell);
  const [selectedCell, setSelectedCell] = useState<{ row: number; col: number } | null>(null);
  const [autonomyError, setAutonomyError] = useState<string>('');
  const [pendingMode, setPendingMode] = useState<string | null>(null);
  const [modeSwitchNotice, setModeSwitchNotice] = useState<string>('');
  const pendingModeRef = useRef<string | null>(null);
  const sawLinkFaultRef = useRef(false);
  const [postLinkDisarm, setPostLinkDisarm] = useState(false);

  // 1. Place Robot state
  const [hasPlacedRobot, setHasPlacedRobot] = useState<boolean>(false);
  const [placeRow, setPlaceRow] = useState<number>(0);
  const [placeCol, setPlaceCol] = useState<number>(0);
  const [placeHeading, setPlaceHeading] = useState<number>(0);
  const [placeMsg, setPlaceMsg] = useState<string>('');
  const [isPlacing, setIsPlacing] = useState<boolean>(false);
  const [placePicked, setPlacePicked] = useState<boolean>(false);

  // 2. Owner maze setup (rows, cols, cell inside size, wall) -> POST /api/maze/config -> brain + car
  const [mazeForm, setMazeForm] = useState<MazeForm>({ rows: 8, cols: 8, innerMm: 350, wallMm: 15 });
  const [mazeMsg, setMazeMsg] = useState<string>('');
  const [isSavingMaze, setIsSavingMaze] = useState<boolean>(false);

  // 3. Driving keys state & Visited cells for map shading
  const [keysActive, setKeysActive] = useState<boolean>(false);
  const [dpadForwardHeld, setDpadForwardHeld] = useState(false);
  // Rework 3 item 1: starts EMPTY — a cell becomes "visited" only when a real
  // pose frame says so (the old seeded '0,0' shaded a fabricated position).
  const [visitedCells, setVisitedCells] = useState<Set<string>>(new Set());

  // Ghost Racer state
  const [ghostRuns, setGhostRuns] = useState<CompactRun[]>([]);
  const [racing, setRacing] = useState<boolean>(false);
  const [raceElapsedMs, setRaceElapsedMs] = useState<number>(0);
  const [raceSplitMs, setRaceSplitMs] = useState<number>(0);
  const [ghostCell, setGhostCell] = useState<{ row: number; col: number; heading: number } | null>(null);
  const [lastRaceResult, setLastRaceResult] = useState<{ humanMs: number; robotMs: number; aheadMs: number } | null>(null);

  const robotRunSamplesRef = useRef<RunSample[]>([]);
  const isRecordingRobotRef = useRef<boolean>(false);
  const humanRunSamplesRef = useRef<RunSample[]>([]);
  const raceStartTRef = useRef<number>(0);
  const activeGhostRef = useRef<CompactRun | null>(null);

  const mazeSig = mazeSignature(mazeDims.rows, mazeDims.cols, mapData);
  const ghostStorageKey = `echomaze_ghost_${mazeSig}`;

  useEffect(() => {
    try {
      const loaded = loadRuns(ghostStorageKey);
      setGhostRuns(loaded);
    } catch (e) {
      console.warn('Failed to load ghost runs', e);
    }
  }, [ghostStorageKey]);

  // Record autonomous robot runs (A_TO_B / ESCAPE / MICROMOUSE)
  useEffect(() => {
    const isAutonomousMode = ['A_TO_B', 'ESCAPE', 'MICROMOUSE'].includes(autonomy.mode);
    const isActiveStage = ['NAVIGATING', 'ESCAPING', 'EXPLORING', 'SPEED_RUN'].includes(autonomy.stage);
    const isCompletedStage = ['ARRIVED', 'ESCAPED', 'COMPLETED'].includes(autonomy.stage);

    if (isAutonomousMode && isActiveStage) {
      const sample: RunSample = { t: Date.now(), row: robotCell.row, col: robotCell.col, heading: robotCell.heading };
      if (!isRecordingRobotRef.current) {
        isRecordingRobotRef.current = true;
        robotRunSamplesRef.current = [sample];
      } else {
        const last = robotRunSamplesRef.current[robotRunSamplesRef.current.length - 1];
        if (!last || last.row !== sample.row || last.col !== sample.col || Date.now() - last.t > 100) {
          robotRunSamplesRef.current.push(sample);
        }
      }
    } else if (isRecordingRobotRef.current && isCompletedStage) {
      isRecordingRobotRef.current = false;
      robotRunSamplesRef.current.push({
        t: Date.now(),
        row: robotCell.row,
        col: robotCell.col,
        heading: robotCell.heading,
      });
      const recorded = recordRun(robotRunSamplesRef.current, 'robot');
      if (recorded && recorded.durationMs > 200) {
        try {
          const updated = saveRun(ghostStorageKey, recorded);
          setGhostRuns(updated);
        } catch (e) {
          console.warn('Failed to save robot run', e);
        }
      }
      robotRunSamplesRef.current = [];
    } else if (['FAULT', 'IDLE'].includes(autonomy.stage) || autonomy.mode === 'MANUAL') {
      if (isRecordingRobotRef.current) {
        isRecordingRobotRef.current = false;
        robotRunSamplesRef.current = [];
      }
    }
  }, [autonomy.mode, autonomy.stage, robotCell.row, robotCell.col, robotCell.heading, ghostStorageKey]);

  const bestRobotRun = bestRun(ghostRuns.filter((r) => r.runner === 'robot'));

  const handleStartRace = useCallback(() => {
    if (!bestRobotRun) return;
    activeGhostRef.current = bestRobotRun;
    raceStartTRef.current = Date.now();
    humanRunSamplesRef.current = [
      { t: Date.now(), row: robotCell.row, col: robotCell.col, heading: robotCell.heading },
    ];
    setRacing(true);
    setRaceElapsedMs(0);
    setRaceSplitMs(0);
    setGhostCell(bestRobotRun.cellEntries[0] || null);
    setLastRaceResult(null);
  }, [bestRobotRun, robotCell]);

  const handleCancelRace = useCallback(() => {
    setRacing(false);
    humanRunSamplesRef.current = [];
    activeGhostRef.current = null;
    setGhostCell(null);
  }, []);

  // Timer loop & progress comparison while racing
  useEffect(() => {
    if (!racing || !activeGhostRef.current) return;
    const ghost = activeGhostRef.current;

    const interval = window.setInterval(() => {
      const now = Date.now();
      const elapsed = now - raceStartTRef.current;
      setRaceElapsedMs(elapsed);

      // Record sample
      humanRunSamplesRef.current.push({
        t: now,
        row: robotCell.row,
        col: robotCell.col,
        heading: robotCell.heading,
      });

      // Compare progress
      const split = compareProgress(ghost, { row: robotCell.row, col: robotCell.col, elapsedMs: elapsed });
      setRaceSplitMs(split.aheadMs);
      setGhostCell(split.ghostCell);

      // Check finish condition: human reached ghost goal after leaving it or navigating the course
      const hasLeftGoal = humanRunSamplesRef.current.some(
        (s) => s.row !== ghost.goalCell.row || s.col !== ghost.goalCell.col
      );
      const reachedGoal =
        hasLeftGoal &&
        robotCell.row === ghost.goalCell.row &&
        robotCell.col === ghost.goalCell.col;
      if (reachedGoal && elapsed > 800) {
        setRacing(false);
        const recorded = recordRun(humanRunSamplesRef.current, 'human');
        if (recorded) {
          try {
            const updated = saveRun(ghostStorageKey, recorded);
            setGhostRuns(updated);
          } catch (e) {
            console.warn('Failed to save human run', e);
          }
          setLastRaceResult({
            humanMs: recorded.durationMs,
            robotMs: ghost.durationMs,
            aheadMs: split.aheadMs,
          });
        }
      }
    }, 60);

    return () => window.clearInterval(interval);
  }, [racing, robotCell.row, robotCell.col, robotCell.heading, ghostStorageKey]);

  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const scanHistoryRef = useRef(createScanHistory(2000));
  const [historyVersion, setHistoryVersion] = useState(0);
  const [historyIndex, setHistoryIndex] = useState(-1);
  const [playingHistory, setPlayingHistory] = useState(false);
  const previousScanMode = useRef(false);
  const liveMap = mapData;
  const livePose = robotCell;
  const historyLive = historyIndex < 0;
  const recorded = scanHistoryRef.current.entries[historyIndex];
  const viewMapData = historyLive ? liveMap : recorded?.map;
  const viewRobotCell = historyLive ? livePose : recorded?.pose;
  // Rework 3 item 1: paint a robot marker only for a REAL pose (live frame or
  // a history recording) — never the offline (0,0) placeholder.
  // The car is placed when the owner set it here or the brain restored/tracks a trusted pose.
  const carPlaced = hasPlacedRobot || (poseEverSeen && poseKnown);
  const poseVisible = historyLive ? poseEverSeen : Boolean(recorded?.pose);
  useEffect(() => {
    const isScan = autonomy.mode === 'SCAN';
    if (isScan && !previousScanMode.current) { scanHistoryRef.current.reset(); setHistoryIndex(-1); setHistoryVersion(v => v + 1); }
    previousScanMode.current = isScan;
    if (isScan) { scanHistoryRef.current.push(mapData, robotCell, autonomy.scan?.coverage_pct ?? 0); setHistoryVersion(v => v + 1); }
  }, [autonomy.mode, autonomy.scan?.coverage_pct, mapData, robotCell]);
  useEffect(() => {
    if (!playingHistory) return;
    const timer = window.setInterval(() => setHistoryIndex(index => {
      const max = scanHistoryRef.current.entries.length - 1;
      if (index >= max) { setPlayingHistory(false); return max; }
      return index + 1;
    }), 200);
    return () => window.clearInterval(timer);
  }, [playingHistory]);
  const wsRef = useRef<WebSocket | null>(null);
  const gatewayBase = getGatewayHttpUrl();

  // Lease countdown tick
  useEffect(() => {
    const timer = setInterval(() => {
      if (teleopLease) {
        const expires = (teleopLease as any).expires_at_ms ?? teleopLease.expiresAtMs ?? 0;
        const rem = Math.max(0, expires - Date.now());
        setLeaseRemainingMs(rem);
        if (rem === 0) setTeleopLease(null);
      } else {
        setLeaseRemainingMs(0);
      }
    }, 100);
    return () => clearInterval(timer);
  }, [teleopLease]);

  const acquireLease = async (durationMs: number = 2000) => {
    try {
      const res = await fetch(`${gatewayBase}/api/teleop/acquire`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ client_id: clientId.current, duration_ms: durationMs }),
      });
      if (res.ok) {
        const data = await res.json();
        if (data.granted && data.lease) {
          leaseRef.current = { expiresAtMs: data.lease.expires_at_ms ?? data.lease.expiresAtMs };
          setTeleopLease(data.lease);
          setLeaseRemainingMs(Math.max(0, data.lease.expires_at_ms - Date.now()));
          return true;
        }
      }
    } catch (e) {
      console.error('Failed to acquire lease', e);
    }
    return false;
  };

  const releaseLease = async () => {
    try {
      await fetch(`${gatewayBase}/api/teleop/release`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ client_id: clientId.current }),
      });
      leaseRef.current = null;
      setTeleopLease(null);
      setLeaseRemainingMs(0);
    } catch (e) {
      console.error('Failed to release lease', e);
    }
  };

  const applyAutonomy = useCallback((u: any) => {
    if (!u) return;
    setAutonomy((prev) => {
      const incomingMode = u.mode;
      const incomingStage = u.stage;

      // Stale ordering guards:
      if (
        (prev.stage === 'SCAN_STOPPING' || pendingAction.current === 'STOP_SCAN') &&
        incomingStage === 'SCANNING' &&
        Date.now() - lastActionTime.current < 2500
      ) {
        return prev;
      }

      if (
        pendingAction.current === 'START_SCAN' &&
        (incomingStage === 'IDLE' || incomingStage === 'SCAN_PAUSED') &&
        Date.now() - lastActionTime.current < 2500
      ) {
        return prev;
      }

      if (['SCAN_PAUSED', 'SCAN_COMPLETE', 'SCAN_INCOMPLETE', 'FAULT', 'IDLE'].includes(incomingStage)) {
        if (pendingAction.current === 'STOP_SCAN') pendingAction.current = null;
      }
      if (incomingStage === 'SCANNING') {
        if (pendingAction.current === 'START_SCAN') pendingAction.current = null;
      }

      const mode = incomingMode ?? prev.mode;
      const stage = incomingStage ?? prev.stage;
      const faultReason = u.fault_reason !== undefined ? (u.fault_reason ?? '') : prev.faultReason;
      const goal = u.goal !== undefined ? u.goal : prev.goal;

      // Progress read from nullable scan object on HTTP/WS with A->B retention
      let scan = prev.scan;
      if (u.scan !== undefined) {
        if (u.scan !== null) {
          scan = u.scan;
        } else if (prev.scan && (mode === 'A_TO_B' || stage === 'SCAN_COMPLETE' || stage === 'SCAN_PAUSED')) {
          scan = prev.scan;
        } else {
          scan = null;
        }
      }

      return {
        mode,
        stage,
        faultReason,
        goal,
        scan,
        decisions: Array.isArray(u.decisions) ? u.decisions : prev.decisions,
        last_decision: u.last_decision !== undefined ? u.last_decision : prev.last_decision,
      };
    });

    if (u.pose && typeof u.pose.row === 'number') {
      const row = u.pose.row;
      const col = u.pose.col;
      const inside = u.pose.inside_maze !== false;
      const provisional = u.pose.pose_provisional === true;
      setPoseEverSeen(true);
      setPoseKnown(u.pose.pose_known !== false && !provisional);
      const heading = typeof u.pose.heading === 'number' ? ((u.pose.heading % 4) + 4) % 4 : 0;
      const headingLabels = ['N', 'E', 'S', 'W'] as const;
      const headingLabel = u.pose.heading_label || headingLabels[heading];
      setRobotCell({
        row,
        col,
        heading,
        label: headingLabel,
        inside,
        provisional,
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
    }
    if (u.maze && u.maze.rows) {
      setMazeDims({ rows: u.maze.rows, cols: u.maze.cols, cell: u.maze.cell_size_m || 0.35 });
    }
  }, []);

  useEffect(() => {
    fetch(`${gatewayBase}/api/autonomy`).then((r) => (r.ok ? r.json() : null)).then(applyAutonomy).catch(() => {});
  }, [gatewayBase, applyAutonomy]);

  // Load exported SLAM OccupancyGrid map
  const fetchMap = useCallback(() => {
    fetch(`${gatewayBase}/api/map`)
      .then((res) => {
        if (!res.ok) throw new Error('Map request failed');
        return res.json();
      })
      .then((data) => setMapData(data))
      .catch(() => {});
  }, [gatewayBase]);

  useEffect(() => {
    fetchMap();
  }, [fetchMap]);

  useEffect(() => {
    if (['IDLE', 'SOLVED', 'ESCAPED', 'ARRIVED', 'COMPLETED', 'FAULT'].includes(mazeStage)) return;
    const interval = window.setInterval(fetchMap, 500);
    return () => window.clearInterval(interval);
  }, [mazeStage, fetchMap]);

  // Fetch Wavefront Heatmap when overlay is enabled
  useEffect(() => {
    if (showHeatmap && !heatmapData) {
      fetch(`${gatewayBase}/api/maze/heatmap`)
        .then((res) => {
          if (!res.ok) throw new Error('Heatmap request failed');
          return res.json();
        })
        .then((data) => setHeatmapData(data))
        .catch(() => {});
    }
  }, [showHeatmap, heatmapData, gatewayBase]);

  // WebSocket Telemetry Connection
  useEffect(() => {
    let isMounted = true;
    let ws: WebSocket | null = null;
    let reconnectTimeout: any = null;
    let retryAttempt = 0;

    const connectTelemetry = () => {
      if (!isMounted) return;
      const wsUrl = getGatewayWsUrl('/ws/telemetry');
      try {
        ws = new WebSocket(wsUrl);
        wsRef.current = ws;

        ws.onopen = () => {
          if (!isMounted) return;
          setConnected(true);
          retryAttempt = 0;
          fetchMap();
        };

        ws.onmessage = (event) => {
          if (!isMounted) return;
          if (Date.now() < mockUntilRef.current) return;
          try {
            const data = JSON.parse(event.data);
            const nextRobotState = String(data.state ?? 'DISARMED').toUpperCase();
            if (nextRobotState === 'FAULT_LINK') sawLinkFaultRef.current = true;
            if (sawLinkFaultRef.current && nextRobotState === 'DISARMED') setPostLinkDisarm(true);
            if (nextRobotState === 'ARMED') {
              sawLinkFaultRef.current = false;
              setPostLinkDisarm(false);
            }
            setTelemetryUpdatedAt(Date.now());
            setTelemetry({
              ms: data.ms ?? 0,
              ack: data.ack ?? 0,
              state: data.state ?? 'DISARMED',
              ticksL: data.ticks_l ?? data.ticksL ?? 0,
              ticksR: data.ticks_r ?? data.ticksR ?? 0,
              rangeMm: data.range_mm ?? data.rangeMm ?? 0,
              leftRangeMm: data.left_range_mm ?? data.leftRangeMm,
              rightRangeMm: data.right_range_mm ?? data.rightRangeMm,
              valid: data.valid !== undefined ? (typeof data.valid === 'number' ? data.valid === 1 : Boolean(data.valid)) : true,
              fault: data.fault ?? 0,
              pwmL: data.pwm_l ?? data.pwmL ?? 0,
              pwmR: data.pwm_r ?? data.pwmR ?? 0,
              pwmSource: data.pwm_source ?? data.pwmSource,
              manualBlocked: data.manual_blocked ?? data.manualBlocked ?? '',
              batteryMv: data.battery_mv ?? data.batteryMv,
              batteryPct: data.battery_pct ?? data.batteryPct,
              wheelSlip: data.wheel_slip ?? data.wheelSlip ?? false,
              x: data.x ?? 0,
              y: data.y ?? 0,
              theta: data.theta ?? 0,
            });
            if (data.pose) applyAutonomy({ pose: data.pose });
            if (data.autonomy) applyAutonomy(data.autonomy);
          } catch (err) {
            // Ignore parse errors on telemetry frames
          }
        };

        ws.onerror = () => {
          if (!isMounted) return;
          setConnected(false);
        };

        ws.onclose = () => {
          if (!isMounted) return;
          setConnected(false);
          const delay = Math.min(1000 * Math.pow(1.5, retryAttempt), 8000);
          retryAttempt++;
          reconnectTimeout = setTimeout(connectTelemetry, delay);
        };
      } catch (err) {
        setConnected(false);
        const delay = Math.min(1000 * Math.pow(1.5, retryAttempt), 8000);
        retryAttempt++;
        reconnectTimeout = setTimeout(connectTelemetry, delay);
      }
    };

    const handleMock = (e: any) => {
      mockUntilRef.current = Date.now() + 2000;
      if (e.detail) {
        setTelemetryUpdatedAt(Date.now());
        setTelemetry((prev) => ({ ...prev, ...e.detail }));
        if (e.detail.pose) applyAutonomy({ pose: e.detail.pose });
        if (e.detail.autonomy) applyAutonomy(e.detail.autonomy);
      }
    };
    window.addEventListener("mock-telemetry", handleMock);

    connectTelemetry();

    return () => {
      window.removeEventListener("mock-telemetry", handleMock);
      isMounted = false;
      if (reconnectTimeout) clearTimeout(reconnectTimeout);
      if (ws) {
        ws.onopen = null;
        ws.onmessage = null;
        ws.onerror = null;
        ws.onclose = null;
        ws.close();
      }
    };
  }, [gatewayBase, fetchMap, applyAutonomy]);

  // WebSocket Maze Connection
  useEffect(() => {
    let isMounted = true;
    let mazeWs: WebSocket | null = null;
    let reconnectTimeout: any = null;
    let retryAttempt = 0;

    const connectMazeWs = () => {
      if (!isMounted) return;
      const wsUrl = getGatewayWsUrl('/ws/maze');
      try {
        mazeWs = new WebSocket(wsUrl);

        mazeWs.onopen = () => {
          if (!isMounted) return;
          retryAttempt = 0;
        };

        mazeWs.onmessage = (event) => {
          if (!isMounted) return;
          try {
            const update = JSON.parse(event.data);
            applyAutonomy(update);
            if (update.agent) setAgentFrame(update.agent);
            const stageName = update.stage ?? update.state;
            if (stageName) {
              setMazeStage(stageName);
              if (['EXPLORING', 'SPEED_RUN', 'ESCAPING', 'NAVIGATING'].includes(stageName)) {
                setMazeActive(true);
              } else if (['SOLVED', 'IDLE', 'ESCAPED', 'ARRIVED', 'COMPLETED', 'FAULT'].includes(stageName)) {
                setMazeActive(false);
              }
            }
            if (update.planned_path && update.planned_path.length > 0) {
              setPlannedPath(update.planned_path);
            }
          } catch (err) {
            // Ignore parse errors on telemetry frames
          }
        };

        mazeWs.onclose = () => {
          if (!isMounted) return;
          const delay = Math.min(1000 * Math.pow(1.5, retryAttempt), 8000);
          retryAttempt++;
          reconnectTimeout = setTimeout(connectMazeWs, delay);
        };

        mazeWs.onerror = () => {
          if (!isMounted) return;
        };
      } catch (err) {
        const delay = Math.min(1000 * Math.pow(1.5, retryAttempt), 8000);
        retryAttempt++;
        reconnectTimeout = setTimeout(connectMazeWs, delay);
      }
    };

    connectMazeWs();

    return () => {
      isMounted = false;
      if (reconnectTimeout) clearTimeout(reconnectTimeout);
      if (mazeWs) {
        mazeWs.onopen = null;
        mazeWs.onmessage = null;
        mazeWs.onerror = null;
        mazeWs.onclose = null;
        mazeWs.close();
      }
    };
  }, [gatewayBase, applyAutonomy]);

  // Send teleop drive commands
  // Manual blocked-ahead notice: the firmware refuses FORWARD (motors cut) when
  // the front sonar reads under 150 mm - correct safety, but before this notice
  // the refusal was silent (e.g. after an A->B arrival parks the robot ~40 mm
  // from the wall ahead; measured 2026-11-17, S-MIX). Turns and reverse still
  // drive, so tell the owner exactly that.
  const [manualBlockNotice, setManualBlockNotice] = useState<string | null>(null);
  const manualBlockTimerRef = useRef<number | null>(null);
  const showManualBlockNotice = useCallback((msg: string) => {
    setManualBlockNotice(msg);
    if (manualBlockTimerRef.current !== null) window.clearTimeout(manualBlockTimerRef.current);
    manualBlockTimerRef.current = window.setTimeout(() => setManualBlockNotice(null), 4000);
  }, []);
  const MANUAL_BLOCK_RANGE_MM = 150;

  // Honest block state (design decision 2026-11-18): the bridge reports the
  // firmware-APPLIED wheels (motors 0) plus WHY forward is refused while the key
  // is still held. Show it as a persistent banner for as long as the refusal lasts
  // - never the requested PWM as if applied ("255/255" during the wedge hold).
  const telemetryBlocked = telemetry.manualBlocked ?? '';
  const blockedNoticeLive =
    telemetryBlocked !== '' && telemetry.state === 'ARMED' && (keysActive || dpadForwardHeld)
      ? telemetryBlocked === 'obstacle'
        ? t('dpad.blockObstacle')
        : t('dpad.blockRefused')
      : null;

  const sendDrive = async (vx: number, wz: number) => {
    if (telemetry.state !== 'ARMED') return;
    if (vx !== 0 || wz !== 0) {
      if (!leaseRef.current || leaseRef.current.expiresAtMs - Date.now() < 600) {
        await acquireLease(2000);
      }
    }
    if (vx > 0 && telemetry.rangeMm > 0 && telemetry.rangeMm <= MANUAL_BLOCK_RANGE_MM) {
      showManualBlockNotice(
        t('dpad.blockWall', { mm: Math.round(telemetry.rangeMm) }),
      );
    } else if (vx > 0 && telemetry.rangeMm === 0) {
      // Blind front (ui_bridge reports 0 = no echo: nose wedged past a wall face or out of
      // range). The firmware refuses forward in this state too (manual sonar gate), and the
      // silence looked like "wheels dead" (S-ESTOP forensics 2026-11-18).
      showManualBlockNotice(
        t('dpad.blockBlind'),
      );
    } else if (vx > 0 && manualBlockNotice) {
      setManualBlockNotice(null);
    }
    try {
      const res = await fetch(`${gatewayBase}/ws/teleop`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          client_id: clientId.current,
          seq: seqRef.current++,
          vx,
          wz,
          ttl_ms: 300,
        }),
      });
      if (!res.ok) {
        const data = await res.json().catch(() => ({}));
        const detail = typeof data.detail === 'string' ? data.detail : '';
        if (isFriendlyScanParkingConflict(res.status, detail)) {
          showManualBlockNotice(t('dpad.scanParking'));
          return;
        }
        setAutonomyError(detail || `Manual drive failed (${res.status}).`);
      }
    } catch {
      setAutonomyError(t('dpad.gatewayUnavailable'));
    }
  };

  // Keyboard driving hook
  const sendDriveRef = useRef(sendDrive);
  sendDriveRef.current = sendDrive;
  const speedRef = useRef(teleopSpeed);
  speedRef.current = teleopSpeed;
  useEffect(() => {
    const ctl = new ArrowKeyController({
      send: (vx, wz) => {
        setKeysActive(vx !== 0 || wz !== 0);
        void sendDriveRef.current(vx, wz);
      },
      stop: () => {
        setKeysActive(false);
        void sendDriveRef.current(0, 0);
      },
      speed: () => speedRef.current,
      enabled: () => true,
      refreshMs: 100,
    });
    ctl.attach();
    return () => ctl.detach();
  }, []);

  // Emergency Stop Handler
  const handleEmergencyStop = useCallback(async () => {
    setAutonomyError('');
    try {
      const res = await fetch(`${gatewayBase}/api/estop`, { method: 'POST' });
      if (!res.ok) {
        const data = await res.json().catch(() => ({}));
        const detail = typeof data.detail === 'string' ? data.detail : `HTTP ${res.status}`;
        setAutonomyError(`ESTOP FAILED TO TRANSMIT: ${detail}`);
      }
    } catch (e) {
      console.error(e);
      setAutonomyError('ESTOP FAILED TO TRANSMIT: Cannot reach gateway');
    }
  }, [gatewayBase]);

  // Horn (hold-to-sound). HornButton calls this with true at press and every 150 ms while held, false at
  // release; the car's 400 ms lease silences it if a release is lost. Only the first error of a press is shown.
  const hornErrorShownRef = useRef(false);
  const handleHorn = useCallback(async (on: boolean) => {
    try {
      const res = await fetch(`${gatewayBase}/api/horn`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ on }),
      });
      if (res.ok) {
        hornErrorShownRef.current = false;
        return;
      }
      if (on && !hornErrorShownRef.current) {
        hornErrorShownRef.current = true;
        const data = await res.json().catch(() => ({}));
        const detail = typeof data.detail === 'string' ? data.detail : `HTTP ${res.status}`;
        setAutonomyError(t('horn.failed', { detail }));
      }
    } catch {
      if (on && !hornErrorShownRef.current) {
        hornErrorShownRef.current = true;
        setAutonomyError(t('horn.failed', { detail: t('dpad.gatewayUnavailable') }));
      }
    }
  }, [gatewayBase, t]);

  // Spacebar = E-STOP Global Handler
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.code === 'Space' || e.key === ' ') {
        const target = e.target as HTMLElement | null;
        const tag = target?.tagName?.toUpperCase();
        if (tag !== 'INPUT' && tag !== 'TEXTAREA' && tag !== 'SELECT') {
          e.preventDefault();
          handleEmergencyStop();
        }
      }
    };
    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [handleEmergencyStop]);

  // Place Robot Handler
  const handlePlaceRobot = async () => {
    setAutonomyError('');
    setPlaceMsg('');
    setIsPlacing(true);
    try {
      // The gateway stops any run and turns the motors off before placing (owner decision 2026-12-09).
      const res = await fetch(`${gatewayBase}/api/brain/realign`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ start_row: placeRow, start_col: placeCol, start_heading: placeHeading }),
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok) {
        setAutonomyError(typeof data.detail === 'string' ? data.detail : `Place robot failed (${res.status})`);
        setIsPlacing(false);
        return;
      }
      setHasPlacedRobot(true);
      setPlaceMsg(typeof data.message === 'string' ? data.message : 'Robot placed');
    } catch (e) {
      console.error(e);
      setAutonomyError('Cannot reach gateway to place the robot');
    } finally {
      setIsPlacing(false);
    }
  };

  // Maze setup: the brain validates, rebuilds its map, saves it and sends the cell size to the car.
  const loadMazeConfig = useCallback(() => {
    fetch(`${gatewayBase}/api/maze/config`)
      .then((r) => (r.ok ? r.json() : null))
      .then((g) => {
        if (g && g.rows) setMazeForm({ rows: g.rows, cols: g.cols, innerMm: Math.round(g.inner_mm), wallMm: Math.round(g.wall_mm) });
      })
      .catch(() => {});
  }, [gatewayBase]);
  useEffect(() => loadMazeConfig(), [loadMazeConfig]);

  const handleSaveMaze = async (form: MazeForm) => {
    setAutonomyError('');
    setMazeMsg('');
    setIsSavingMaze(true);
    try {
      const res = await fetch(`${gatewayBase}/api/maze/config`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ rows: form.rows, cols: form.cols, inner_mm: form.innerMm, wall_mm: form.wallMm }),
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok) {
        setAutonomyError(typeof data.detail === 'string' ? data.detail : `Saving the maze failed (${res.status})`);
        return;
      }
      setMazeForm({ rows: data.rows, cols: data.cols, innerMm: Math.round(data.inner_mm), wallMm: Math.round(data.wall_mm) });
      setMazeDims({ rows: data.rows, cols: data.cols, cell: data.inner_mm / 1000 });
      setHasPlacedRobot(false);
      setPlacePicked(false);
      setMazeMsg(t('stepper.mazeSaved', { rows: data.rows, cols: data.cols, pitch: Math.round(data.pitch_mm) }));
    } catch (e) {
      setAutonomyError('Cannot reach gateway to save the maze');
    } finally {
      setIsSavingMaze(false);
    }
  };

  // Autonomy command dispatcher
  const postAutonomy = async (body: Record<string, unknown>) => {
    const requestedMode = String(body.mode ?? '');
    if (pendingModeRef.current) return;
    setAutonomyError('');
    setModeSwitchNotice('');
    pendingModeRef.current = requestedMode;
    setPendingMode(requestedMode);
    const parkingScan = isScanParkingStage(autonomy.stage);
    try {
      const res = await fetch(`${gatewayBase}/api/autonomy/start`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok) {
        const detail = typeof data.detail === 'string' && data.detail.trim();
        setAutonomyError(detail || `Could not start the requested mode (HTTP ${res.status}).`);
        return;
      }
      applyAutonomy(data);
      const label = requestedMode === 'A_TO_B' ? t('modes.goTitle') : requestedMode === 'ESCAPE' ? t('modes.escapeTitle') : requestedMode === 'MANUAL' ? t('modes.manualTitle') : t('modes.scanTitle');
      setModeSwitchNotice(parkingScan ? t('modes.switchComplete', { mode: label }) : t('modes.modeStarted', { mode: label }));
      if (data.stage) {
        setMazeStage(data.stage);
        setMazeActive(['ESCAPING', 'NAVIGATING', 'SCANNING'].includes(data.stage));
      }
    } catch (e) {
      setAutonomyError('Cannot reach the UI bridge');
    } finally {
      pendingModeRef.current = null;
      setPendingMode(null);
    }
  };

  const handleScanStart = () => {
    pendingAction.current = 'START_SCAN';
    lastActionTime.current = Date.now();
    return postAutonomy({ mode: 'SCAN' });
  };

  const handleScanStop = async () => {
    setAutonomyError('');
    pendingAction.current = 'STOP_SCAN';
    lastActionTime.current = Date.now();
    try {
      const res = await fetch(`${gatewayBase}/api/autonomy/stop`, {
        method: 'POST',
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok && res.status !== 202) {
        const detail = typeof data.detail === 'string' && data.detail.trim();
        setAutonomyError(detail || `Could not stop scan (HTTP ${res.status}).`);
        return;
      }
      applyAutonomy(data);
      if (data.stage) {
        setMazeStage(data.stage);
        if (data.stage === 'SCAN_STOPPING' || data.stage === 'SCAN_PAUSED') {
          setMazeActive(false);
        }
      }
    } catch (e) {
      setAutonomyError('Cannot reach the UI bridge');
    }
  };

  const handleEscape = () => {
    return postAutonomy({ mode: 'ESCAPE' });
  };

  const handleAutonomousGo = (target = selectedCell) => {
    if (!target) {
      setAutonomyError('Select a target cell on the map first.');
      return;
    }
    return postAutonomy({ mode: 'A_TO_B', goal_cell: { row: target.row, col: target.col } });
  };

  const handleManual = () => postAutonomy({ mode: 'MANUAL' });

  // Micromouse legacy toggle
  const handleModeToggle = async () => {
    const res = await fetch(`${gatewayBase}/api/mode/toggle`, { method: 'POST' }).catch(console.error);
    if (res && res.ok) {
      const data = await res.json();
      setSource(data.source);
    }
  };

  const handleMazeToggle = async () => {
    const nextState = !mazeActive;
    try {
      const res = await fetch(`${gatewayBase}/ws/maze`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          algorithm: mazeAlgo,
          active: nextState,
        }),
      });
      if (res.ok) {
        setMazeActive(nextState);
      } else {
        const errorData = await res.json().catch(() => ({}));
        setAutonomyError(typeof errorData.detail === 'string' ? errorData.detail : 'Failed to toggle maze mode');
      }
    } catch (err) {
      console.error(err);
      setAutonomyError('Cannot reach gateway for maze toggle');
    }
  };

  const handleMazeSolve = () => {
    fetch(`${gatewayBase}/api/maze/solve`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ algorithm: mazeAlgo }),
    }).catch(console.error);
  };

  const { rangeMm, leftRangeMm, rightRangeMm } = telemetry;

  // Canvas Grid & Robot Renderer
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    ctx.clearRect(0, 0, canvas.width, canvas.height);

    const { left, bottom, cell: cellPx, pixelsPerMeter } = fitMazeViewport(
      mazeDims.rows, mazeDims.cols, mazeDims.cell,
    );
    const mazeWidth = mazeDims.cols * cellPx;
    const mazeHeight = mazeDims.rows * cellPx;

    ctx.save();
    ctx.translate(left, bottom);
    ctx.fillStyle = '#101d2e';
    ctx.fillRect(0, -mazeHeight, mazeWidth, mazeHeight);

    ctx.save();
    ctx.beginPath();
    ctx.rect(-3, -mazeHeight - 3, mazeWidth + 6, mazeHeight + 6);
    ctx.clip();

    // 2. Wavefront Potential Field Heatmap Overlay
    if (showHeatmap && heatmapData && heatmapData.data && heatmapData.width && heatmapData.height) {
      const res = heatmapData.resolution || 0.05;
      const originX = heatmapData.origin?.x ?? -2.0;
      const originY = heatmapData.origin?.y ?? -2.0;
      const hw = heatmapData.width;
      const hh = heatmapData.height;
      const maxPot = heatmapData.max_potential > 0 ? heatmapData.max_potential : 60.0;

      for (let r = 0; r < hh; r += 2) {
        for (let c = 0; c < hw; c += 2) {
          const pot = heatmapData.data[r * hw + c];
          if (pot >= 0) {
            const norm = Math.min(1.0, pot / maxPot);
            const alpha = (0.12 + (1.0 - norm) * 0.35).toFixed(2);
            const red = Math.round(14 + norm * 140);
            const green = Math.round(165 - norm * 110);
            const blue = Math.round(233 + norm * 20);
            ctx.fillStyle = `rgba(${red}, ${green}, ${blue}, ${alpha})`;

            const meterX = originX + c * res;
            const meterY = originY + r * res;
            const pxX = meterX * pixelsPerMeter;
            const pxY = -meterY * pixelsPerMeter;
            const block = res * pixelsPerMeter * 2;
            ctx.fillRect(pxX, pxY - block, block, block);
          }
        }
      }
    }

    // 3. SLAM OccupancyGrid Obstacles
    if (viewMapData && viewMapData.data && viewMapData.width && viewMapData.height) {
      const res = viewMapData.resolution || 0.05;
      const originX = viewMapData.origin?.x ?? -2.0;
      const originY = viewMapData.origin?.y ?? -2.0;
      const w = viewMapData.width;
      const h = viewMapData.height;

      ctx.fillStyle = '#ef4444cc';
      for (let r = 0; r < h; r++) {
        for (let c = 0; c < w; c++) {
          const val = viewMapData.data[r * w + c];
          if (val > 50) {
            const meterX = originX + c * res;
            const meterY = originY + r * res;
            const pxX = meterX * pixelsPerMeter;
            const pxY = -meterY * pixelsPerMeter;
            const block = res * pixelsPerMeter;
            const over = Math.min(2, block / 2);
            ctx.fillRect(pxX - over, pxY - block + over, block + 0.5, block + 0.5);
          }
        }
      }
    }

    // 4. Planned Path
    if (plannedPath.length > 1) {
      ctx.beginPath();
      ctx.moveTo(plannedPath[0].x * pixelsPerMeter, -plannedPath[0].y * pixelsPerMeter);
      for (let i = 1; i < plannedPath.length; i++) {
        ctx.lineTo(plannedPath[i].x * pixelsPerMeter, -plannedPath[i].y * pixelsPerMeter);
      }
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 3;
      ctx.setLineDash([4, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 5. Maze bounds & Cell overlays
    // 5.0 True maze grid: one line per real cell row/col INSIDE the bounds.
    // This is the honest "map size" visual — a 4x4 maze shows 4x4 cells, a
    // 5x7 shows 5x7, whatever the maze file says (design item (e)).
    ctx.strokeStyle = 'rgba(125, 211, 252, 0.28)';
    ctx.lineWidth = 1.5;
    for (let c = 1; c < mazeDims.cols; c++) {
      ctx.beginPath();
      ctx.moveTo(c * cellPx, -mazeDims.rows * cellPx);
      ctx.lineTo(c * cellPx, 0);
      ctx.stroke();
    }
    for (let r = 1; r < mazeDims.rows; r++) {
      ctx.beginPath();
      ctx.moveTo(0, -r * cellPx);
      ctx.lineTo(mazeDims.cols * cellPx, -r * cellPx);
      ctx.stroke();
    }
    ctx.restore();

    // 5.1 Perimeter walls: solid for known walls, distinct dashed for still-unknown outer edges
    const isWallKnown = (gx: number, gy: number): number => {
      if (!viewMapData || !viewMapData.data || !viewMapData.width || !viewMapData.height) return -1;
      if (gx < 0 || gx >= viewMapData.width || gy < 0 || gy >= viewMapData.height) return -1;
      return viewMapData.data[gy * viewMapData.width + gx];
    };
    const res = viewMapData?.resolution || (mazeDims.cell / 7.0);
    const cellsPerBlock = Math.max(2, Math.round(mazeDims.cell / res));

    // South border edges (r = 0)
    for (let c = 0; c < mazeDims.cols; c++) {
      const gx = c * cellsPerBlock + Math.floor(cellsPerBlock / 2);
      const val = isWallKnown(gx, 0);
      ctx.beginPath();
      ctx.moveTo(c * cellPx, 0);
      ctx.lineTo((c + 1) * cellPx, 0);
      if (val > 50) {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.70)';
        ctx.lineWidth = 2.5;
        ctx.setLineDash([]);
        ctx.stroke();
      } else if (val === 0) {
        // Open exit
      } else {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.50)';
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // North border edges (r = mazeDims.rows)
    for (let c = 0; c < mazeDims.cols; c++) {
      const gx = c * cellsPerBlock + Math.floor(cellsPerBlock / 2);
      const val = isWallKnown(gx, mazeDims.rows * cellsPerBlock);
      ctx.beginPath();
      ctx.moveTo(c * cellPx, -mazeHeight);
      ctx.lineTo((c + 1) * cellPx, -mazeHeight);
      if (val > 50) {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.70)';
        ctx.lineWidth = 2.5;
        ctx.setLineDash([]);
        ctx.stroke();
      } else if (val === 0) {
        // Open exit
      } else {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.50)';
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // West border edges (c = 0)
    for (let r = 0; r < mazeDims.rows; r++) {
      const gy = r * cellsPerBlock + Math.floor(cellsPerBlock / 2);
      const val = isWallKnown(0, gy);
      ctx.beginPath();
      ctx.moveTo(0, -r * cellPx);
      ctx.lineTo(0, -(r + 1) * cellPx);
      if (val > 50) {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.70)';
        ctx.lineWidth = 2.5;
        ctx.setLineDash([]);
        ctx.stroke();
      } else if (val === 0) {
        // Open exit
      } else {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.50)';
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // East border edges (c = mazeDims.cols)
    for (let r = 0; r < mazeDims.rows; r++) {
      const gy = r * cellsPerBlock + Math.floor(cellsPerBlock / 2);
      const val = isWallKnown(mazeDims.cols * cellsPerBlock, gy);
      ctx.beginPath();
      ctx.moveTo(mazeWidth, -r * cellPx);
      ctx.lineTo(mazeWidth, -(r + 1) * cellPx);
      if (val > 50) {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.70)';
        ctx.lineWidth = 2.5;
        ctx.setLineDash([]);
        ctx.stroke();
      } else if (val === 0) {
        // Open exit
      } else {
        ctx.strokeStyle = 'rgba(125, 211, 252, 0.50)';
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // 5a. Shaded Visited Cells
    visitedCells.forEach((key) => {
      const [r, c] = key.split(',').map(Number);
      if (r >= 0 && r < mazeDims.rows && c >= 0 && c < mazeDims.cols) {
        ctx.fillStyle = 'rgba(14, 165, 233, 0.18)';
        ctx.fillRect(c * cellPx + 1, -(r + 1) * cellPx + 1, cellPx - 2, cellPx - 2);
        ctx.strokeStyle = 'rgba(14, 165, 233, 0.35)';
        ctx.lineWidth = 1;
        ctx.strokeRect(c * cellPx + 1, -(r + 1) * cellPx + 1, cellPx - 2, cellPx - 2);
      }
    });

    // 5b. Robot cell A (inside or estimated outside)
    if (poseVisible && viewRobotCell.inside) {
      const markerColor = viewRobotCell.provisional ? '#fbbf24' : '#22c55e';
      ctx.fillStyle = viewRobotCell.provisional ? 'rgba(251, 191, 36, 0.20)' : 'rgba(34, 197, 94, 0.28)';
      ctx.fillRect(viewRobotCell.col * cellPx, -(viewRobotCell.row + 1) * cellPx, cellPx, cellPx);
      ctx.strokeStyle = markerColor;
      ctx.lineWidth = 2.5;
      ctx.setLineDash(viewRobotCell.provisional ? [3, 2] : []);
      ctx.strokeRect(viewRobotCell.col * cellPx + 1, -(viewRobotCell.row + 1) * cellPx + 1, cellPx - 2, cellPx - 2);
      ctx.setLineDash([]);
      ctx.fillStyle = markerColor;
      const labelPx = Math.max(16, Math.min(24, cellPx * 0.28));
      ctx.font = `bold ${labelPx}px Inter, sans-serif`;
      ctx.fillText(viewRobotCell.provisional ? 'A?' : 'A',
        viewRobotCell.col * cellPx + 4, -(viewRobotCell.row + 1) * cellPx + labelPx + 3);
    } else if (poseVisible) {
      // Robot outside maze border (estimated style: amber warning glow, dashed border)
      const markerColor = '#fbbf24';
      const offsetDist = 20; // px outside border
      let cx = (viewRobotCell.col + 0.5) * cellPx;
      let cy = -(viewRobotCell.row + 0.5) * cellPx;
      if (viewRobotCell.heading === 0) { // N
        cy = -mazeHeight - offsetDist;
      } else if (viewRobotCell.heading === 1) { // E
        cx = mazeWidth + offsetDist;
      } else if (viewRobotCell.heading === 2) { // S
        cy = offsetDist;
      } else if (viewRobotCell.heading === 3) { // W
        cx = -offsetDist;
      }
      const bSize = Math.max(22, Math.min(30, cellPx * 0.4));
      ctx.fillStyle = 'rgba(251, 191, 36, 0.25)';
      ctx.fillRect(cx - bSize / 2, cy - bSize / 2, bSize, bSize);
      ctx.strokeStyle = markerColor;
      ctx.lineWidth = 2;
      ctx.setLineDash([3, 2]);
      ctx.strokeRect(cx - bSize / 2, cy - bSize / 2, bSize, bSize);
      ctx.setLineDash([]);
      ctx.fillStyle = markerColor;
      const labelPx = Math.max(12, Math.min(18, bSize * 0.6));
      ctx.font = `bold ${labelPx}px Inter, sans-serif`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('A?', cx, cy);
      ctx.textAlign = 'start';
      ctx.textBaseline = 'alphabetic';
    }

    // 5c. Target cell B (highlighted)
    const goalCell = selectedCell ?? autonomy.goal;
    if (goalCell && goalCell.row < mazeDims.rows && goalCell.col < mazeDims.cols) {
      const cx = (goalCell.col + 0.5) * cellPx;
      const cy = -(goalCell.row + 0.5) * cellPx;
      ctx.fillStyle = 'rgba(244, 63, 94, 0.38)';
      ctx.fillRect(goalCell.col * cellPx, -(goalCell.row + 1) * cellPx, cellPx, cellPx);
      ctx.strokeStyle = '#f43f5e';
      ctx.lineWidth = 2.5;
      ctx.strokeRect(goalCell.col * cellPx + 1, -(goalCell.row + 1) * cellPx + 1, cellPx - 2, cellPx - 2);

      // Target Crosshair Ring
      ctx.beginPath();
      ctx.arc(cx, cy, Math.max(4, cellPx * 0.28), 0, Math.PI * 2);
      ctx.strokeStyle = '#f43f5e';
      ctx.lineWidth = 1.5;
      ctx.stroke();

      // Center Dot
      ctx.beginPath();
      ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
      ctx.fillStyle = '#ffffff';
      ctx.fill();

      // Label B
      ctx.fillStyle = '#ffffff';
      const labelPx = Math.max(16, Math.min(24, cellPx * 0.28));
      ctx.font = `bold ${labelPx}px Inter, sans-serif`;
      ctx.textAlign = 'right';
      ctx.fillText('B', (goalCell.col + 1) * cellPx - 4,
        -(goalCell.row + 1) * cellPx + labelPx + 3);
      ctx.textAlign = 'start';
    }

    // Draw the heading at A, in the same coordinate frame as walls and targets.
    if (poseVisible && viewRobotCell.inside) {
      const radius = Math.max(8, Math.min(21, cellPx * 0.23));
      ctx.save();
      ctx.beginPath();
      ctx.rect(0, -mazeHeight, mazeWidth, mazeHeight);
      ctx.clip();
      ctx.translate((viewRobotCell.col + 0.5) * cellPx, -(viewRobotCell.row + 0.5) * cellPx);
      ctx.rotate((viewRobotCell.heading - 1) * Math.PI / 2);
      if (!viewRobotCell.provisional) {
        [
          { mm: rangeMm, angle: 0 },
          { mm: leftRangeMm, angle: -Math.PI / 2 },
          { mm: rightRangeMm, angle: Math.PI / 2 },
        ].forEach(({ mm, angle }) => {
          if (!mm || mm <= 0) return;
          const length = Math.min(mm / 1000 * pixelsPerMeter, cellPx * 1.15);
          ctx.beginPath();
          ctx.moveTo(0, 0);
          ctx.arc(0, 0, length, angle - Math.PI / 9, angle + Math.PI / 9);
          ctx.closePath();
          ctx.fillStyle = 'rgba(6, 182, 212, 0.14)';
          ctx.fill();
        });
      }
      ctx.beginPath();
      ctx.moveTo(radius, 0);
      ctx.lineTo(-radius * 0.72, -radius * 0.66);
      ctx.lineTo(-radius * 0.42, 0);
      ctx.lineTo(-radius * 0.72, radius * 0.66);
      ctx.closePath();
      ctx.fillStyle = viewRobotCell.provisional ? '#fbbf24' : '#86efac';
      ctx.strokeStyle = '#0a0f1a';
      ctx.lineWidth = 2;
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    } else if (poseVisible) {
      // Robot heading outside border
      const radius = Math.max(7, Math.min(14, cellPx * 0.18));
      const offsetDist = 20;
      let cx = (viewRobotCell.col + 0.5) * cellPx;
      let cy = -(viewRobotCell.row + 0.5) * cellPx;
      if (viewRobotCell.heading === 0) { // N
        cy = -mazeHeight - offsetDist;
      } else if (viewRobotCell.heading === 1) { // E
        cx = mazeWidth + offsetDist;
      } else if (viewRobotCell.heading === 2) { // S
        cy = offsetDist;
      } else if (viewRobotCell.heading === 3) { // W
        cx = -offsetDist;
      }
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate((viewRobotCell.heading - 1) * Math.PI / 2);
      ctx.beginPath();
      ctx.moveTo(radius * 1.3, 0);
      ctx.lineTo(-radius * 0.5, -radius * 0.6);
      ctx.lineTo(-radius * 0.2, 0);
      ctx.lineTo(-radius * 0.5, radius * 0.6);
      ctx.closePath();
      ctx.fillStyle = '#fbbf24';
      ctx.strokeStyle = '#0a0f1a';
      ctx.lineWidth = 1.5;
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // Draw the Ghost car on canvas when racing
    if (racing && ghostCell) {
      const radius = Math.max(8, Math.min(21, cellPx * 0.23));
      ctx.save();
      ctx.beginPath();
      ctx.rect(0, -mazeHeight, mazeWidth, mazeHeight);
      ctx.clip();
      ctx.translate((ghostCell.col + 0.5) * cellPx, -(ghostCell.row + 0.5) * cellPx);
      ctx.rotate((ghostCell.heading - 1) * Math.PI / 2);
      ctx.beginPath();
      ctx.moveTo(radius * 1.1, 0);
      ctx.lineTo(-radius * 0.72, -radius * 0.66);
      ctx.lineTo(-radius * 0.42, 0);
      ctx.lineTo(-radius * 0.72, radius * 0.66);
      ctx.closePath();
      ctx.fillStyle = 'rgba(56, 189, 248, 0.45)';
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 2]);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
    ctx.restore();
  }, [
    viewMapData,
    rangeMm,
    leftRangeMm,
    rightRangeMm,
    showHeatmap,
    heatmapData,
    plannedPath,
    mazeDims,
    viewRobotCell,
    poseVisible,
    selectedCell,
    autonomy.goal,
    visitedCells,
    racing,
    ghostCell,
  ]);

  const handleCanvasClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    const sx = rect.width ? canvas.width / rect.width : 1;
    const sy = rect.height ? canvas.height / rect.height : 1;
    const x = (e.clientX - rect.left) * sx - mapView.left;
    const y = mapView.bottom - (e.clientY - rect.top) * sy;
    const col = Math.floor(x / mapView.cell);
    const row = Math.floor(y / mapView.cell);
    if (row < 0 || row >= mazeDims.rows || col < 0 || col >= mazeDims.cols) return;
    setSelectedCell({ row, col });

    // Legacy waypoint /ws/nav endpoint
    fetch(`${gatewayBase}/ws/nav`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        id: `goal_${Date.now()}`,
        x: x / mapView.pixelsPerMeter,
        y: y / mapView.pixelsPerMeter,
        theta: 0,
      }),
    }).catch(console.error);
  };

  // Link honesty (Defect 1): chips and banner must never present invented or
  // out-of-date readings as live. 'none' = no frame ever; 'stale' = last-known
  // values with their age; 'live' = fresh frames from the bridge.
  const telemetryAgeSeconds = telemetryUpdatedAt > 0 ? Math.max(0, (nowTick - telemetryUpdatedAt) / 1000) : 0;
  const telemetryFreshness: TelemetryFreshness =
    telemetryUpdatedAt === 0
      ? 'none'
      : !connected || nowTick - telemetryUpdatedAt > TELEMETRY_STALE_MS
        ? 'stale'
        : 'live';
  const canCommand = connected && telemetryFreshness !== 'none';

  const friendlyStatus = getFriendlyStatus({
    robotState: telemetry.state,
    mode: autonomy.mode,
    stage: autonomy.stage,
    faultReason: autonomy.faultReason,
    faultMask: telemetry.fault,
    valid: telemetry.valid,
    keysActive: keysActive || dpadForwardHeld,
    manualBlocked: telemetry.manualBlocked,
    selectedCell,
    hasPlacedRobot: carPlaced,
    scan: autonomy.scan,
    telemetryFreshness,
    telemetryAgeSeconds,
    sonarMm: { front: telemetry.rangeMm, left: telemetry.leftRangeMm ?? null, right: telemetry.rightRangeMm ?? null },
    postLinkDisarm,
  }, t);

  // Rework 3 item 3: the honest formatters localize their '(no data)' /
  // 'stale N s' fragments through the message tables, so the Arabic cockpit
  // no longer shows leftover English chip text.
  const telemetryLabels = useMemo(() => ({
    noData: t('telemetry.noData'),
    staleAge: (seconds: number) => t('telemetry.stale', { age: t('telemetry.ageSeconds', { n: Math.max(1, Math.round(seconds)) }) }),
  }), [t]);
  const battery = formatBattery(telemetry.batteryMv, telemetryFreshness, telemetryAgeSeconds, telemetryLabels);
  const sonarF = formatSonar('FRONT', telemetry.rangeMm, telemetryFreshness, telemetryAgeSeconds, telemetryLabels);
  const sonarL = formatSonar('LEFT', telemetry.leftRangeMm, telemetryFreshness, telemetryAgeSeconds, telemetryLabels);
  const sonarR = formatSonar('RIGHT', telemetry.rightRangeMm, telemetryFreshness, telemetryAgeSeconds, telemetryLabels);
  const isWheelSlip = Boolean(telemetry.wheelSlip);

  return (
    <I18nContext.Provider value={i18n}>
    <div
      dir={isRtl ? 'rtl' : 'ltr'}
      style={{
        minHeight: '100vh',
        display: 'flex',
        flexDirection: 'column',
        backgroundColor: 'var(--color-bg-base)',
        color: 'var(--color-text-main)',
        // Defect 2: reserve the fixed mobile E-STOP bar height (+ safe-area
        // inset) so the last content scrolls clear of the bar. Token driven.
        paddingBottom: 'calc(var(--estop-bar-height) + env(safe-area-inset-bottom, 0px))',
      }}
    >
      {/* Top Header */}
      <header
        className="cockpit-header"
        style={{
          position: 'sticky',
          top: 0,
          zIndex: 1000,
          width: '100%',
          boxSizing: 'border-box',
          display: 'flex',
          flexWrap: 'wrap',
          justifyContent: 'space-between',
          alignItems: 'center',
          gap: 12,
          padding: '12px 20px',
          backgroundColor: 'var(--color-bg-surface)',
          borderBottom: '1px solid var(--color-border)',
        }}
      >
        {/* Rework 2 item 6: the header is three semantic groups — brand /
            chips / actions — so ≤430px CSS can stack them into compact rows
            (brand row, one scrollable chip row, one full-width E-STOP + ARM
            row) instead of the old ~5-row wrap. Item 3: the brand lockup is a
            dir="ltr" island so it never renders as "COCKPIT ECHOMAZE" in RTL. */}
        <div className="header-brand-group" style={{ display: 'flex', alignItems: 'center', gap: 12, flexWrap: 'wrap', minWidth: 0 }}>
          <button type="button" data-testid="voice-toggle" aria-pressed={announcer.enabled} onClick={announcer.toggle} className="header-button" style={{ color: 'var(--color-text-main)', background: 'var(--color-bg-card)', border: '1px solid var(--color-border)', borderRadius: 'var(--radius-sm)', padding: '6px 10px', cursor: 'pointer', whiteSpace: 'nowrap' }}>
            {announcer.enabled ? t('header.voiceOn') : t('header.voiceOff')}
          </button>
          <button type="button" data-testid="language-toggle" onClick={() => setLocale(isRtl ? 'en' : 'ar')} className="header-button" title={t('header.languageTitle')} style={{ color: 'var(--color-text-main)', background: 'var(--color-bg-card)', border: '1px solid var(--color-border)', borderRadius: 'var(--radius-sm)', padding: '6px 10px', cursor: 'pointer', fontWeight: 700 }}>
            {isRtl ? 'EN' : 'عربي'}
          </button>
          <img src="/favicon.svg" alt="EchoMaze Logo" style={{ width: 30, height: 30, objectFit: 'contain' }} />
          <h1 dir="ltr" style={{ fontSize: 18, fontWeight: 800, letterSpacing: '0.04em', margin: 0, display: 'inline-flex', alignItems: 'center', gap: 6, whiteSpace: 'nowrap' }}>
            ECHOMAZE <span style={{ color: 'var(--color-primary)' }}>COCKPIT</span>
            <span style={{ display: 'none' }}>AUTONOMOUS RC CAR</span>
          </h1>
        </div>

        {/* Header Status & Telemetry Pills (Required by Playwright test_web_cockpit_e2e).
            Defect 1: values come from the honest formatter — '— mV (no data)'
            when no frame ever arrived, muted 'stale N s' after a link drop.
            Defect 7: F/L/R sit in one inline-flex group so they wrap together
            at 360px instead of the R chip landing alone next to E-STOP.
            Rework 2 item 8: the state pill shows the MSA word in Arabic
            (DISARMED → المحركات مفصولة); FAULT_* codes stay verbatim. */}
        <div className="header-telemetry-group" style={{ display: 'flex', alignItems: 'center', gap: 10, flexWrap: 'wrap', minWidth: 0 }}>
          <span
            data-testid="connection-status-pill"
            style={{
              padding: '3px 8px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 11,
              backgroundColor: connected ? 'var(--color-success-bg)' : 'var(--color-danger-bg)',
              color: connected ? 'var(--color-success)' : 'var(--color-danger)',
              fontWeight: 700,
              border: `1px solid ${connected ? 'var(--color-success)' : 'var(--color-danger)'}`,
            }}
          >
            {connected ? t('header.bridgeConnected') : t('header.offline')}
          </span>

          <span
            data-testid="robot-state-pill"
            style={{
              padding: '3px 8px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 12,
              fontWeight: 800,
              backgroundColor: telemetry.state === 'ARMED' ? 'var(--color-success-bg)' : telemetry.state.startsWith('FAULT') ? 'var(--color-danger-bg)' : 'var(--color-bg-card)',
              color: telemetry.state === 'ARMED' ? 'var(--color-success)' : telemetry.state.startsWith('FAULT') ? 'var(--color-danger)' : 'var(--color-text-dim)',
              border: `1px solid ${telemetry.state === 'ARMED' ? 'var(--color-success)' : telemetry.state.startsWith('FAULT') ? 'var(--color-danger)' : 'var(--color-border-subtle)'}`,
            }}
          >
            {localizeStateWord(telemetry.state, locale, t)}
          </span>
          <div
            data-testid="battery-voltage"
            dir="ltr"
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 4,
              fontSize: 12,
              fontWeight: 700,
              color: battery.freshness === 'live'
                ? (battery.soc < 20 ? 'var(--color-danger)' : 'var(--color-success)')
                : 'var(--color-text-muted)',
              backgroundColor: 'var(--color-bg-card)',
              padding: '4px 8px',
              borderRadius: 'var(--radius-sm)',
              border: '1px solid var(--color-border-subtle)',
            }}
          >
            <Battery size={14} />
            <span>{battery.text}</span>
            <span style={{ fontSize: 10, color: 'var(--color-text-dim)' }}>{battery.subtext}</span>
          </div>

          <span
            dir="ltr"
            style={{
              display: 'inline-flex',
              alignItems: 'center',
              gap: 6,
              flexWrap: 'wrap',
            }}
          >
            <div
              data-testid="sonar-front"
              style={{
                fontSize: 11,
                fontWeight: 700,
                backgroundColor: 'var(--color-bg-card)',
                padding: '4px 8px',
                borderRadius: 'var(--radius-sm)',
                border: '1px solid var(--color-border-subtle)',
                color: sonarF.freshness === 'live'
                  ? ((sonarF.valueMm ?? 0) < 150 ? 'var(--color-danger)' : 'var(--color-success)')
                  : 'var(--color-text-muted)',
              }}
            >
              {sonarF.text}
            </div>

            <div
              data-testid="sonar-left"
              style={{
                fontSize: 11,
                fontWeight: 700,
                backgroundColor: 'var(--color-bg-card)',
                padding: '4px 8px',
                borderRadius: 'var(--radius-sm)',
                border: '1px solid var(--color-border-subtle)',
                color: sonarL.freshness === 'live'
                  ? ((sonarL.valueMm ?? 0) < 150 ? 'var(--color-danger)' : 'var(--color-accent)')
                  : 'var(--color-text-muted)',
              }}
            >
              {sonarL.text}
            </div>

            <div
              data-testid="sonar-right"
              style={{
                fontSize: 11,
                fontWeight: 700,
                backgroundColor: 'var(--color-bg-card)',
                padding: '4px 8px',
                borderRadius: 'var(--radius-sm)',
                border: '1px solid var(--color-border-subtle)',
                color: sonarR.freshness === 'live'
                  ? ((sonarR.valueMm ?? 0) < 150 ? 'var(--color-danger)' : 'var(--color-accent)')
                  : 'var(--color-text-muted)',
              }}
            >
              {sonarR.text}
            </div>
          </span>
        </div>

        {/* Rework 2 item 6: E-STOP + ARM live in their own actions group so
            the ≤430px layout gives them one full-width row together. Button
            styles/handlers/prominence are untouched (they only gain width). */}
        <div className="header-actions">
          {/* Big Red E-STOP (Top Right Desktop) */}
          <button
            id="btn-estop"
            data-testid="btn-estop"
            onClick={handleEmergencyStop}
            title={t('header.estopTitle')}
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 6,
              padding: '8px 18px',
              borderRadius: 'var(--radius-sm)',
              fontSize: 13,
              fontWeight: 800,
              backgroundColor: 'var(--color-danger)',
              color: '#ffffff',
              border: '2px solid #dc2626',
              cursor: 'pointer',
              letterSpacing: '0.04em',
              boxShadow: 'var(--shadow-glow-danger)',
              minHeight: 44,
            }}
          >
            <AlertOctagon size={18} />
            <EstopLabel />
          </button>

        </div>
      </header>

      {/* Main Body */}
      <main
        style={{
          display: 'flex',
          flexDirection: 'column',
          gap: 16,
          padding: '16px 20px',
          maxWidth: 1440,
          width: '100%',
          margin: '0 auto',
          boxSizing: 'border-box',
        }}
      >
        {/* 1. Guided Flow: 3 Steps Always Visible */}
        <GuidedStepper
          hasPlacedRobot={carPlaced}
          stage={autonomy.stage}
          maze={{ ...mazeForm, rows: mazeDims.rows, cols: mazeDims.cols }}
          onSaveMaze={handleSaveMaze}
          isSavingMaze={isSavingMaze}
          mazeMsg={mazeMsg}
          placeRow={placeRow}
          setPlaceRow={setPlaceRow}
          placeCol={placeCol}
          setPlaceCol={setPlaceCol}
          placeHeading={placeHeading}
          setPlaceHeading={setPlaceHeading}
          placePicked={placePicked}
          setPlacePicked={setPlacePicked}
          onPlaceRobot={handlePlaceRobot}
          placeMsg={placeMsg}
          isPlacing={isPlacing}
        />

        {/* 2. Plain-Language Status Banner */}
        <StatusBanner
          status={friendlyStatus}
          autonomy={autonomy}
          robotCell={robotCell}
          poseKnown={poseEverSeen}
          selectedCell={selectedCell}
          autonomyError={autonomyError}
          telemetryFreshness={telemetryFreshness}
        />
        <WhyFeed decisions={autonomy.decisions} scanRunning={autonomy.mode === 'SCAN' && autonomy.stage === 'SCANNING'} />
        <div data-testid="sentinel-alerts" aria-live="polite" style={{ display: 'flex', flexWrap: 'wrap', gap: 8 }}>
          {sentinel.alerts.map(alert => {
            const labels = { stall: t('sentinel.stall'), 'battery-sag': t('sentinel.batterySag'), 'sonar-glitch': t('sentinel.sonarGlitch'), link: t('sentinel.link') };
            return <button
              key={alert.kind}
              data-testid={`sentinel-chip-${alert.kind}`}
              type="button"
              title={t('sentinel.dismissTitle', { message: alert.message })}
              aria-label={t('sentinel.dismissLabel', { label: labels[alert.kind], age: alert.ageSeconds })}
              onClick={() => sentinel.dismiss(alert.kind)}
              style={{ display: 'inline-flex', alignItems: 'center', gap: 8, border: '1px solid var(--color-warning)', borderRadius: 'var(--radius-pill, 999px)', padding: '6px 10px', background: 'var(--color-warning-bg)', color: 'var(--color-text-main)', fontSize: 12, fontWeight: 700, cursor: 'pointer' }}
            >
              <span>{labels[alert.kind]}</span><span style={{ color: 'var(--color-text-muted)', fontWeight: 500 }}>{alert.ageSeconds < 2 ? t('sentinel.justNow') : t('sentinel.secondsAgo', { n: alert.ageSeconds })}</span><span aria-hidden="true">×</span>
            </button>;
          })}
        </div>

        {/* 3. Mode Cards */}
        <ModeCards
          currentMode={autonomy.mode}
          stage={autonomy.stage}
          isReady={carPlaced || telemetry.state === 'ARMED'}
          canCommand={canCommand}
          selectedCell={selectedCell}
          goalCell={autonomy.goal}
          scan={autonomy.scan}
          onEscape={handleEscape}
          onManual={handleManual}
          onAutonomousGo={handleAutonomousGo}
          onScanStart={handleScanStart}
          onScanStop={handleScanStop}
          pendingMode={pendingMode}
          modeSwitchNotice={modeSwitchNotice}
        />

        {/* 4. Interactive Map & Teleoperation Controls */}
        <div className="cockpit-map-layout">
          {/* 2D Canvas Map Card */}
          <div
            style={{
              display: 'flex',
              flexDirection: 'column',
              gap: 10,
              backgroundColor: 'var(--color-bg-surface)',
              border: '1px solid var(--color-border)',
              borderRadius: 'var(--radius-md)',
              padding: 14,
              overflow: 'hidden',
            }}
          >
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: 6 }}>
              <div style={{ display: 'flex', alignItems: 'center', flexWrap: 'wrap', gap: 8 }}>
                <span style={{ fontSize: 14, fontWeight: 700, color: 'var(--color-text-main)' }}>
                  {t('map.title')}
                </span>
                <span
                  data-testid="maze-map-count"
                  style={{ fontSize: 11, color: 'var(--color-text-dim)', fontFamily: 'var(--font-family-mono)' }}
                >
                  {t('map.occupied', { n: mapData?.stats?.occupied_cells ?? 0 })}
                </span>
              </div>
              <span style={{ fontSize: 12, color: 'var(--color-text-muted)' }}>
                {t('map.selectTarget')}
              </span>
            </div>

            {/* Defect 5: toolbar buttons styled via .map-toolbar-button (theme tokens). */}
            <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
              <button data-testid="view-3d-toggle" className="map-toolbar-button" aria-pressed={view3d} onClick={() => { setView3d(v => !v); setOpened3d(true); }}>{view3d ? t('map.view2d') : t('map.view3d')}</button>
              <button data-testid="export-png" className="map-toolbar-button" onClick={() => { if (canvasRef.current) downloadMapPng(canvasRef.current); }}>{t('map.exportPng')}</button>
              <button data-testid="export-json" className="map-toolbar-button" onClick={() => downloadMapJson(mapExportPayload({ rows: mazeDims.rows, cols: mazeDims.cols, cell_pitch_m: mazeDims.cell, walls: mapData, pose: robotCell, scan: autonomy.scan }))}>{t('map.exportJson')}</button>
              <button data-testid="timelapse-live" className="map-toolbar-button" onClick={() => { setPlayingHistory(false); setHistoryIndex(-1); }}>{t('map.live')}</button>
              <button data-testid="timelapse-play" className="map-toolbar-button" onClick={() => setPlayingHistory(v => !v)}>{playingHistory ? t('map.pause') : t('map.play')}</button>
              <input data-testid="timelapse-slider" aria-label={t('map.timelapseLabel')} type="range" min={-1} max={Math.max(-1, scanHistoryRef.current.entries.length - 1 + historyVersion * 0)} value={historyIndex} onChange={e => { setPlayingHistory(false); setHistoryIndex(Number(e.target.value)); }} />
            </div>

            <div
              style={{
                position: 'relative',
                width: '100%',
                display: view3d ? 'none' : 'flex',
                backgroundColor: 'var(--color-bg-base)',
                borderRadius: 'var(--radius-sm)',
                border: '1px solid var(--color-border-subtle)',
                justifyContent: 'center',
                alignItems: 'center',
                overflow: 'hidden',
              }}
            >
              <canvas
                ref={canvasRef}
                data-testid="maze-map"
                width={mapView.width}
                height={mapView.height}
                data-map-left={mapView.left}
                data-map-bottom={mapView.bottom}
                data-map-cell-px={mapView.cell}
                onClick={handleCanvasClick}
                style={{
                  width: '100%',
                  maxWidth: Math.min(700, 620 * mapView.width / mapView.height),
                  height: 'auto',
                  display: 'block',
                  cursor: 'crosshair',
                }}
              />

              {/* Wavefront Heatmap Legend Overlay */}
              {showHeatmap && (
                <div
                  data-testid="heatmap-legend"
                  style={{
                    position: 'absolute',
                    top: 10,
                    right: 10,
                    backgroundColor: 'rgba(17, 24, 39, 0.9)',
                    padding: '8px 12px',
                    borderRadius: 6,
                    border: '1px solid var(--color-border-subtle)',
                    display: 'flex',
                    flexDirection: 'column',
                    gap: 4,
                    fontSize: 10,
                    fontFamily: 'monospace',
                  }}
                >
                  <span style={{ color: 'var(--color-accent)', fontWeight: 700, display: 'flex', alignItems: 'center', gap: 4 }}>
                    <Layers size={12} /> {t('map.heatmap')}
                  </span>
                  <div
                    style={{
                      width: 140,
                      height: 8,
                      borderRadius: 4,
                      background: 'linear-gradient(to right, #06b6d4, #3b82f6, #8b5cf6, #ec4899)',
                    }}
                  />
                  <div style={{ display: 'flex', justifyContent: 'space-between', color: '#94a3b8' }}>
                    <span>{t('map.heatmapGoal')}</span>
                    <span>{t('map.heatmapHighCost')}</span>
                  </div>
                </div>
              )}

              {/* Ghost Marker Overlay */}
              {racing && ghostCell && (
                <div
                  data-testid="ghost-marker"
                  aria-label={t('map.ghostLabel', { row: ghostCell.row, col: ghostCell.col })}
                  style={{
                    position: 'absolute',
                    left: `${((mapView.left + (ghostCell.col + 0.5) * mapView.cell) / mapView.width) * 100}%`,
                    top: `${((mapView.bottom - (ghostCell.row + 0.5) * mapView.cell) / mapView.height) * 100}%`,
                    transform: 'translate(-50%, -50%)',
                    pointerEvents: 'none',
                    zIndex: 15,
                    display: 'flex',
                    alignItems: 'center',
                    gap: 4,
                    padding: '2px 6px',
                    borderRadius: 4,
                    backgroundColor: 'rgba(56, 189, 248, 0.85)',
                    color: '#ffffff',
                    fontSize: 10,
                    fontWeight: 800,
                    boxShadow: '0 0 8px rgba(56, 189, 248, 0.7)',
                  }}
                  >
                  <span>👻</span> {t('map.ghost')}
                </div>
              )}

              {/* Live Race Split Overlay */}
              {racing && (
                <div
                  style={{
                    position: 'absolute',
                    top: 10,
                    left: 10,
                    backgroundColor: 'rgba(17, 24, 39, 0.9)',
                    padding: '6px 12px',
                    borderRadius: 6,
                    border: '1px solid var(--color-border-subtle)',
                    display: 'flex',
                    alignItems: 'center',
                    gap: 8,
                    fontSize: 12,
                    fontFamily: 'var(--font-family-mono)',
                    zIndex: 15,
                  }}
                >
                  <span style={{ color: '#94a3b8' }}>{t('map.split')}</span>
                  <span
                    data-testid="ghost-split"
                    style={{
                      fontWeight: 800,
                      color: raceSplitMs >= 0 ? '#4ade80' : '#f87171',
                    }}
                  >
                    {raceSplitMs > 0 ? `+${(raceSplitMs / 1000).toFixed(1)}s` : `${(raceSplitMs / 1000).toFixed(1)}s`}
                  </span>
                </div>
              )}
            </div>
            {opened3d && <Suspense fallback={<div style={{ minHeight: 300, color: 'var(--color-text-muted)' }}>{t('map.loading3d')}</div>}>
              <Maze3DView rows={mazeDims.rows} cols={mazeDims.cols} pitchM={mazeDims.cell} walls={mapData} pose={robotCell} visible={view3d} />
            </Suspense>}

            {/* Map Legend */}
              {/* Real maze size chip — mirrors what the canvas grid draws
                  (brain /maze/state -> /api/autonomy -> mazeDims). DOM-readable
                  so tests can prove any-maze sizes (e.g. 5x7) reach the UI. */}
              <div
                data-testid="maze-dims"
                style={{
                  display: 'flex',
                  flexWrap: 'wrap',
                  gap: '4px 12px',
                  color: 'var(--color-text-muted)',
                  fontSize: 12,
                  fontFamily: 'var(--font-family-mono)',
                }}
              >
                {t('map.dims', { rows: mazeDims.rows, cols: mazeDims.cols, cell: mazeDims.cell.toFixed(3) })}
                <span data-testid="maze-robot-cell" style={{ color: !poseEverSeen ? 'var(--color-text-dim)' : robotCell.provisional ? 'var(--color-warning)' : '#86efac' }}>
                  {/* Rework 3 item 1: no pose frame yet => explicit unknown,
                      never the placeholder (0,0) rendered as a position. */}
                  {poseEverSeen
                    ? <>{robotCell.provisional ? t('map.positionEstimated') : t('map.robot')} ({robotCell.row},{robotCell.col}) {robotCell.label}</>
                    : t('map.robotUnknown')}
                </span>
              </div>

            <MapLegend />
          </div>

          {/* Right Column: D-Pad Controls */}
          <div style={{ display: 'flex', flexDirection: 'column', gap: 12 }}>
            <Dpad
              onDrive={sendDrive}
              onForwardHoldChange={setDpadForwardHeld}
              speed={teleopSpeed}
              onSpeedChange={setTeleopSpeed}
              keysActive={keysActive}
              onFocusPage={() => {
                if (canvasRef.current) canvasRef.current.focus();
                window.focus();
              }}
              disabled={!canCommand}
              disabledReason={canCommand ? null : t('modes.offlineReason')}
            />
            <HornButton onHorn={(on) => { void handleHorn(on); }} disabled={!canCommand} />
            <AssistantPanel
              status={{ pose: poseEverSeen ? robotCell : null, coverage: autonomy.scan?.coverage_pct ?? null, batteryPct: telemetry.batteryPct ?? null, lastDecision: autonomy.last_decision }}
              rows={mazeDims.rows}
              cols={mazeDims.cols}
              gatewayBase={gatewayBase}
              agentFrame={agentFrame}
              autonomyMode={autonomy.mode}
              autonomyStage={autonomy.stage}
              onStop={handleEmergencyStop}
              onScan={handleScanStart}
              onEscape={handleEscape}
              onGoto={(row, col) => handleAutonomousGo({ row, col })}
              speakEnabled={announcer.enabled}
              onToggleSpeak={announcer.toggle}
              echoSoundEnabled={echoSound.enabled}
              echoSoundAvailable={echoSound.available}
              onToggleEchoSound={echoSound.toggle}
            />
            <GhostPanel
              bestRobotRun={bestRobotRun}
              runs={ghostRuns}
              racing={racing}
              raceElapsedMs={raceElapsedMs}
              splitMs={raceSplitMs}
              lastRaceResult={lastRaceResult}
              onStartRace={handleStartRace}
              onCancelRace={handleCancelRace}
              robotCell={robotCell}
            />
            {(blockedNoticeLive || manualBlockNotice) && (
              <div
                data-testid={blockedNoticeLive ? 'manual-blocked-live' : 'manual-block-notice'}
                style={{
                  fontSize: 12,
                  fontWeight: 600,
                  color: 'var(--color-warning, #d19a0a)',
                  backgroundColor: 'var(--color-bg-card, #1a2233)',
                  border: '1px solid var(--color-border-subtle, #2a3550)',
                  borderRadius: 8,
                  padding: '8px 10px',
                }}
              >
                {blockedNoticeLive ?? manualBlockNotice}
              </div>
            )}
          </div>
        </div>

        {/* 5. Advanced Controls & Engineering Section (MICROMOUSE hidden safely here) */}
        <AdvancedDrawer
          showHeatmap={showHeatmap}
          setShowHeatmap={setShowHeatmap}
          source={source}
          onModeToggle={handleModeToggle}
          mazeActive={mazeActive}
          mazeAlgo={mazeAlgo}
          setMazeAlgo={setMazeAlgo}
          mazeStage={mazeStage}
          onMazeToggle={handleMazeToggle}
          onMazeSolve={handleMazeSolve}
          leaseRemainingMs={leaseRemainingMs}
          onAcquireLease={() => acquireLease(2000)}
          onReleaseLease={releaseLease}
          telemetry={telemetry}
          isWheelSlip={isWheelSlip}
        />
      </main>


      {/* 7. Mobile Sticky Bottom Bar (Always Accessible on Phone) */}
      <div
        className="mobile-show"
        style={{
          display: 'none',
          position: 'fixed',
          bottom: 0,
          left: 0,
          right: 0,
          zIndex: 999,
          backgroundColor: 'var(--color-bg-surface)',
          borderTop: '1.5px solid var(--color-danger-border)',
          padding: '8px 16px',
          alignItems: 'center',
          justifyContent: 'space-between',
          gap: 12,
          boxShadow: '0 -4px 12px rgba(0,0,0,0.5)',
        }}
      >
        <div style={{ display: 'flex', flexDirection: 'column', gap: 2 }}>
          <span style={{ fontSize: 11, fontWeight: 700, color: 'var(--color-text-main)' }}>
            {t('mobileBar.title')}
          </span>
          <span style={{ fontSize: 10, color: 'var(--color-text-dim)' }}>
            {t('mobileBar.hint')}
          </span>
        </div>
        <button
          data-testid="btn-estop-mobile"
          onClick={handleEmergencyStop}
          style={{
            flex: 1,
            maxWidth: 180,
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            gap: 6,
            padding: '10px 16px',
            borderRadius: 'var(--radius-sm)',
            fontSize: 14,
            fontWeight: 800,
            backgroundColor: 'var(--color-danger)',
            color: '#ffffff',
            border: 'none',
            cursor: 'pointer',
            minHeight: 44,
          }}
        >
          <AlertOctagon size={18} />
          <EstopLabel />
        </button>
      </div>
    </div>
    </I18nContext.Provider>
  );
}
