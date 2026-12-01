/**
 * RC Car Universal TypeScript Contracts & Message Schemas
 */

export type ControllerState = 'DISARMED' | 'ARMED' | 'FAULT';

export const FAULT_COMMAND_TIMEOUT = 1 << 0; // 0x01: 300ms motion lease expired
export const FAULT_SONAR_STALE = 1 << 1;     // 0x02: invalid/stale required front sonar
export const FAULT_OBSTACLE_INHIBIT = 1 << 2;// 0x04: forward obstacle stop (<150mm)
export const FAULT_CONTROLLER = 1 << 3;      // 0x08: nonrecoverable controller fault

export interface DecodedFaults {
  commandTimeout: boolean;
  sonarStale: boolean;
  obstacleInhibit: boolean;
  controllerFault: boolean;
  hasFault: boolean;
  raw: number;
}

export interface ControlLease {
  clientId: string;
  expiresAtMs: number;
  active: boolean;
}

export interface ControlLeaseAcquireRequest {
  clientId: string;
  durationMs?: number;
}

export interface ControlLeaseAcquireResponse {
  granted: boolean;
  lease?: ControlLease;
  currentOwner?: string;
}

export interface TelemetryData {
  ms: number;
  ack: number;
  state: ControllerState;
  ticksL: number;
  ticksR: number;
  rangeMm: number;
  leftRangeMm?: number;
  rightRangeMm?: number;
  valid: boolean;
  fault: number;
  pwmL: number;
  pwmR: number;
  /** 'firmware_applied' = pwmL/pwmR are what the motors actually do (bridge
   *  /manual_wheels); 'requested' = fallback for pre-2026-11-18 bridges. */
  pwmSource?: 'firmware_applied' | 'requested';
  /** Why forward does nothing while a forward command is held: 'refused'
   *  (firmware BAD_STATE) or 'obstacle' (manual sonar gate). Empty = driving. */
  manualBlocked?: string;
  batteryMv?: number;
  batteryPct?: number;
  wheelSlip?: boolean;
  x?: number;
  y?: number;
  theta?: number;
}

export interface TeleopCommand {
  vx: number;       // Linear velocity (-1.0 to 1.0 or m/s)
  wz: number;       // Angular velocity (-1.0 to 1.0 or rad/s)
  mode?: 'PWM' | 'SPEED';
}

export interface OccupancyGridData {
  width: number;
  height: number;
  resolution: number;
  origin: {
    x: number;
    y: number;
    theta: number;
  };
  // -1 unknown, 0 free, 100 occupied
  data: number[];
}

export interface WaypointGoal {
  id: string;
  x: number;
  y: number;
  theta: number;
}

export interface WaypointStatus {
  id: string;
  status: 'PENDING' | 'ACCEPTED' | 'ACTIVE' | 'REACHED' | 'ABORTED';
  distanceRemainingM: number;
  etaSeconds: number;
}

export type MazeAlgorithm = 'WALL_LEFT' | 'WALL_RIGHT' | 'PLEDGE' | 'FLOOD_FILL';

export type MazeState =
  | 'IDLE'
  | 'SEARCHING_WALL'
  | 'FOLLOWING_WALL'
  | 'TURNING_CORNER'
  | 'RECOVERING_DEAD_END'
  | 'EXIT_FOUND'
  | 'FAILED';

export interface MazeStatus {
  algorithm: MazeAlgorithm;
  state: MazeState;
  turnsCount: number;
  netTurnDegrees: number;
  exploredPercent: number;
  active: boolean;
}

export type TransportSource = 'SIMULATION' | 'REAL_HARDWARE';

export interface GatewayStatus {
  source: TransportSource;
  port: string;
  baudRate: number;
  connected: boolean;
  rosConnected: boolean;
  telemetryRateHz: number;
}

export interface HeatmapData {
  width: number;
  height: number;
  resolution: number;
  origin: {
    x: number;
    y: number;
    theta: number;
  };
  max_potential: number;
  data: number[];
}

export interface PathPoint {
  x: number;
  y: number;
}

export interface FrontierTarget {
  x: number;
  y: number;
  size?: number;
  utility?: number;
}
