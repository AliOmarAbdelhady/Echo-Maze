import type { TelemetryData } from '@rc-car/shared-types';
import type { BannerSeverity, FaultWording, FriendlyStatus, StatusInput, ScanProgress } from './statusMapping';

export type { TelemetryData, BannerSeverity, FaultWording, FriendlyStatus, StatusInput, ScanProgress };

export type RobotState = 'DISARMED' | 'ARMED' | 'FAULT_ESTOP' | 'FAULT' | string;

export type AutonomyMode = 'MANUAL' | 'ESCAPE' | 'A_TO_B' | 'SCAN' | string;

export type AutonomyStage =
  | 'IDLE'
  | 'RECONNECTING'
  | 'EXPLORING'
  | 'TRACKING_PATH'
  | 'NAVIGATING'
  | 'CONFIRMING_EXIT'
  | 'ESCAPING'
  | 'ESCAPED'
  | 'ARRIVED'
  | 'SPEED_RUN'
  | 'SOLVED'
  | 'COMPLETED'
  | 'SCANNING'
  | 'SCAN_STOPPING'
  | 'SCAN_PAUSED'
  | 'SCAN_COMPLETE'
  | 'SCAN_INCOMPLETE'
  | 'FAULT'
  | string;

export interface GridCell {
  row: number;
  col: number;
}

export interface RobotPose {
  row: number;
  col: number;
  heading: number;
  label?: string;
  inside?: boolean;
  pose_known?: boolean;
}

/** Owner maze (GET/POST /api/maze/config): the brain, the car and both apps use these numbers. */
export interface MazeConfig {
  rows: number;
  cols: number;
  inner_mm: number;
  wall_mm: number;
  pitch_mm?: number;
}

export interface MazeDimensions {
  rows: number;
  cols: number;
  cell: number;
}

export interface SimPoseInfo {
  available: boolean;
  row?: number;
  col?: number;
  heading?: number;
  heading_label?: string;
  reason?: string;
}

export type RecoverStep =
  | 'IDLE'
  | 'DISARMING'
  | 'ASK_POSITION'
  | 'PLACING'
  | 'ARMING'
  | 'DONE'
  | 'ERROR';

export interface TeleopLease {
  expires_at_ms: number;
  client_id?: string;
  duration_ms?: number;
}

export interface MapData {
  width: number;
  height: number;
  resolution?: number;
  origin?: {
    x: number;
    y: number;
    yaw?: number;
  };
  data: number[];
  occupied_cells?: Array<{ x: number; y: number }>;
  stats?: {
    total_cells?: number;
    free_cells?: number;
    occupied_cells?: number;
    unknown_cells?: number;
  };
}

export type MazeAlgorithm = 'FLOOD_FILL' | 'PLEDGE' | 'WALL_LEFT' | 'WALL_RIGHT';

export interface AutonomyState {
  mode: AutonomyMode;
  stage: AutonomyStage;
  faultReason: string;
  goal: GridCell | null;
  scan?: ScanProgress | null;
}

export type RequestedMode = 'ESCAPE' | 'A_TO_B' | 'MANUAL' | 'SCAN';
