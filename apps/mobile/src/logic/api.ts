import type {
  GridCell,
  MapData,
  MazeAlgorithm,
  MazeConfig,
  SimPoseInfo,
  TeleopLease,
  ScanProgress,
} from './types';

export class ApiError extends Error {
  readonly status: number;
  readonly detail: string;
  readonly endpoint: string;

  constructor(status: number, detail: string, endpoint: string) {
    super(detail || `HTTP ${status} on ${endpoint}`);
    this.name = 'ApiError';
    this.status = status;
    this.detail = detail;
    this.endpoint = endpoint;
  }
}

export interface StatusResponse {
  robot_state?: string;
  state?: string;
  fault_mask?: number;
  fault_reason?: string;
  valid?: boolean;
  battery_mv?: number;
  battery_pct?: number;
  ticks_l?: number;
  ticks_r?: number;
  range_mm?: number;
  left_range_mm?: number;
  right_range_mm?: number;
  pwm_l?: number;
  pwm_r?: number;
  pwm_source?: 'firmware_applied' | 'requested';
  manual_blocked?: string;
  wheel_slip?: boolean;
  x?: number;
  y?: number;
  theta?: number;
  pose?: {
    row: number;
    col: number;
    heading: number;
    heading_label?: string;
    inside_maze?: boolean;
    pose_known?: boolean;
  };
  pose_known?: boolean;
}

export interface AutonomyResponse {
  mode?: string;
  stage?: string;
  fault_reason?: string;
  goal?: GridCell | null;
  exit?: { row?: number; col?: number; side?: string; [key: string]: unknown } | null;
  pose?: {
    row: number;
    col: number;
    heading: number;
    heading_label?: string;
    inside_maze?: boolean;
    pose_known?: boolean;
    pose_provisional?: boolean;
    x?: number;
    y?: number;
    theta?: number;
  };
  pose_known?: boolean;
  maze?: {
    rows: number;
    cols: number;
    cell_size_m: number;
    cell_pitch_m: number;
  };
  diagnostics?: Record<string, number | boolean | string | null>;
  scan?: ScanProgress | null;
  scan_path?: GridCell[] | null;
  decisions?: Array<{ seq: number; t_ms: number; action: string; why: string }>;
  last_decision?: { why?: string; [key: string]: unknown } | null;
  maze_parts?: unknown;
}

export interface ActionResult {
  status?: string;
  message?: string;
  detail?: string;
}

export interface HornResponse {
  status?: string;
  horn?: boolean;
  message?: string;
}

export interface RealignParams {
  start_row: number;
  start_col: number;
  start_heading: number;
}

export interface AutonomyStartParams {
  mode: 'ESCAPE' | 'MANUAL' | 'A_TO_B' | 'SCAN' | string;
  goal_cell?: GridCell;
}

export interface TeleopAcquireParams {
  client_id: string;
  duration_ms: number;
}

export interface TeleopAcquireResponse {
  granted: boolean;
  lease?: TeleopLease;
  detail?: string;
}

export interface TeleopReleaseParams {
  client_id: string;
}

export interface TeleopDriveParams {
  client_id: string;
  seq: number;
  vx: number;
  wz: number;
  ttl_ms: number;
}

export interface MazeToggleParams {
  algorithm: MazeAlgorithm | string;
  active: boolean;
}

export interface MazeSolveParams {
  algorithm: MazeAlgorithm | string;
}

async function request<T>(
  url: string,
  options?: RequestInit,
  fetchFn: typeof fetch = fetch,
): Promise<T> {
  let res: Response;
  try {
    res = await fetchFn(url, options);
  } catch (err: any) {
    throw new ApiError(0, err?.message || 'Network request failed', url);
  }

  let data: any = {};
  try {
    data = await res.json();
  } catch {
    data = {};
  }

  if (!res.ok) {
    const detail =
      typeof data.detail === 'string'
        ? data.detail
        : typeof data.message === 'string'
        ? data.message
        : `Request failed (HTTP ${res.status})`;
    throw new ApiError(res.status, detail, url);
  }

  return data as T;
}

export const api = {
  fetchStatus(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<StatusResponse> {
    return request<StatusResponse>(`${gatewayBase}/api/status`, { method: 'GET' }, fetchFn);
  },

  fetchSimPose(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<SimPoseInfo> {
    return request<SimPoseInfo>(`${gatewayBase}/api/sim/pose`, { method: 'GET' }, fetchFn);
  },

  postArm(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<ActionResult> {
    return request<ActionResult>(`${gatewayBase}/api/arm`, { method: 'POST' }, fetchFn);
  },

  postDisarm(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<ActionResult> {
    return request<ActionResult>(`${gatewayBase}/api/disarm`, { method: 'POST' }, fetchFn);
  },

  getMazeConfig(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<MazeConfig> {
    return request<MazeConfig>(`${gatewayBase}/api/maze/config`, { method: 'GET' }, fetchFn);
  },

  postMazeConfig(gatewayBase: string, config: MazeConfig, fetchFn: typeof fetch = fetch): Promise<MazeConfig> {
    return request<MazeConfig>(
      `${gatewayBase}/api/maze/config`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ rows: config.rows, cols: config.cols, inner_mm: config.inner_mm, wall_mm: config.wall_mm }),
      },
      fetchFn,
    );
  },

  postEstop(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<ActionResult> {
    return request<ActionResult>(`${gatewayBase}/api/estop`, { method: 'POST' }, fetchFn);
  },

  /** Horn (hold-to-sound): on=true at press and every 150 ms while held, on=false at release. */
  postHorn(gatewayBase: string, on: boolean, fetchFn: typeof fetch = fetch): Promise<HornResponse> {
    return request<HornResponse>(
      `${gatewayBase}/api/horn`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ on }),
      },
      fetchFn,
    );
  },

  postRealign(
    gatewayBase: string,
    params: RealignParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<ActionResult> {
    return request<ActionResult>(
      `${gatewayBase}/api/brain/realign`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  fetchAutonomy(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<AutonomyResponse> {
    return request<AutonomyResponse>(`${gatewayBase}/api/autonomy`, { method: 'GET' }, fetchFn);
  },

  postAutonomyStart(
    gatewayBase: string,
    params: AutonomyStartParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<AutonomyResponse> {
    return request<AutonomyResponse>(
      `${gatewayBase}/api/autonomy/start`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  postAutonomyStop(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<AutonomyResponse> {
    return request<AutonomyResponse>(`${gatewayBase}/api/autonomy/stop`, { method: 'POST' }, fetchFn);
  },

  fetchMap(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<MapData> {
    return request<MapData>(`${gatewayBase}/api/map`, { method: 'GET' }, fetchFn);
  },

  fetchHeatmap(gatewayBase: string, fetchFn: typeof fetch = fetch): Promise<any> {
    return request<any>(`${gatewayBase}/api/maze/heatmap`, { method: 'GET' }, fetchFn);
  },

  postTeleopAcquire(
    gatewayBase: string,
    params: TeleopAcquireParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<TeleopAcquireResponse> {
    return request<TeleopAcquireResponse>(
      `${gatewayBase}/api/teleop/acquire`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  postTeleopRelease(
    gatewayBase: string,
    params: TeleopReleaseParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<ActionResult> {
    return request<ActionResult>(
      `${gatewayBase}/api/teleop/release`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  postTeleopDrive(
    gatewayBase: string,
    params: TeleopDriveParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<ActionResult> {
    return request<ActionResult>(
      `${gatewayBase}/ws/teleop`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  postModeToggle(
    gatewayBase: string,
    fetchFn: typeof fetch = fetch,
  ): Promise<{ source: string }> {
    return request<{ source: string }>(
      `${gatewayBase}/api/mode/toggle`,
      { method: 'POST' },
      fetchFn,
    );
  },

  postMazeToggle(
    gatewayBase: string,
    params: MazeToggleParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<ActionResult> {
    return request<ActionResult>(
      `${gatewayBase}/ws/maze`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  postMazeSolve(
    gatewayBase: string,
    params: MazeSolveParams,
    fetchFn: typeof fetch = fetch,
  ): Promise<ActionResult> {
    return request<ActionResult>(
      `${gatewayBase}/api/maze/solve`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  /** Echo agent: one turn (stop fast path -> parser -> LLM tool loop). */
  postAssistantTurn(
    gatewayBase: string,
    params: { text: string; locale?: string; client_id?: string },
    fetchFn: typeof fetch = fetch,
  ): Promise<any> {
    return request<any>(
      `${gatewayBase}/api/assistant/turn`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  /** Echo agent: the single confirm/cancel of a pending plan or arm proposal. */
  postAssistantConfirm(
    gatewayBase: string,
    params: { decision: 'confirm' | 'cancel'; token?: string | null; locale?: string; client_id?: string },
    fetchFn: typeof fetch = fetch,
  ): Promise<any> {
    return request<any>(
      `${gatewayBase}/api/assistant/confirm`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params),
      },
      fetchFn,
    );
  },

  /** Echo agent session state (pending cards, tool log) - polled while running. */
  fetchAssistantState(
    gatewayBase: string,
    fetchFn: typeof fetch = fetch,
  ): Promise<{ sessions: Record<string, unknown> }> {
    return request<{ sessions: Record<string, unknown> }>(
      `${gatewayBase}/api/assistant/state`,
      { method: 'GET' },
      fetchFn,
    );
  },
};
