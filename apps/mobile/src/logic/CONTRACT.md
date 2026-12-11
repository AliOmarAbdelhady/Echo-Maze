# Mobile Logic Contract (apps/mobile/src/logic)

This contract defines the stable TypeScript interfaces, functions, API clients, and React hooks exported by `MOBILE-LOGIC` for consumption by `MOBILE-UI` (`apps/mobile/src/components/**` and `App.tsx`).

All exports are available via:
```ts
import {
  // Types
  RobotState,
  AutonomyMode,
  AutonomyStage,
  GridCell,
  RobotPose,
  MazeDimensions,
  FriendlyStatus,
  BannerSeverity,
  SimPoseInfo,
  RecoverStep,
  TeleopLease,
  MapData,
  MazeAlgorithm,
  TelemetryData,

  // API Client
  api,
  ApiError,

  // Status & Fault Mapping (1:1 with Web)
  getFriendlyStatus,
  describeFaultReason,

  // Recovery Workflow
  STATUS_POLL_MS,
  STATE_CONFIRM_TIMEOUT_MS,
  ARM_MAX_ATTEMPTS,
  waitForRobotState,
  isCellMismatch,
  executeDisarmStep,
  executePlacementAndArm,

  // Place Robot
  validatePlacement,
  executePlaceRobot,
  HEADING_LABELS,
  HEADING_CARDINALS,

  // Teleoperation & D-Pad
  MANUAL_BLOCK_RANGE_MM,
  DEFAULT_TURN_GAIN,
  computeDrive,
  checkManualBlock,
  TeleopController,

  // Main React Hook
  useRobot,
  calculateBatterySoc,
  ASYNC_STORAGE_HOST_KEY,
  DEFAULT_HOST,
} from './src/logic';
```

---

## 1. Core Domain Types

```ts
export type RobotState = 'DISARMED' | 'ARMED' | 'FAULT_ESTOP' | 'FAULT' | string;

export type AutonomyMode = 'MANUAL' | 'ESCAPE' | 'A_TO_B' | 'SCAN' | string;

export type AutonomyStage =
  | 'IDLE'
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

export interface ScanProgress {
  coverage_pct: number;
  frontier_count: number;
  reachable_cells: number;
  surveyed_cells: number;
  known_edges: number;
  wall_edges: number;
  unreachable_cells?: number | null;
  unreachable_edges?: number | null;
  reason?: string | null;
}

export interface GridCell {
  row: number;
  col: number;
}

export interface RobotPose {
  row: number;
  col: number;
  heading: number; // 0: North, 1: East, 2: South, 3: West
  label?: string;  // 'N' | 'E' | 'S' | 'W'
  inside?: boolean;
  pose_known?: boolean;
}

export interface MazeDimensions {
  rows: number;
  cols: number;
  cell: number; // meters per cell (default 0.35)
}

export type BannerSeverity = 'info' | 'success' | 'warning' | 'danger';

export interface FriendlyStatus {
  severity: BannerSeverity;
  headline: string;
  description: string;
  nextAction: string;
  requiresRecover: boolean;
  isEstopLatched: boolean;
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
```

---

## 2. API Layer (`api.ts`)

Every HTTP/WS endpoint mirrors the web client (`apps/web`):
- `GET /api/status` -> `api.fetchStatus(gatewayBase)`
- `GET /api/sim/pose` -> `api.fetchSimPose(gatewayBase)`
- `POST /api/arm` / `POST /api/disarm` -> `api.postArm` / `api.postDisarm` (kept for tools; the UI has no ARM/DISARM
  buttons since 2026-12-09: `/api/autonomy/start` arms the car, `/api/brain/realign` stops and disarms it)
- `GET /api/maze/config` -> `api.getMazeConfig(gatewayBase)`; `POST /api/maze/config` -> `api.postMazeConfig(gatewayBase,
  { rows, cols, inner_mm, wall_mm })` (the brain validates: 2-16 cells, 300-600 mm inside, 3-50 mm wall)
- `POST /api/estop` -> `api.postEstop(gatewayBase)`
- `POST /api/horn` -> `api.postHorn(gatewayBase, on)` (hold-to-sound: `on: true` at press and every 150 ms while held,
  `on: false` at release; the firmware silences it by itself 400 ms after the last `true`)
- `POST /api/brain/realign` -> `api.postRealign(gatewayBase, { start_row, start_col, start_heading })`
- `GET /api/autonomy` -> `api.fetchAutonomy(gatewayBase)`
- `POST /api/autonomy/start` -> `api.postAutonomyStart(gatewayBase, { mode, goal_cell })` (supports mode: 'SCAN')
- `POST /api/autonomy/stop` -> `api.postAutonomyStop(gatewayBase)` (stops active scan and pauses safely)
- `GET /api/map` -> `api.fetchMap(gatewayBase)`
- `POST /api/teleop/acquire` -> `api.postTeleopAcquire(gatewayBase, { client_id, duration_ms })`
- `POST /api/teleop/release` -> `api.postTeleopRelease(gatewayBase, { client_id })`
- `POST /ws/teleop` -> `api.postTeleopDrive(gatewayBase, { client_id, seq, vx, wz, ttl_ms })`
- `POST /api/mode/toggle` -> `api.postModeToggle(gatewayBase)`
- `POST /ws/maze` -> `api.postMazeToggle(gatewayBase, { algorithm, active })`
- `POST /api/maze/solve` -> `api.postMazeSolve(gatewayBase, { algorithm })`

### Error Handling
Calls throw `ApiError`:
- `err.status`: HTTP status code (0 if network failure)
- `err.detail`: Human-readable error message (from backend response `detail` or fallback)
- `err.endpoint`: Target endpoint URL

---

## 3. Status Mapping (`statusMapping.ts`)
1:1 port of `apps/web/src/statusMapping.ts`:
- Ported without modification.
- Fault wordings accurately reflect:
  - `E-STOP latched`
  - `no exit found` ("The robot checked the maze border it could reach and every edge there has a wall, so no way out was found.")
  - `goal unreachable`
  - `link lost`
  - `escape not confirmed`
  - `arrival not confirmed`
  - `pose lost`
  - `position uncertain`
  - `wall refusal` ("Path Blocked")
  - `failed twice` ("Move Failed Twice")
  - `slip` ("Traction Lost")
  - `sonar` ("Sensor Alert")
- Status stages:
  - `ESCAPED`: "Escaped!"
  - `ARRIVED`: "Arrived!"
  - `CONFIRMING_EXIT`: "Checking Exit..."
  - `EXPLORING`: "Exploring Maze..."
  - `TRACKING_PATH` / `NAVIGATING`: "Driving to Target..."
  - `SPEED_RUN`: "Speed Run Active"
  - `SOLVED` / `COMPLETED`: "Maze Solved!"
  - `Forward Blocked`: warning state triggered when mode is MANUAL, keys/hold active, and `manualBlocked` is set ('obstacle' or 'refused'). Beats 'Driving Manually'.

---

## 4. Owner setup (2026-12-09) and gateway discovery
- No ARM/DISARM buttons and no Recover dialog. The setup panel (`GuidedStepper.tsx`, rules in `setupLogic.ts`, the same
  as `apps/web/src/setupLogic.ts`) has: maze size + cell inside + wall (`useRobot().saveMaze`), and an empty grid with no
  walls (north at the top): tap a square to pick it, tap it again to turn the car 90 degrees clockwise, then SET CAR HERE.
- A mission tap arms the car through the gateway. After a link drop during a mission the brain shows the stage
  `RECONNECTING`, re-arms and continues by itself; E-STOP never resumes.
- `discovery.ts`: when the saved host does not answer for 4 s, the app reads its own IPv4 (expo-network), probes the
  /24 for `GET :8080/api/status` (at most once per 30 s) and saves the first EchoMaze gateway it finds. The default
  `echomaze.local` is the CAR's name, not the laptop's, so it is only a first guess.

---

## 5. Place Robot Step (`placeRobot.ts`)
- Placement for initial startup or realignment (the gateway stops and disarms the car first).
- `validatePlacement(row, col, heading, maxRows, maxCols)` verifies integers within grid bounds.
- `executePlaceRobot(gatewayBase, row, col, heading)` dispatches to `/api/brain/realign`.

---

## 6. Teleoperation & D-Pad (`teleop.ts`)
- `DEFAULT_TURN_GAIN = 3` (left = +wz, right = -wz)
- `MANUAL_BLOCK_RANGE_MM = 150`
  - When `vx > 0` and front distance <= 150mm:
    `"Forward is refused: the wall ahead is only ${range} mm away. Turn or reverse to move."`
- `TeleopController`:
  - `startHold(direction, speed)`: begins 100ms repeating loop.
  - `stopHold(isRelease)`: stops hold; sends immediate `(0, 0)` if hold was >= 220ms or >= 2 repeats.
  - `singleTap(direction, speed)`: sends single drive command.
  - Auto-refreshes lease when remaining duration < 600ms.

---

## 7. Integrated React Hook (`useRobot.ts`)
Primary interface for mobile screens:
```ts
const {
  // Connection & Host
  host,
  hostInput,
  setHostInput,
  saveHost,
  connected,
  gatewayBase,

  // Live Telemetry & Autonomy State
  telemetry,
  autonomy,
  mazeDims,
  robotCell,
  visitedCells,
  selectedCell,
  setSelectedCell,
  mapData,
  fetchMap,

  // Place Robot State
  hasPlacedRobot,
  setHasPlacedRobot,
  poseKnown,
  setPoseKnown,

  // Friendly Status Banner (computed automatically)
  friendlyStatus,
  actionError,
  setActionError,
  autonomyError,
  manualBlockNotice,

  // Teleop & D-Pad
  teleopSpeed,
  setTeleopSpeed,
  teleopLease,
  keysActive,
  driveHold,
  driveRelease,
  driveTap,

  // Mode Actions
  emergencyStop,
  armToggle,
  placeRobot,
  escape,
  manual,
  autonomousGo,
  scanStart,
  scanStop,
} = useRobot();
```

---

## 8. UI Component Consumption Reference

| Component | Logic Exports Consumed |
|---|---|
| `StatusBanner` | `friendlyStatus` (`severity`, `headline`, `description`, `nextAction`), `manualBlockNotice`, `actionError`, `autonomyError` |
| `GuidedStepper` | `mazeConfig`, `saveMaze(cfg)`, `mazeDims`, `hasPlacedRobot` / `poseKnown`, `autonomy.stage`, `placeRobot(r, c, h)`, `setupLogic` |
| `ModeCards` | `autonomy.mode`, `autonomy.stage`, `autonomy.scan`, `isReady` (car placed or armed), `selectedCell`, `escape()`, `manual()`, `autonomousGo(selectedCell)`, `scanStart()`, `scanStop()` |
| `Dpad` | `driveHold(dir)`, `driveRelease()`, `driveTap(dir)`, `teleopSpeed`, `setTeleopSpeed`, `keysActive` |
| `Map2D` | `mapData`, `mazeDims`, `robotCell`, `selectedCell`, `setSelectedCell`, `visitedCells` |
| `AdvancedDrawer` | `api.postMazeToggle`, `api.postMazeSolve`, `api.postModeToggle`, `telemetry` diagnostics (ticks, PWM, fault mask, traction) |
