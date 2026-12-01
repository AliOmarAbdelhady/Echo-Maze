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
- `POST /api/arm` -> `api.postArm(gatewayBase)`
- `POST /api/disarm` -> `api.postDisarm(gatewayBase)`
- `POST /api/estop` -> `api.postEstop(gatewayBase)`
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

## 4. E-STOP Recovery Flow (`recoverFlow.ts`)
Three-step confirmed state machine:
1. **DISARM**:
   - `executeDisarmStep(gatewayBase, callbacks)`:
   - Posts `/api/disarm` and polls `/api/status` until 2 consecutive polls confirm `DISARMED`.
   - Transitions to step `ASK_POSITION`.
2. **ASK_POSITION**:
   - Prefill vs Stale-Belief Guard:
     - When `poseKnown !== false`: UI prefills row, col, and heading with robot's last known pose.
     - When `poseKnown === false` (brain reports `pose_known: false` after manual driving): NO prefill is provided. Displays notice: `"Position unknown after manual driving: enter where the car really is"`. Inputs open empty (`recover-row-empty`, `recover-col-empty`) and confirm is disabled until user enters coordinates or clicks simulator position.
   - UI calls `api.fetchSimPose(gatewayBase)`: if `simPose.available` is true, displays "Use simulator position". Clicking it populates fields, enables confirm, and places without mismatch confirmation.
   - Mismatch detection: `isCellMismatch(row, col, lastKnownRow, lastKnownCol)` triggers explicit confirmation only when `poseKnown` is true and entered cell differs by >= 1 cell.
3. **REPLACE & ARM**:
   - `executePlacementAndArm({ gatewayBase, row, col, heading, onStepChange, onStatusMsg, onErrorMsg, onRecoverSuccess })`:
   - Step 2: Posts `/api/brain/realign` with entered coordinates.
   - Step 3: Bounded ARM retry up to 5 attempts. Each attempt posts `/api/arm` and waits for confirmed `ARMED` state. If rejected, waits for confirmed `DISARMED` before next attempt.
   - On completion: calls `onRecoverSuccess()` and sets step to `DONE`.

---

## 5. Place Robot Step (`placeRobot.ts`)
- Pre-ARM placement for initial startup or realignment.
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
| `GuidedStepper` | `telemetry.state === 'ARMED'`, `hasPlacedRobot`, `autonomy.mode`, `autonomy.stage`, `placeRobot(r, c, h)`, `armToggle()` |
| `ModeCards` | `autonomy.mode`, `autonomy.stage`, `autonomy.scan`, `telemetry.state === 'ARMED'`, `selectedCell`, `escape()`, `manual()`, `autonomousGo(selectedCell)`, `scanStart()`, `scanStop()` |
| `Dpad` | `driveHold(dir)`, `driveRelease()`, `driveTap(dir)`, `teleopSpeed`, `setTeleopSpeed`, `keysActive` |
| `RecoverModal` | `RecoverStep`, `executeDisarmStep`, `executePlacementAndArm`, `isCellMismatch`, `api.fetchSimPose`, `robotCell` |
| `Map2D` | `mapData`, `mazeDims`, `robotCell`, `selectedCell`, `setSelectedCell`, `visitedCells` |
| `AdvancedDrawer` | `api.postMazeToggle`, `api.postMazeSolve`, `api.postModeToggle`, `telemetry` diagnostics (ticks, PWM, fault mask, traction) |
