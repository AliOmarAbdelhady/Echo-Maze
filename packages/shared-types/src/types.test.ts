import test from 'node:test';
import assert from 'node:assert';
import {
  FAULT_COMMAND_TIMEOUT,
  FAULT_SONAR_STALE,
  FAULT_OBSTACLE_INHIBIT,
  FAULT_CONTROLLER,
} from './index.js';
import type {
  TelemetryData,
  TeleopCommand,
  OccupancyGridData,
  WaypointGoal,
  WaypointStatus,
  MazeAlgorithm,
  MazeState,
  MazeStatus,
  TransportSource,
  GatewayStatus,
  DecodedFaults,
  ControlLease,
} from './index.js';

test('shared types contract: TelemetryData structure', () => {
  const telem: TelemetryData = {
    ms: 12345,
    ack: 1,
    state: 'ARMED',
    ticksL: 350,
    ticksR: 355,
    rangeMm: 420,
    valid: true,
    fault: 0,
    pwmL: 120,
    pwmR: 120,
    batteryMv: 7850,
    x: 1.25,
    y: 0.85,
    theta: 0.15,
  };
  assert.strictEqual(telem.state, 'ARMED');
  assert.strictEqual(telem.rangeMm, 420);
  assert.strictEqual(telem.ticksL, 350);
});

test('shared types contract: TeleopCommand structure', () => {
  const teleop: TeleopCommand = {
    vx: 0.25,
    wz: -0.5,
    mode: 'PWM',
  };
  assert.strictEqual(teleop.vx, 0.25);
  assert.strictEqual(teleop.wz, -0.5);
});

test('shared types contract: OccupancyGridData structure', () => {
  const grid: OccupancyGridData = {
    width: 10,
    height: 10,
    resolution: 0.05,
    origin: { x: 0, y: 0, theta: 0 },
    data: new Array(100).fill(0),
  };
  assert.strictEqual(grid.width, 10);
  assert.strictEqual(grid.data.length, 100);
});

test('shared types contract: WaypointGoal & Status', () => {
  const goal: WaypointGoal = {
    id: 'goal_123',
    x: 2.0,
    y: 1.5,
    theta: 1.57,
  };
  const status: WaypointStatus = {
    id: 'goal_123',
    status: 'ACTIVE',
    distanceRemainingM: 1.1,
    etaSeconds: 4.5,
  };
  assert.strictEqual(goal.id, status.id);
  assert.strictEqual(status.status, 'ACTIVE');
});

test('shared types contract: MazeStatus and Algorithms', () => {
  const algos: MazeAlgorithm[] = ['WALL_LEFT', 'WALL_RIGHT', 'PLEDGE', 'FLOOD_FILL'];
  assert.strictEqual(algos.length, 4);

  const maze: MazeStatus = {
    algorithm: 'PLEDGE',
    state: 'FOLLOWING_WALL',
    turnsCount: 3,
    netTurnDegrees: 270,
    exploredPercent: 42.5,
    active: true,
  };
  assert.strictEqual(maze.active, true);
  assert.strictEqual(maze.algorithm, 'PLEDGE');
});

test('shared types contract: GatewayStatus structure', () => {
  const gw: GatewayStatus = {
    source: 'SIMULATION',
    port: '127.0.0.1:4000',
    baudRate: 115200,
    connected: true,
    rosConnected: false,
    telemetryRateHz: 20,
  };
  assert.strictEqual(gw.source, 'SIMULATION');
  assert.strictEqual(gw.connected, true);
});

test('shared types contract: fault bit constants & DecodedFaults', () => {
  assert.strictEqual(FAULT_COMMAND_TIMEOUT, 0x01);
  assert.strictEqual(FAULT_SONAR_STALE, 0x02);
  assert.strictEqual(FAULT_OBSTACLE_INHIBIT, 0x04);
  assert.strictEqual(FAULT_CONTROLLER, 0x08);

  const faults: DecodedFaults = {
    commandTimeout: true,
    sonarStale: false,
    obstacleInhibit: false,
    controllerFault: false,
    hasFault: true,
    raw: 1,
  };
  assert.strictEqual(faults.commandTimeout, true);
  assert.strictEqual(faults.hasFault, true);
});

test('shared types contract: ControlLease structure', () => {
  const lease: ControlLease = {
    clientId: 'client_mobile_01',
    expiresAtMs: 1731420000000,
    active: true,
  };
  assert.strictEqual(lease.clientId, 'client_mobile_01');
  assert.strictEqual(lease.active, true);
});
