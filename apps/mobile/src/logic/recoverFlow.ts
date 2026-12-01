import { api } from './api';
import type { GridCell, RecoverStep, SimPoseInfo } from './types';

export const STATUS_POLL_MS = 200;
export const STATE_CONFIRM_TIMEOUT_MS = 5000;
export const ARM_MAX_ATTEMPTS = 5;

export async function waitForRobotState(
  gatewayBase: string,
  wanted: string,
  timeoutMs: number = STATE_CONFIRM_TIMEOUT_MS,
  pollMs: number = STATUS_POLL_MS,
  fetchFn: typeof fetch = fetch,
): Promise<void> {
  const deadline = Date.now() + timeoutMs;
  let stable = 0;
  let last = 'unknown';

  while (Date.now() < deadline) {
    try {
      const data = await api.fetchStatus(gatewayBase, fetchFn);
      const state = String(data.robot_state || data.state || 'unknown').toUpperCase();
      last = state;
      if (state === wanted.toUpperCase()) {
        stable += 1;
        if (stable >= 2) return;
      } else {
        stable = 0;
      }
    } catch {
      // transient network error: continue polling
    }
    await new Promise((r) => setTimeout(r, pollMs));
  }

  throw new Error(`the robot did not confirm state ${wanted} in time (last seen: ${last})`);
}

export function isCellMismatch(
  row: number,
  col: number,
  lastKnownRow: number,
  lastKnownCol: number,
): boolean {
  return Math.abs(row - lastKnownRow) + Math.abs(col - lastKnownCol) >= 1;
}

export interface RecoverCallbacks {
  onStepChange?: (step: RecoverStep) => void;
  onStatusMsg?: (msg: string) => void;
  onErrorMsg?: (msg: string) => void;
  onRecoverSuccess?: () => void;
}

export interface RealignAndArmOptions extends RecoverCallbacks {
  gatewayBase: string;
  row: number;
  col: number;
  heading: number;
  maxArmAttempts?: number;
  fetchFn?: typeof fetch;
}

export async function executeDisarmStep(
  gatewayBase: string,
  callbacks?: RecoverCallbacks,
  fetchFn: typeof fetch = fetch,
): Promise<void> {
  callbacks?.onStepChange?.('DISARMING');
  callbacks?.onStatusMsg?.('Step 1 of 3: Disarming motors to clear safety latch...');
  callbacks?.onErrorMsg?.('');

  try {
    await api.postDisarm(gatewayBase, fetchFn);
    callbacks?.onStatusMsg?.('Step 1 of 3: Waiting for the robot to confirm DISARMED...');
    await waitForRobotState(gatewayBase, 'DISARMED', STATE_CONFIRM_TIMEOUT_MS, STATUS_POLL_MS, fetchFn);
    callbacks?.onStepChange?.('ASK_POSITION');
    callbacks?.onStatusMsg?.('Step 1 complete: Disarmed. Where is the robot positioned now?');
  } catch (err: any) {
    const msg = err.message || 'Cannot reach gateway to disarm';
    callbacks?.onErrorMsg?.(msg);
    callbacks?.onStepChange?.('ERROR');
    throw err;
  }
}

export async function executePlacementAndArm(
  options: RealignAndArmOptions,
): Promise<void> {
  const {
    gatewayBase,
    row,
    col,
    heading,
    maxArmAttempts = ARM_MAX_ATTEMPTS,
    fetchFn = fetch,
    onStepChange,
    onStatusMsg,
    onErrorMsg,
    onRecoverSuccess,
  } = options;

  // Step 2: Realign
  onStepChange?.('PLACING');
  onStatusMsg?.(`Step 2 of 3: Placing robot at (${row}, ${col})...`);
  onErrorMsg?.('');

  try {
    await api.postRealign(gatewayBase, { start_row: row, start_col: col, start_heading: heading }, fetchFn);
  } catch (err: any) {
    const msg = err.message || 'Place robot failed';
    onErrorMsg?.(msg);
    onStepChange?.('ERROR');
    throw err;
  }

  // Step 3: Arm with bounded retry
  onStepChange?.('ARMING');
  onStatusMsg?.('Step 3 of 3: Arming motors...');

  let lastErr = '';
  for (let attempt = 1; attempt <= maxArmAttempts; attempt++) {
    try {
      await api.postArm(gatewayBase, fetchFn);
      onStatusMsg?.('Step 3 of 3: Waiting for the robot to confirm ARMED...');
      await waitForRobotState(gatewayBase, 'ARMED', STATE_CONFIRM_TIMEOUT_MS, STATUS_POLL_MS, fetchFn);
      onStepChange?.('DONE');
      onStatusMsg?.('Recovery complete! Motors armed and robot is ready.');
      onRecoverSuccess?.();
      return;
    } catch (err: any) {
      lastErr = err.message || 'ARM request failed';
    }

    if (attempt < maxArmAttempts) {
      onStatusMsg?.(
        `Arm not accepted yet (attempt ${attempt}/${maxArmAttempts}: ${lastErr}). Waiting for the robot, then retrying...`,
      );
      try {
        await waitForRobotState(gatewayBase, 'DISARMED', 2000, STATUS_POLL_MS, fetchFn);
      } catch {
        // Continue retry loop
      }
    }
  }

  const failureMessage =
    `Arm did not succeed after ${maxArmAttempts} attempts. Last error: ${lastErr}. ` +
    'Press Retry Recovery, or press E-STOP then Recover for a fresh latch clear.';
  onErrorMsg?.(failureMessage);
  onStepChange?.('ERROR');
  throw new Error(failureMessage);
}
