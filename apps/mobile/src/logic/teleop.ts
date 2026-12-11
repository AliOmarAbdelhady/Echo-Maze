import { api, ApiError } from './api';
import type { TeleopLease } from './types';

export const MANUAL_BLOCK_RANGE_MM = 150;
export const DEFAULT_TURN_GAIN = 3;
export const TELEOP_TTL_MS = 300;
export const TELEOP_REFRESH_INTERVAL_MS = 100;
export const DEFAULT_LEASE_DURATION_MS = 2000;

export type DpadDirection = 'UP' | 'DOWN' | 'LEFT' | 'RIGHT' | 'STOP';

export function computeDrive(
  direction: DpadDirection,
  speed: number,
  turnGain: number = DEFAULT_TURN_GAIN,
): { vx: number; wz: number } {
  switch (direction) {
    case 'UP':
      return { vx: speed, wz: 0 };
    case 'DOWN':
      return { vx: -speed, wz: 0 };
    case 'LEFT':
      return { vx: 0, wz: speed * turnGain };
    case 'RIGHT':
      return { vx: 0, wz: -speed * turnGain };
    case 'STOP':
    default:
      return { vx: 0, wz: 0 };
  }
}

export function checkManualBlock(
  vx: number,
  frontRangeMm: number,
): { blocked: boolean; notice: string | null } {
  if (vx > 0 && frontRangeMm > 0 && frontRangeMm <= MANUAL_BLOCK_RANGE_MM) {
    return {
      blocked: true,
      notice: `Forward is refused: the wall ahead is only ${Math.round(frontRangeMm)} mm away. Turn or reverse to move.`,
    };
  }
  return { blocked: false, notice: null };
}

export interface TeleopClientOptions {
  gatewayBase: string;
  clientId?: string;
  getRobotState: () => string;
  getFrontRangeMm: () => number;
  onNotice?: (notice: string | null) => void;
  onError?: (err: string) => void;
  fetchFn?: typeof fetch;
}

export class TeleopController {
  private clientId: string;
  private seq = 0;
  private lease: TeleopLease | null = null;
  private timer: any = null;
  private currentDirection: DpadDirection | null = null;
  private pressStartTime = 0;
  private holdCount = 0;

  constructor(private options: TeleopClientOptions) {
    this.clientId = options.clientId || `mobile-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 6)}`;
  }

  getClientId(): string {
    return this.clientId;
  }

  getLease(): TeleopLease | null {
    return this.lease;
  }

  getLeaseRemainingMs(): number {
    if (!this.lease) return 0;
    return Math.max(0, this.lease.expires_at_ms - Date.now());
  }

  async acquireLease(durationMs: number = DEFAULT_LEASE_DURATION_MS): Promise<boolean> {
    try {
      const res = await api.postTeleopAcquire(
        this.options.gatewayBase,
        { client_id: this.clientId, duration_ms: durationMs },
        this.options.fetchFn,
      );
      if (res.granted && res.lease) {
        this.lease = res.lease;
        return true;
      }
      return false;
    } catch (err: any) {
      this.options.onError?.(err?.message || 'Failed to acquire teleop lease');
      return false;
    }
  }

  async releaseLease(): Promise<void> {
    try {
      await api.postTeleopRelease(
        this.options.gatewayBase,
        { client_id: this.clientId },
        this.options.fetchFn,
      );
    } catch {
      // Ignored on release
    } finally {
      this.lease = null;
    }
  }

  // "Latest command wins" mailbox (real car, 2026-12-08): tilt/D-pad call sendDrive every 100 ms without awaiting,
  // and over the car's Wi-Fi an HTTP POST can take longer than that. Parallel POSTs piled up and could arrive out of
  // order (a stale "go" landing after a "stop"). Now at most one drive is in flight; newer calls replace the waiting
  // one, which is sent as soon as the previous answer returns. Stale teleop input is worse than dropped input:
  // https://docs.livekit.io/robotics/teleop/robot/ . The 300 ms TTL still stops the car if the link stalls.
  private inFlight = false;
  private pending: { vx: number; wz: number } | null = null;

  async sendDrive(vx: number, wz: number): Promise<void> {
    if (this.inFlight) {
      this.pending = { vx, wz };
      return;
    }
    this.inFlight = true;
    try {
      await this.sendDriveNow(vx, wz);
    } finally {
      this.inFlight = false;
      const next = this.pending;
      this.pending = null;
      if (next) await this.sendDrive(next.vx, next.wz);
    }
  }

  private async sendDriveNow(vx: number, wz: number): Promise<void> {
    const robotState = (this.options.getRobotState() || '').toUpperCase();
    if (robotState !== 'ARMED') return;

    if (vx !== 0 || wz !== 0) {
      if (!this.lease || this.lease.expires_at_ms - Date.now() < 600) {
        const acquired = await this.acquireLease(DEFAULT_LEASE_DURATION_MS);
        if (!acquired) return;
      }
    }

    const { blocked, notice } = checkManualBlock(vx, this.options.getFrontRangeMm());
    if (blocked && notice) {
      this.options.onNotice?.(notice);
    } else {
      this.options.onNotice?.(null);
    }

    try {
      await api.postTeleopDrive(
        this.options.gatewayBase,
        {
          client_id: this.clientId,
          seq: this.seq++,
          vx,
          wz,
          ttl_ms: TELEOP_TTL_MS,
        },
        this.options.fetchFn,
      );
    } catch (err: any) {
      if (err instanceof ApiError && err.status === 409 && /scan stop in progress/i.test(err.detail)) {
        this.options.onNotice?.('Stopping the scan safely. Release, then drive again in a moment.');
        return;
      }
      this.options.onError?.(err?.message || 'Failed to send teleop command');
    }
  }

  startHold(direction: DpadDirection, speed: number, turnGain: number = DEFAULT_TURN_GAIN): void {
    this.stopHold(false);
    this.currentDirection = direction;
    this.pressStartTime = Date.now();
    this.holdCount = 0;

    const { vx, wz } = computeDrive(direction, speed, turnGain);
    void this.sendDrive(vx, wz);

    this.timer = setInterval(() => {
      if (this.currentDirection) {
        this.holdCount++;
        const drive = computeDrive(this.currentDirection, speed, turnGain);
        void this.sendDrive(drive.vx, drive.wz);
      }
    }, TELEOP_REFRESH_INTERVAL_MS);
  }

  stopHold(isRelease: boolean = true): void {
    if (this.timer !== null) {
      clearInterval(this.timer);
      this.timer = null;
    }

    const elapsed = Date.now() - this.pressStartTime;
    const wasRealHold = this.holdCount >= 2 || elapsed >= 220;

    if (this.currentDirection !== null) {
      this.currentDirection = null;
      if (isRelease && wasRealHold) {
        void this.sendDrive(0, 0);
      }
    }
  }

  singleTap(direction: DpadDirection, speed: number, turnGain: number = DEFAULT_TURN_GAIN): void {
    const { vx, wz } = computeDrive(direction, speed, turnGain);
    void this.sendDrive(vx, wz);
  }

  destroy(): void {
    this.stopHold(false);
    void this.sendDrive(0, 0);
  }
}
