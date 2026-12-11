/**
 * Hold-to-sound horn (protocol v2.4 CMD_HORN via POST /api/horn). Same contract as apps/web/src/hornHold.ts:
 * press() sends on=true at once and every HORN_REPEAT_MS while held, release() sends on=false once.
 * Each on=true buys a 400 ms lease on the car (bridge horn_ttl_ms), so a lost release still stops the horn.
 */

export const HORN_REPEAT_MS = 150;

type TimerId = unknown;

export interface HornHoldOptions {
  send: (on: boolean) => void;
  repeatMs?: number;
  setInterval?: (fn: () => void, ms: number) => TimerId;
  clearInterval?: (id: TimerId) => void;
}

export class HornHold {
  private readonly opts: HornHoldOptions;
  private timer: TimerId | null = null;

  constructor(opts: HornHoldOptions) {
    this.opts = opts;
  }

  get held(): boolean {
    return this.timer !== null;
  }

  press(): void {
    if (this.timer !== null) return;
    this.opts.send(true);
    const si = this.opts.setInterval ?? ((fn: () => void, ms: number) => setInterval(fn, ms));
    this.timer = si(() => this.opts.send(true), this.opts.repeatMs ?? HORN_REPEAT_MS);
  }

  release(): void {
    if (this.timer === null) return;
    const ci = this.opts.clearInterval ?? ((id: TimerId) => clearInterval(id as ReturnType<typeof setInterval>));
    ci(this.timer);
    this.timer = null;
    this.opts.send(false);
  }
}
