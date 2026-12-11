/**
 * Hold-to-sound horn (protocol v2.4 CMD_HORN via POST /api/horn).
 *
 * press()   -> send(true) at once, then again every HORN_REPEAT_MS while held;
 * release() -> stop repeating and send(false) at once.
 * Every "on" buys a 400 ms lease on the car (bridge horn_ttl_ms), so if the release
 * is lost (tab closed, Wi-Fi drop) the horn still stops by itself.
 * Plain TS (no parameter properties) so node --test can load it directly.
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
    if (this.timer !== null) return; // already sounding: a second pointer/key does not restart it
    this.opts.send(true);
    const si = this.opts.setInterval ?? ((fn: () => void, ms: number) => globalThis.setInterval(fn, ms));
    this.timer = si(() => this.opts.send(true), this.opts.repeatMs ?? HORN_REPEAT_MS);
  }

  release(): void {
    if (this.timer === null) return;
    const ci = this.opts.clearInterval ?? ((id: TimerId) => globalThis.clearInterval(id as ReturnType<typeof setInterval>));
    ci(this.timer);
    this.timer = null;
    this.opts.send(false);
  }
}

/** Keyboard shortcut: hold H to sound the horn (never while typing in a field). */
export function isHornKey(e: { key?: string; code?: string }): boolean {
  return e.code === 'KeyH' || e.key === 'h' || e.key === 'H';
}
