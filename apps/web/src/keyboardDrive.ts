// Laptop arrow-key teleop: hold to move, release = stop.
// keydown starts, keyup / window blur / tab hidden stops, key auto-repeat refreshes the lease.
// The firmware/bridge TTL (ttl_ms) remains the last-resort watchdog if this page dies.

export const ARROW_KEYS = ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'] as const;
export type ArrowKey = (typeof ARROW_KEYS)[number];

/** Held arrows -> (vx, wz). Left = +wz (counter-clockwise), matching the bridge differential-drive maths. */
export function computeDrive(held: ReadonlySet<string>, speed: number, turnGain = 3): { vx: number; wz: number } {
  let vx = 0;
  let wz = 0;
  if (held.has('ArrowUp')) vx += speed;
  if (held.has('ArrowDown')) vx -= speed;
  if (held.has('ArrowLeft')) wz += speed * turnGain;
  if (held.has('ArrowRight')) wz -= speed * turnGain;
  return { vx, wz };
}

function isTypingTarget(t: EventTarget | null): boolean {
  const el = t as HTMLElement | null;
  if (!el || !el.tagName) return false;
  const tag = el.tagName.toUpperCase();
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || el.isContentEditable === true;
}

export interface ArrowKeyOptions {
  /** Send a drive command (acquires/refreshes the lease itself). */
  send: (vx: number, wz: number) => void;
  /** Immediately stop (zero command). */
  stop: () => void;
  speed: () => number;
  enabled: () => boolean;
  /** Re-send period while a key is held, shorter than ttl_ms (300). */
  refreshMs?: number;
}

export class ArrowKeyController {
  private held = new Set<string>();
  private timer: number | null = null;
  private attached = false;

  constructor(private opts: ArrowKeyOptions) {}

  private push() {
    const { vx, wz } = computeDrive(this.held, this.opts.speed());
    this.opts.send(vx, wz);
  }

  private startRefresh() {
    if (this.timer !== null) return;
    this.timer = window.setInterval(() => {
      if (this.held.size === 0) return this.clearTimer();
      this.push(); // keeps the lease and the firmware TTL alive while the key stays down
    }, this.opts.refreshMs ?? 100);
  }

  private clearTimer() {
    if (this.timer !== null) {
      window.clearInterval(this.timer);
      this.timer = null;
    }
  }

  /** Stop everything NOW (blur, hidden, unmount, disable). Idempotent. */
  releaseAll = () => {
    const wasMoving = this.held.size > 0;
    this.held.clear();
    this.clearTimer();
    if (wasMoving) this.opts.stop();
  };

  private onKeyDown = (e: KeyboardEvent) => {
    if (!(ARROW_KEYS as readonly string[]).includes(e.key)) return;
    if (e.ctrlKey || e.metaKey || e.altKey || isTypingTarget(e.target)) return;
    if (!this.opts.enabled()) return;
    e.preventDefault(); // stop the page from scrolling while driving
    this.held.add(e.key);
    this.push(); // first press AND auto-repeat both (re)send -> lease refresh
    this.startRefresh();
  };

  private onKeyUp = (e: KeyboardEvent) => {
    if (!(ARROW_KEYS as readonly string[]).includes(e.key)) return;
    if (!this.held.has(e.key)) return;
    e.preventDefault();
    this.held.delete(e.key);
    if (this.held.size === 0) {
      this.clearTimer();
      this.opts.stop();
    } else {
      this.push();
    }
  };

  private onVisibility = () => {
    if (document.hidden) this.releaseAll();
  };

  attach() {
    if (this.attached) return;
    this.attached = true;
    window.addEventListener('keydown', this.onKeyDown);
    window.addEventListener('keyup', this.onKeyUp);
    window.addEventListener('blur', this.releaseAll);
    document.addEventListener('visibilitychange', this.onVisibility);
  }

  detach() {
    if (!this.attached) return;
    this.attached = false;
    window.removeEventListener('keydown', this.onKeyDown);
    window.removeEventListener('keyup', this.onKeyUp);
    window.removeEventListener('blur', this.releaseAll);
    document.removeEventListener('visibilitychange', this.onVisibility);
    this.releaseAll();
  }
}
