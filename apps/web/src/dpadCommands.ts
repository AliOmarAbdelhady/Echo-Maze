/**
 * D-pad command contract (RTL rework 2, safety-critical).
 *
 * The physical grid order and the (vx, wz) command each button sends live
 * here as a single source of truth. Driving directions must NEVER mirror in
 * Arabic/RTL: the grid renders inside a `dir="ltr"` island (see
 * `dpadDirectionAttr`), so the `left` button is always the physically-left
 * button in every locale, its glyph is always ◀, and its command is always
 * identical to keyboard ArrowLeft (+wz = counter-clockwise turn).
 */

export type DpadButton = 'up' | 'down' | 'left' | 'right' | 'stop';

/** Row-major 3x3 grid cells (null = empty spacer), rendered left-to-right. */
export const DPAD_GRID: Array<DpadButton | null> = [
  null, 'up', null,
  'left', 'stop', 'right',
  null, 'down', null,
];

export const DPAD_GLYPHS: Record<Exclude<DpadButton, 'stop'>, string> = {
  up: '▲',
  down: '▼',
  left: '◀',
  right: '▶',
};

export const DPAD_TURN_GAIN = 3;

export function dpadCommand(button: DpadButton, speed: number, turnGain = DPAD_TURN_GAIN): { vx: number; wz: number } {
  switch (button) {
    case 'up':
      return { vx: speed, wz: 0 };
    case 'down':
      return { vx: -speed, wz: 0 };
    case 'left':
      return { vx: 0, wz: speed * turnGain };
    case 'right':
      return { vx: 0, wz: -speed * turnGain };
    case 'stop':
      return { vx: 0, wz: 0 };
  }
}

/** The D-pad grid is an LTR island in every locale — it must never mirror. */
export function dpadDirectionAttr(_locale: string): 'ltr' {
  return 'ltr';
}
