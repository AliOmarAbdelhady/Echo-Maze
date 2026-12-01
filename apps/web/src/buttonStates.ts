/**
 * Shared disabled-button visual (RTL/offline rework 2). The old slate fill
 * (--color-border-subtle) was nearly indistinguishable from the outlined
 * MANUAL button at 1440px, so "disabled" did not read as disabled. Disabled
 * controls now: transparent fill + dashed token border + reduced opacity,
 * with the label kept on the AA `--color-text-disabled` token so text stays
 * readable. Theme tokens only.
 */
import type { CSSProperties } from 'react';

export const disabledButtonVisual: CSSProperties = {
  backgroundColor: 'transparent',
  border: '1.5px dashed var(--color-border-subtle)',
  color: 'var(--color-text-disabled)',
  opacity: 0.75,
};
