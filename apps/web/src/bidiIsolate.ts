/**
 * Bidirectional text isolation for direction/route tokens (RTL rework 2).
 *
 * Physical direction glyphs (◀ ▶ ← → …) and route labels ("A → B") must never
 * flip or reorder inside Arabic (RTL) sentences: ◀/▶ are bidi-mirrored
 * characters, and a neutral run between RTL words is laid out right-to-left.
 * `splitLtrRuns` finds such runs so the UI can render each one inside a
 * `<bdi dir="ltr">` — always reading left-to-right, exactly like the command
 * it sends.
 */

export interface BidiSegment {
  text: string;
  /** True = render inside an LTR-isolated `<bdi dir="ltr">`. */
  ltr: boolean;
}

const ARROW = /[←↑→↓◀▶▲▼]/;
const PLAIN = /[A-Za-z0-9(),.\-]/;

export function splitLtrRuns(text: string): BidiSegment[] {
  const segments: BidiSegment[] = [];
  let cursor = 0;
  let i = 0;
  while (i < text.length) {
    if (!ARROW.test(text[i]!)) {
      i++;
      continue;
    }
    // Anchor found: grow the run to the right over arrows, plain chars, spaces.
    let end = i;
    while (end < text.length && (ARROW.test(text[end]!) || PLAIN.test(text[end]!) || text[end] === ' ')) end++;
    while (end > i && text[end - 1] === ' ') end--; // trailing spaces stay RTL
    // Grow to the left over plain chars / spaces already scanned.
    let start = i;
    while (start > cursor && (PLAIN.test(text[start - 1]!) || text[start - 1] === ' ')) start--;
    while (start < i && text[start] === ' ') start++; // leading spaces stay RTL
    if (cursor < start) segments.push({ text: text.slice(cursor, start), ltr: false });
    segments.push({ text: text.slice(start, end), ltr: true });
    cursor = end;
    i = end;
  }
  if (cursor < text.length) segments.push({ text: text.slice(cursor), ltr: false });
  return segments;
}
