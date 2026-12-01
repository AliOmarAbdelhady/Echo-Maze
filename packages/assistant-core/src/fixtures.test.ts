import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { parseIntent } from './parseIntent.js';

// Shared utterance->intent fixture: the SAME file is consumed by the Python
// parser tests (ros2_ws/src/echomaze_ui_bridge/test/test_parse_intent.py).
// One source of truth for EN+AR phrasings; drift between the TS and Python
// parsers is impossible because both suites fail on the same file.
const fixturePath = fileURLToPath(new URL('../fixtures/utterances.json', import.meta.url));
const fixture = JSON.parse(readFileSync(fixturePath, 'utf8')) as {
  ctx: { rows: number; cols: number };
  utterances: Array<{ text: string; intent: Record<string, unknown> }>;
};

test(`shared fixture: every utterance maps as declared (${fixture.utterances.length} entries)`, () => {
  const fails: string[] = [];
  for (const entry of fixture.utterances) {
    const got = parseIntent(entry.text, fixture.ctx);
    const want = entry.intent;
    const ok = want.kind === 'unknown'
      ? got.kind === 'unknown'
      : Object.entries(want).every(([k, v]) => {
          // compound "parts" is an array of intents: deep compare, not ===
          try {
            assert.deepEqual((got as Record<string, unknown>)[k], v);
            return true;
          } catch {
            return false;
          }
        });
    if (!ok) fails.push(`${entry.text} -> ${JSON.stringify(got)} (want ${JSON.stringify(want)})`);
  }
  assert.deepEqual(fails, [], `fixture/TS parser drift:\n${fails.join('\n')}`);
});
