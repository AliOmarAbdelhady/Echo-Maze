import test from 'node:test';
import assert from 'node:assert/strict';
import { assistantRoute, isDeterministicIntent, queryAssistantAsk } from './assistantRoute.mjs';

const cases = [
  ['STOP immediately', { kind: 'stop' }, {}, 'stop'],
  ['scan confirms first', { kind: 'scan' }, {}, 'confirm'],
  ['escape confirms first', { kind: 'escape' }, {}, 'confirm'],
  ['goto confirms first', { kind: 'goto', row: 1, col: 2 }, {}, 'confirm'],
  ['confirm continues pending', { kind: 'confirm' }, {}, 'confirm'],
  ['cancel uses confirmation route', { kind: 'cancel' }, {}, 'confirm'],
  ['why answers from last decision', { kind: 'why' }, { lastDecision: { why: 'turning left: east edge is open' } }, 'answer'],
  ['where answers from pose', { kind: 'where' }, { pose: { row: 2, col: 3 } }, 'answer'],
  ['progress answers from state', { kind: 'progress' }, { coverage: 50 }, 'answer'],
  ['battery answers from telemetry', { kind: 'battery' }, { batteryPct: 73 }, 'answer'],
  ['help gives instructions', { kind: 'help' }, {}, 'answer'],
  ['unknown asks for help', { kind: 'unknown', text: '?' }, {}, 'unknown'],
  ['missing intent is safe unknown', null, {}, 'unknown'],
];
for (const [name, intent, status, kind] of cases) test(name, () => assert.equal(assistantRoute(intent, status).kind, kind));
test('why reply uses the last decision explanation', () => assert.equal(assistantRoute({ kind: 'why' }, { lastDecision: { why: 'frontier edge remains unknown' } }).reply, 'frontier edge remains unknown'));
test('STOP carries no confirmation action', () => assert.equal(Object.hasOwn(assistantRoute({ kind: 'stop' }), 'action'), false));
test('goto carries exact intent for later confirmation', () => assert.deepEqual(assistantRoute({ kind: 'goto', row: 0, col: 4 }).action, { kind: 'goto', row: 0, col: 4 }));
test('Arabic parsed where intent answers status', () => assert.equal(assistantRoute({ kind: 'where' }, { pose: { row: 0, col: 0 } }).reply, 'Current position: row 1, column 1.'));

// LLM Layer & Routing tests
test('deterministic intents never request LLM', () => {
  assert.equal(isDeterministicIntent({ kind: 'stop' }), true);
  assert.equal(isDeterministicIntent({ kind: 'scan' }), true);
  assert.equal(isDeterministicIntent({ kind: 'escape' }), true);
  assert.equal(isDeterministicIntent({ kind: 'goto', row: 1, col: 1 }), true);
  assert.equal(isDeterministicIntent({ kind: 'where' }), true);
  assert.equal(isDeterministicIntent({ kind: 'unknown', text: 'hello' }), false);
  assert.equal(assistantRoute({ kind: 'stop' }).needsLlm, false);
  assert.equal(assistantRoute({ kind: 'scan' }).needsLlm, false);
  assert.equal(assistantRoute({ kind: 'unknown', text: 'how are you' }).needsLlm, true);
});

test('queryAssistantAsk maps llm source to AI badge', async () => {
  const mockFetch = async (url, options) => {
    assert.match(url, /\/api\/assistant\/ask$/);
    const body = JSON.parse(options.body);
    assert.equal(body.question, 'What is your current plan?');
    return {
      ok: true,
      json: async () => ({
        reply: 'I am exploring the eastern frontier.',
        source: 'llm',
        model: 'llama-3.3-70b-versatile',
      }),
    };
  };

  const res = await queryAssistantAsk('What is your current plan?', 'en-US', mockFetch);
  assert.equal(res.source, 'AI');
  assert.equal(res.isUnavailable, false);
  assert.equal(res.reply, 'I am exploring the eastern frontier.');
});

test('queryAssistantAsk maps unavailable source to offline badge and unavailable notice', async () => {
  const mockFetch = async () => ({
    ok: true,
    json: async () => ({
      reply: 'AI answers need a Groq key on the laptop',
      source: 'unavailable',
      model: null,
    }),
  });

  const res = await queryAssistantAsk('Tell me a story', 'en-US', mockFetch);
  assert.equal(res.source, 'offline');
  assert.equal(res.isUnavailable, true);
  assert.equal(res.reply, 'AI answers need a Groq key on the laptop');
});

test('queryAssistantAsk handles network errors as offline fallback', async () => {
  const mockFetch = async () => {
    throw new Error('Connection refused');
  };

  const res = await queryAssistantAsk('Where next?', 'en-US', mockFetch);
  assert.equal(res.source, 'offline');
  assert.equal(res.isUnavailable, false);
  assert.equal(res.reply, 'AI assistant is currently offline.');
});
