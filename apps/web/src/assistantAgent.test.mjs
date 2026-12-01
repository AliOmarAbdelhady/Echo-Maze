/**
 * Unit tests for the web Echo agent client (AI agent step c).
 * Path: apps/web/src/assistantAgent.test.mjs — run with node --test.
 *
 * Covers the spec's test list: plan-card token flow, arm-confirm flow,
 * cancel = STOP (halt tool, never the E-STOP latch), the offline client-side
 * safety intercept (EN + AR), the legacy /api/assistant/ask fallback when
 * /api/assistant/turn 404s, and the refused-action view with its WHY + FIX.
 */
import test from 'node:test';
import assert from 'node:assert/strict';
import {
  actionLabel,
  agentActionView,
  applyAgentTurn,
  clientSafetyKind,
  confirmAssistant,
  formatToolLogLine,
  forwardCellsKey,
  haltRunningAction,
  liveStatusFor,
  sourceBadge,
  submitAssistantTurn,
  zeroDrive,
} from './assistantAgent.mjs';
import { queryAssistantAsk } from './assistantRoute.mjs';

const okJson = (data) => ({ ok: true, status: 200, json: async () => data });

// --- client-side safety intercept (offline: pure, no network at all) ----------

test('safety intercept: EN emergency words map to estop', () => {
  assert.equal(clientSafetyKind('e-stop'), 'estop');
  assert.equal(clientSafetyKind('E-STOP!'), 'estop');
  assert.equal(clientSafetyKind('emergency stop'), 'estop');
  assert.equal(clientSafetyKind('estop now'), 'estop');
});

test('safety intercept: EN plain stop maps to stop, never estop', () => {
  assert.equal(clientSafetyKind('stop'), 'stop');
  assert.equal(clientSafetyKind('STOP.'), 'stop');
  assert.equal(clientSafetyKind('please stop'), 'stop');
  assert.equal(clientSafetyKind('halt'), 'stop');
  assert.equal(clientSafetyKind('freeze'), 'stop');
});

test('safety intercept: Arabic stop and emergency words (with diacritics)', () => {
  assert.equal(clientSafetyKind('قف'), 'stop');
  assert.equal(clientSafetyKind('توقف'), 'stop');
  assert.equal(clientSafetyKind('استوب'), 'stop');
  assert.equal(clientSafetyKind('إيقاف طارئ'), 'estop');
  assert.equal(clientSafetyKind('طوارئ'), 'estop');
  assert.equal(clientSafetyKind('توقف طوارئ'), 'estop');
});

test('safety intercept: non-safety text passes through as null', () => {
  assert.equal(clientSafetyKind('go forward two cells'), null);
  assert.equal(clientSafetyKind('امسح المتاهة'), null);
  assert.equal(clientSafetyKind(''), null);
});

// --- turn submit + legacy fallback ----------------------------------------------

test('submitAssistantTurn posts text/locale/client_id and normalizes the body', async () => {
  const seen = [];
  const fetchFn = async (url, options) => {
    seen.push({ url, body: JSON.parse(options.body) });
    return okJson({
      reply: 'Mapping started.',
      source: 'llm',
      model: 'llama-3.3-70b',
      actions: [{ tool: 'start_scan', args: {}, result: 'ok', elapsed_ms: 12 }],
      agent: { pending_arm: false, pending_plan: null, tool_log: [] },
    });
  };
  const turn = await submitAssistantTurn('http://gw:8080', 'map the maze', 'ar-EG', 'web_assistant_x', fetchFn);
  assert.equal(seen[0].url, 'http://gw:8080/api/assistant/turn');
  assert.deepEqual(seen[0].body, { text: 'map the maze', locale: 'ar-EG', client_id: 'web_assistant_x' });
  assert.equal(turn.reply, 'Mapping started.');
  assert.equal(turn.actions.length, 1);
  assert.equal(turn.isUnavailable, false);
});

test('submitAssistantTurn returns null on 404 (old bridge) so the panel falls back to legacy ask', async () => {
  const fetchFn = async () => ({ ok: false, status: 404, json: async () => ({ detail: 'Not Found' }) });
  const turn = await submitAssistantTurn('http://gw:8080', 'how fast are you', 'en-US', 'web_assistant_x', fetchFn);
  assert.equal(turn, null);
  // The panel's fallback branch then asks the legacy endpoint:
  const askFetch = async (url) => {
    assert.match(url, /\/api\/assistant\/ask$/);
    return okJson({ reply: 'Top speed is 0.5 m/s.', source: 'llm' });
  };
  const ask = await queryAssistantAsk('how fast are you', 'en-US', askFetch, 'http://gw:8080');
  assert.equal(ask.source, 'AI');
  assert.equal(ask.reply, 'Top speed is 0.5 m/s.');
});

test('submitAssistantTurn returns null on network failure (offline)', async () => {
  const fetchFn = async () => { throw new Error('Connection refused'); };
  assert.equal(await submitAssistantTurn('http://gw:8080', 'stop', 'en-US', 'w', fetchFn), null);
});

// --- plan card: single-use token flow -------------------------------------------

const planTurn = {
  reply: 'Here is my plan - confirm to run it:',
  source: 'llm',
  actions: [],
  agent: {
    pending_arm: false,
    pending_plan: {
      steps: [
        { tool: 'turn', args: { angle_deg: 90 }, label: 'Turning right 90°.' },
        { tool: 'move_forward', args: { cells: 2 }, label: 'Moving forward 2 cell(s).' },
      ],
      token: 'abc123def456',
    },
    tool_log: [{ t: 1, tool: 'get_status', args: {}, result: { result: 'ok' } }],
  },
};

test('plan card: a pending_plan turn creates the card with steps and token', () => {
  const state = applyAgentTurn(null, planTurn);
  assert.equal(state.plan.token, 'abc123def456');
  assert.equal(state.plan.steps.length, 2);
  assert.equal(state.plan.steps[0].tool, 'turn');
  assert.equal(state.pendingArm, false);
  assert.equal(state.toolLog.length, 1);
});

test('plan card: confirm posts the exact token once; the confirm response clears the card', async () => {
  const state = applyAgentTurn(null, planTurn);
  const bodies = [];
  const fetchFn = async (url, options) => {
    bodies.push({ url, body: JSON.parse(options.body) });
    return okJson({
      reply: '1. Turning right 90°.\n2. Moving forward 2 cell(s).',
      source: 'confirm',
      actions: [
        { tool: 'turn', args: { angle_deg: 90 }, result: 'ok', elapsed_ms: 2100 },
        { tool: 'move_forward', args: { cells: 2 }, result: 'ok', elapsed_ms: 4300 },
      ],
      agent: { pending_arm: false, pending_plan: null, tool_log: [] },
    });
  };
  // The panel clears the card on the first tap (single-use) and sends the token.
  const result = await confirmAssistant('http://gw:8080', 'confirm', state.plan.token, 'en-US', 'web_assistant_x', fetchFn);
  assert.equal(bodies[0].url, 'http://gw:8080/api/assistant/confirm');
  assert.deepEqual(bodies[0].body, { decision: 'confirm', token: 'abc123def456', locale: 'en-US', client_id: 'web_assistant_x' });
  const next = applyAgentTurn(state, result);
  assert.equal(next.plan, null); // token consumed, card gone
  assert.equal(next.actions.length, 2);
});

test('plan card: a later confirm with no pending plan renders "nothing to confirm" and stays cardless', async () => {
  const fetchFn = async () => okJson({
    reply: 'There is no pending action to confirm.',
    source: 'confirm',
    actions: [],
    agent: { pending_arm: false, pending_plan: null, tool_log: [] },
  });
  const result = await confirmAssistant('http://gw:8080', 'confirm', 'stale-token', 'en-US', 'w', fetchFn);
  const next = applyAgentTurn({ plan: null }, result);
  assert.equal(next.plan, null);
  assert.match(result.reply, /no pending action/i);
});

test('plan card: cancel clears the plan server-side too', async () => {
  const fetchFn = async () => okJson({ reply: 'Cancelled.', source: 'confirm', actions: [], agent: { pending_arm: false, pending_plan: null, tool_log: [] } });
  const result = await confirmAssistant('http://gw:8080', 'cancel', 'abc123def456', 'en-US', 'w', fetchFn);
  const next = applyAgentTurn(applyAgentTurn(null, planTurn), result);
  assert.equal(next.plan, null);
});

// --- R33a: a model-inferred action is a ONE-STEP confirm card; a question never is -----------------

const llmCardTurn = {
  reply: 'I understood: Turn right (90°) \u2014 Confirm / Cancel',
  source: 'llm',
  model: 'openai/gpt-oss-120b',
  actions: [],
  agent: {
    pending_arm: false,
    pending_plan: {
      steps: [{ tool: 'turn', args: { angle_deg: 90 }, label: 'Turn right (90°)' }],
      token: 'one1step2tok',
      auto: false,
      origin: 'llm',
    },
    tool_log: [],
  },
};

test('R33a one-step LLM card: renders as a plan card with exactly one step and a token', () => {
  const state = applyAgentTurn(null, llmCardTurn);
  assert.equal(state.plan.steps.length, 1);
  assert.equal(state.plan.steps[0].label, 'Turn right (90°)');
  assert.equal(state.plan.token, 'one1step2tok');
  assert.equal(state.actions.length, 0);               // nothing ran: no action row for the unexecuted step
});

test('R33a one-step LLM card: Confirm posts the token once and the card is consumed', async () => {
  const state = applyAgentTurn(null, llmCardTurn);
  const bodies = [];
  const fetchFn = async (url, options) => {
    bodies.push({ url, body: JSON.parse(options.body) });
    return okJson({ reply: '1. Turning right 90°.', source: 'confirm',
      actions: [{ tool: 'turn', args: { angle_deg: 90 }, result: 'ok', origin: 'confirmed', elapsed_ms: 900 }],
      agent: { pending_arm: false, pending_plan: null, tool_log: [] } });
  };
  const result = await confirmAssistant('http://gw:8080', 'confirm', state.plan.token, 'en-US', 'w', fetchFn);
  assert.equal(bodies[0].body.token, 'one1step2tok');
  assert.equal(applyAgentTurn(state, result).plan, null);
});

test('R33a question turn: the offer is text only - no plan card, no arm card, no actions', () => {
  const state = applyAgentTurn(null, {
    reply: "Yes \u2014 the robot is armed and placed. Say 'map the maze' to start.",
    source: 'grammar', actions: [{ tool: 'get_status', args: {}, result: 'ok', origin: 'grammar' }],
    agent: { pending_arm: false, pending_plan: null, tool_log: [] },
  });
  assert.equal(state.plan, null);
  assert.equal(state.pendingArm, false);
});

// --- arm-confirm card -------------------------------------------------------------

const armTurn = {
  reply: "Motors are disarmed. Say 'arm' and confirm.",
  source: 'grammar',
  actions: [{ tool: 'move_forward', args: { cells: 1 }, result: 'refused', code: 'not_armed' }],
  agent: { pending_arm: true, pending_plan: null, tool_log: [] },
};

test('arm card: request_arm proposal shows the card; confirm posts token null', async () => {
  const state = applyAgentTurn(null, armTurn);
  assert.equal(state.pendingArm, true);

  const bodies = [];
  const fetchFn = async (url, options) => {
    bodies.push(JSON.parse(options.body));
    return okJson({
      reply: 'Motors armed.',
      source: 'confirm',
      actions: [{ tool: 'arm', args: {}, result: 'ok' }],
      agent: { pending_arm: false, pending_plan: null, tool_log: [] },
    });
  };
  const result = await confirmAssistant('http://gw:8080', 'confirm', null, 'en-US', 'web_assistant_x', fetchFn);
  assert.deepEqual(bodies[0], { decision: 'confirm', token: null, locale: 'en-US', client_id: 'web_assistant_x' });
  const next = applyAgentTurn(state, result);
  assert.equal(next.pendingArm, false);
  assert.equal(next.actions[0].tool, 'arm');
  assert.equal(next.actions[0].result, 'ok');
});

test('arm card: unreachable confirm (500) returns null for the offline notice', async () => {
  const fetchFn = async () => ({ ok: false, status: 500, json: async () => ({}) });
  assert.equal(await confirmAssistant('http://gw:8080', 'confirm', null, 'en-US', 'w', fetchFn), null);
});

// --- cancel = STOP (the halt tool, never the E-STOP latch) ----------------------

test('cancel fires local wheel zeros then a stop turn — and never /api/estop', async () => {
  const calls = [];
  const fetchFn = async (url, options) => {
    calls.push({ url, body: options ? JSON.parse(options.body) : null });
    if (url.endsWith('/ws/teleop')) return okJson({});
    return okJson({ reply: 'Stopped.', source: 'fastpath', actions: [{ tool: 'stop', args: {}, result: 'ok', elapsed_ms: 8 }], agent: { pending_arm: false, pending_plan: null, tool_log: [] } });
  };
  const result = await haltRunningAction('http://gw:8080', 'en-US', 'web_assistant_x', fetchFn);
  assert.equal(calls.length, 2);
  assert.equal(calls[0].url, 'http://gw:8080/ws/teleop');
  assert.deepEqual(calls[0].body, { client_id: 'web_assistant_x', seq: 0, vx: 0, wz: 0, ttl_ms: 300 });
  assert.equal(calls[1].url, 'http://gw:8080/api/assistant/turn');
  assert.equal(calls[1].body.text, 'stop');
  assert.ok(!calls.some((c) => c.url.includes('/api/estop')), 'cancel must never latch the E-STOP');
  assert.equal(result.source, 'fastpath');
});

test('cancel still resolves (wheel zeros attempted) when fully offline', async () => {
  const fetchFn = async () => { throw new Error('offline'); };
  const result = await haltRunningAction('http://gw:8080', 'ar-EG', 'web_assistant_x', fetchFn);
  assert.equal(result, null); // panel shows the local "Stopping." line
});

test('zeroDrive posts zeros on the D-pad teleop path', async () => {
  const seen = [];
  const fetchFn = async (url, options) => { seen.push({ url, body: JSON.parse(options.body) }); return okJson({}); };
  await zeroDrive('http://gw:8080', 'web_assistant_x', fetchFn);
  assert.equal(seen[0].url, 'http://gw:8080/ws/teleop');
  assert.equal(seen[0].body.vx, 0);
  assert.equal(seen[0].body.wz, 0);
});

// --- refused action rendering (WHY + HOW TO FIX) ---------------------------------

const refusedRecord = {
  tool: 'move_forward',
  args: { cells: 2 },
  result: 'refused',
  code: 'not_armed',
  why: { en: 'Motors are disarmed.', ar: 'المحركات مفصولة.' },
  fix: { en: "Say 'arm' and confirm, or press ARM MOTORS.", ar: 'قل «تسليح» ثم أكّد، أو اضغط زر التسليح.' },
  elapsed_ms: 41.2,
};

test('refused action view shows the refusal with the Arabic WHY + FIX', () => {
  const view = agentActionView(refusedRecord, 'ar');
  assert.equal(view.status, 'refused');
  assert.equal(view.why, 'المحركات مفصولة.');
  assert.equal(view.fix, 'قل «تسليح» ثم أكّد، أو اضغط زر التسليح.');
  assert.equal(view.elapsedMs, 41.2);
});

test('refused action view localizes the WHY + FIX to English too', () => {
  const view = agentActionView(refusedRecord, 'en');
  assert.equal(view.status, 'refused');
  assert.equal(view.why, 'Motors are disarmed.');
  assert.match(view.fix, /ARM MOTORS/);
});

test('refusal wins over any live stage; ok actions track live stages', () => {
  assert.equal(agentActionView(refusedRecord, 'en', 'SCANNING').status, 'refused');
  assert.equal(agentActionView({ tool: 'start_scan', result: 'ok' }, 'en', 'SCANNING').status, 'running');
  assert.equal(agentActionView({ tool: 'start_scan', result: 'ok' }, 'en', 'SCAN_COMPLETE').status, 'done');
  assert.equal(agentActionView({ tool: 'start_scan', result: 'ok' }, 'en', null).status, 'done');
  assert.equal(agentActionView({ tool: 'start_scan', result: 'ok' }, 'en', 'ARRIVED').status, 'done');
  assert.equal(agentActionView({ tool: 'goto_cell', result: 'queued' }, 'en', null).status, 'queued');
  assert.equal(liveStatusFor('move_forward', 'SCANNING'), null);
});

// --- labels: direction words, 1-based cells, Arabic-Indic digits ------------------

const labelT = (key, params) => {
  const table = {
    'assistant.forwardCellsOne': () => 'Forward 1 cell',
    'assistant.forwardCellsTwo': () => 'Forward 2 cells',
    'assistant.forwardCellsFew': (p) => `Forward ${p.n} cells`,
    'assistant.forwardCellsMany': (p) => `Forward ${p.n} cells`,
    'assistant.backCell': () => 'Back one cell',
    'assistant.turnDir': (p) => `Turn ${p.dir} ${p.n}°`,
    'assistant.turnAround': () => 'Turn around 180°',
    'assistant.gotoCell': (p) => `Go to row ${p.row}, column ${p.col}`,
    'assistant.dirRight': () => 'right',
    'assistant.dirLeft': () => 'left',
    'assistant.tools.halt': () => 'Stop',
  };
  return (table[key] || (() => key))(params || {});
};

test('action labels speak cells 1-based and direction words as words', () => {
  assert.equal(actionLabel({ tool: 'goto_cell', args: { row: 1, col: 2 } }, 'en', labelT), 'Go to row 2, column 3');
  assert.equal(actionLabel({ tool: 'turn', args: { angle_deg: -90 } }, 'en', labelT), 'Turn left 90°');
  assert.equal(actionLabel({ tool: 'turn', args: { angle_deg: 90 } }, 'en', labelT), 'Turn right 90°');
  assert.equal(actionLabel({ tool: 'turn', args: { angle_deg: 180 } }, 'en', labelT), 'Turn around 180°');
  assert.equal(actionLabel({ tool: 'move_forward', args: { cells: 2 } }, 'en', labelT), 'Forward 2 cells');
  assert.equal(actionLabel({ tool: 'halt' }, 'en', labelT), 'Stop');
});

test('forward labels pick the number-agreement key (rework 3 item 10)', () => {
  assert.equal(forwardCellsKey(1), 'assistant.forwardCellsOne');
  assert.equal(forwardCellsKey(2), 'assistant.forwardCellsTwo');
  assert.equal(forwardCellsKey(3), 'assistant.forwardCellsFew');
  assert.equal(forwardCellsKey(10), 'assistant.forwardCellsFew');
  assert.equal(forwardCellsKey(11), 'assistant.forwardCellsMany');
  assert.equal(forwardCellsKey(undefined), 'assistant.forwardCellsOne');
  assert.equal(actionLabel({ tool: 'move_forward', args: { cells: 1 } }, 'en', labelT), 'Forward 1 cell');
  assert.equal(actionLabel({ tool: 'move_forward', args: {} }, 'en', labelT), 'Forward 1 cell');
  assert.equal(actionLabel({ tool: 'move_forward', args: { cells: 5 } }, 'en', labelT), 'Forward 5 cells');
});

test('Arabic labels use Arabic-Indic digits and never a mirrored arrow glyph', () => {
  assert.equal(actionLabel({ tool: 'goto_cell', args: { row: 1, col: 2 } }, 'ar', labelT), 'Go to row ٢, column ٣');
  assert.equal(actionLabel({ tool: 'turn', args: { angle_deg: 180 } }, 'ar', labelT), 'Turn around 180°');
  assert.equal(actionLabel({ tool: 'move_forward', args: { cells: 3 } }, 'ar', labelT), 'Forward ٣ cells');
  const samples = [
    { tool: 'move_forward', args: { cells: 2 } },
    { tool: 'move_back' },
    { tool: 'turn', args: { angle_deg: -90 } },
    { tool: 'turn', args: { angle_deg: 90 } },
    { tool: 'turn', args: { angle_deg: 180 } },
    { tool: 'goto_cell', args: { row: 0, col: 0 } },
    { tool: 'halt' },
  ];
  for (const s of samples) {
    for (const locale of ['en', 'ar']) {
      assert.ok(!/[←↑→↓◀▶]/u.test(actionLabel(s, locale, labelT)), `mirrored glyph in ${locale} label for ${s.tool}`);
    }
  }
});

// --- tool log + source badge ------------------------------------------------------

test('tool log lines follow the [AGENT] tool=… args=… result=… format', () => {
  assert.equal(
    formatToolLogLine({ t: 1, tool: 'move_forward', args: { cells: 2 }, result: { result: 'ok' } }),
    '[AGENT] tool=move_forward args={"cells":2} result=ok',
  );
  assert.equal(
    formatToolLogLine({ t: 2, tool: 'move_forward', args: { cells: 1 }, result: { result: 'refused', why: { en: 'no' } } }),
    '[AGENT] tool=move_forward args={"cells":1} result=refused',
  );
  assert.equal(
    formatToolLogLine({ t: 3, tool: 'progress', args: {}, result: { en: 'Scan running.', ar: 'المسح جارٍ.' } }),
    '[AGENT] tool=progress args={} result=progress',
  );
  assert.equal(formatToolLogLine({ t: 4, tool: 'stop', args: {}, result: 'ok' }), '[AGENT] tool=stop args={} result=ok');
});

test('source badge shows AI | grammar | fastpath | offline only', () => {
  assert.equal(sourceBadge('llm'), 'AI');
  assert.equal(sourceBadge('grammar'), 'grammar');
  assert.equal(sourceBadge('fastpath'), 'fastpath');
  assert.equal(sourceBadge('fallback'), 'offline');
  assert.equal(sourceBadge('llm', true), 'offline');
  assert.equal(sourceBadge('confirm'), null);
  assert.equal(sourceBadge(undefined), null);
});
