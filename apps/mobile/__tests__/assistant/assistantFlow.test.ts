import { assistantStep, queryAssistantAsk } from '../../src/features/assistant/assistantFlow';
import type { Intent } from '@rc-car/assistant-core';

describe('assistantStep', () => {
  test('stop is immediate', () => expect(assistantStep({}, { kind: 'stop' }).action).toBe('stop'));
  test('goto waits for confirmation', () => expect(assistantStep({}, { kind: 'goto', row: 1, col: 2 }).state.pendingAction).toEqual({ kind: 'goto', row: 1, col: 2 }));
  test('confirm returns pending action', () => expect(assistantStep({ pendingAction: { kind: 'scan' } }, { kind: 'confirm' }).action).toEqual({ kind: 'scan' }));
  test('cancel clears pending action', () => expect(assistantStep({ pendingAction: { kind: 'escape' } }, { kind: 'cancel' }).state.pendingAction).toBeUndefined());
  test('queries answer from status', () => expect(assistantStep({}, { kind: 'battery' }, { batteryPct: 61 }).reply).toContain('61%'));
  test('unknown gives help text', () => expect(assistantStep({}, { kind: 'unknown', text: 'hmm' }).reply).toContain('Try asking for help'));
  test('where reports current position', () => expect(assistantStep({}, { kind: 'where' }, { row: 0, col: 2 }).reply).toContain('row 1, column 3'));
  test('progress reports current coverage', () => expect(assistantStep({}, { kind: 'progress' }, { progress: 75 }).reply).toContain('75%'));
});

describe('queryAssistantAsk', () => {
  test('maps llm source to AI badge', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({
        reply: 'Echo is facing East in cell (1, 2).',
        source: 'llm',
        model: 'llama-3.3-70b-versatile',
      }),
    });

    const res = await queryAssistantAsk('http://127.0.0.1:8080', 'What is your heading?', 'en-US', mockFetch as any);
    expect(res.source).toBe('AI');
    expect(res.isUnavailable).toBe(false);
    expect(res.reply).toBe('Echo is facing East in cell (1, 2).');
    expect(mockFetch).toHaveBeenCalledWith(
      'http://127.0.0.1:8080/api/assistant/ask',
      expect.objectContaining({
        method: 'POST',
        body: JSON.stringify({ question: 'What is your heading?', locale: 'en-US' }),
      })
    );
  });

  test('maps unavailable to offline badge and unavailable notice', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({
        reply: 'AI answers need a Groq key on the laptop',
        source: 'unavailable',
        model: null,
      }),
    });

    const res = await queryAssistantAsk('http://127.0.0.1:8080', 'Tell me something', 'en-US', mockFetch as any);
    expect(res.source).toBe('offline');
    expect(res.isUnavailable).toBe(true);
    expect(res.reply).toBe('AI answers need a Groq key on the laptop');
  });

  test('handles network failure gracefully', async () => {
    const mockFetch = jest.fn().mockRejectedValue(new Error('Connection failed'));
    const res = await queryAssistantAsk('http://127.0.0.1:8080', 'Hello?', 'en-US', mockFetch as any);
    expect(res.source).toBe('offline');
    expect(res.isUnavailable).toBe(false);
    expect(res.reply).toContain('AI assistant is currently offline.');
  });
});

// --- Echo agent (server gateway) -------------------------------------------------

import { clientSafetyKind, submitAssistantTurn, confirmAssistant, zeroDrive } from '../../src/features/assistant/assistantFlow';

describe('clientSafetyKind (offline duplicate of the server fast path)', () => {
  test('plain stop words -> stop, never estop', () => {
    expect(clientSafetyKind('stop')).toBe('stop');
    expect(clientSafetyKind('please stop the car immediately')).toBe('stop');
    expect(clientSafetyKind('قف')).toBe('stop');
    expect(clientSafetyKind('استوب')).toBe('stop');
  });
  test('emergency words -> latching estop', () => {
    expect(clientSafetyKind('e-stop')).toBe('estop');
    expect(clientSafetyKind('emergency')).toBe('estop');
    expect(clientSafetyKind('طوارئ')).toBe('estop');
  });
  test('other text -> null', () => {
    expect(clientSafetyKind('go forward 2')).toBeNull();
    expect(clientSafetyKind('')).toBeNull();
  });
});

describe('submitAssistantTurn', () => {
  test('posts to /api/assistant/turn and normalizes the result', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({
        reply: 'Moving forward 2 cell(s).',
        source: 'grammar',
        model: null,
        actions: [{ tool: 'move_forward', args: { cells: 2 }, result: 'ok', elapsed_ms: 11 }],
        agent: { pending_arm: false, pending_plan: null, tool_log: [], messages: [] },
      }),
    });
    const res = await submitAssistantTurn('http://gw', 'go forward 2', 'en-US', 'mob1', mockFetch as any);
    expect(res?.reply).toBe('Moving forward 2 cell(s).');
    expect(res?.actions[0].tool).toBe('move_forward');
    expect(mockFetch).toHaveBeenCalledWith(
      'http://gw/api/assistant/turn',
      expect.objectContaining({ method: 'POST', body: JSON.stringify({ text: 'go forward 2', locale: 'en-US', client_id: 'mob1' }) }),
    );
  });
  test('old bridge (404) or network failure -> null so the panel falls back', async () => {
    const notFound = jest.fn().mockResolvedValue({ ok: false });
    expect(await submitAssistantTurn('http://gw', 'x', 'en-US', 'm', notFound as any)).toBeNull();
    const dead = jest.fn().mockRejectedValue(new Error('offline'));
    expect(await submitAssistantTurn('http://gw', 'x', 'en-US', 'm', dead as any)).toBeNull();
  });
});

describe('confirmAssistant / zeroDrive', () => {
  test('confirm posts the decision and token', async () => {
    const mockFetch = jest.fn().mockResolvedValue({ ok: true, json: async () => ({ reply: '1. Scan\n2. Escape', actions: [] }) });
    const res = await confirmAssistant('http://gw', 'confirm', 'tok123', 'en-US', 'mob1', mockFetch as any);
    expect(res?.reply).toContain('Escape');
    expect(mockFetch).toHaveBeenCalledWith(
      'http://gw/api/assistant/confirm',
      expect.objectContaining({ body: JSON.stringify({ decision: 'confirm', token: 'tok123', locale: 'en-US', client_id: 'mob1' }) }),
    );
  });
  test('zeroDrive sends a zero teleop frame (offline stop assist)', async () => {
    const mockFetch = jest.fn().mockResolvedValue({ ok: true, json: async () => ({}) });
    await zeroDrive('http://gw', 'mob1', mockFetch as any);
    expect(mockFetch).toHaveBeenCalledWith(
      'http://gw/ws/teleop',
      expect.objectContaining({ body: JSON.stringify({ client_id: 'mob1', seq: 0, vx: 0, wz: 0, ttl_ms: 300 }) }),
    );
  });
});
