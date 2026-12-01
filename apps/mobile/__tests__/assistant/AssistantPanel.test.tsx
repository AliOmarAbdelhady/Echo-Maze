import React from 'react';
import { render, fireEvent, waitFor } from '@testing-library/react-native';
import { AssistantPanel } from '../../src/features/assistant/AssistantPanel';

describe('AssistantPanel UI Flow', () => {
  const defaultHandlers = {
    stop: jest.fn(),
    scan: jest.fn(),
    escape: jest.fn(),
    goto: jest.fn(),
  };

  beforeEach(() => {
    jest.clearAllMocks();
  });

  test('unknown intent queries LLM and displays AI badge', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({
        reply: 'Frontier scanning in progress.',
        source: 'llm',
        model: 'llama-3.3-70b-versatile',
      }),
    });

    const { getByTestId, findByTestId } = render(
      <AssistantPanel
        status={{ row: 0, col: 0, progress: 30, batteryPct: 90 }}
        gatewayBase="http://test-gateway"
        fetchFn={mockFetch as any}
        {...defaultHandlers}
      />
    );

    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'how are decisions made?');
    fireEvent.press(getByTestId('assistant-mobile-send'));

    const badge = await findByTestId('assistant-source');
    expect(badge.props.children).toBe('AI');
    expect(getByTestId('assistant-mobile-reply').props.children).toBe('Frontier scanning in progress.');
    expect(defaultHandlers.stop).not.toHaveBeenCalled();
  });

  test('unavailable response shows offline badge and unavailable notice', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({
        reply: 'AI answers need a Groq key on the laptop',
        source: 'unavailable',
        model: null,
      }),
    });

    const { getByTestId, findByTestId } = render(
      <AssistantPanel
        status={{ row: 0, col: 0 }}
        gatewayBase="http://test-gateway"
        fetchFn={mockFetch as any}
        {...defaultHandlers}
      />
    );

    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'random unknown query');
    fireEvent.press(getByTestId('assistant-mobile-send'));

    const badge = await findByTestId('assistant-source');
    expect(badge.props.children).toBe('offline');
    const notice = await findByTestId('assistant-unavailable-data');
    expect(notice.props.children).toBe('AI answers need a Groq key on the laptop');
  });

  test('STOP immediately triggers stop callback and never calls LLM', () => {
    const mockFetch = jest.fn();
    const { getByTestId } = render(
      <AssistantPanel
        status={{ row: 0, col: 0 }}
        gatewayBase="http://test-gateway"
        fetchFn={mockFetch as any}
        {...defaultHandlers}
      />
    );

    fireEvent.press(getByTestId('assistant-mobile-stop'));
    expect(defaultHandlers.stop).toHaveBeenCalledTimes(1);
    expect(mockFetch).not.toHaveBeenCalled();
  });
});

// --- Echo agent panel (server gateway flow) ---------------------------------------

describe('Echo agent panel', () => {
  const handlers = { stop: jest.fn(), scan: jest.fn(), escape: jest.fn(), goto: jest.fn() };

  beforeEach(() => jest.clearAllMocks());

  test('estop words fire the stop handler directly and never reach the gateway', async () => {
    const mockFetch = jest.fn();
    const { getByTestId, queryByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'emergency');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    expect(handlers.stop).toHaveBeenCalledTimes(1);
    expect(mockFetch).not.toHaveBeenCalled();
    expect(queryByTestId('assistant-action-list')).toBeNull();
  });

  test('plain stop zeroes wheels locally, then asks the server fast path', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({ reply: 'Stopped.', source: 'fastpath', actions: [{ tool: 'stop', result: 'ok', elapsed_ms: 4 }], agent: {} }),
    });
    const { getByTestId, findByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'stop');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    // wheels zeroed through the teleop path...
    await waitFor(() => expect(mockFetch).toHaveBeenCalledWith('http://gw/ws/teleop', expect.anything()));
    // ...and the server fast path answered
    const status = await findByTestId('assistant-action-status-0');
    expect(status.props.children).toContain('STOP');
    expect(getByTestId('assistant-mobile-reply').props.children).toBe('Stopped.');
  });

  test('refused action card shows the why + fix', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({
        reply: "I can't see behind me... Turn 180 then go forward instead.",
        source: 'grammar',
        actions: [{ tool: 'move_back', result: 'refused', code: 'rear_unknown',
                   why: { en: 'no rear sonar' }, fix: { en: 'Turn 180 then go forward instead.' } }],
        agent: {},
      }),
    });
    const { getByTestId, findByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'go back');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    const card = await findByTestId('assistant-action-card-0');
    expect(card).toBeTruthy();
    expect(getByTestId('assistant-action-status-0').props.children).toContain('refused');
    expect(getByTestId('assistant-action-card-0').props.children).toBeTruthy();
  });

  test('plan card renders numbered steps and confirm posts the token', async () => {
    const turnFetch = { ok: true, json: async () => ({
      reply: 'Here is my plan - confirm to run it:',
      source: 'llm',
      actions: [],
      agent: { pending_plan: { steps: [{ tool: 'start_scan', label: 'Mapping started.' }, { tool: 'goto_cell', label: 'Going to row 1, column 1.' }], token: 'tok9' } },
    }) };
    const confirmFetch = { ok: true, json: async () => ({ reply: '1. Mapping started.\n2. Going.', source: 'confirm', actions: [], agent: {} }) };
    const calls: any[] = [];
    const mockFetch = jest.fn(async (url: string, init: any) => {
      calls.push([url, init]);
      return url.endsWith('/confirm') ? confirmFetch : turnFetch;
    });
    const { getByTestId, findByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'make two sweeps then head to the far corner');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    expect(await findByTestId('assistant-plan-card')).toBeTruthy();
    expect(getByTestId('assistant-plan-step-1').props.children.join('')).toContain('2. Going to row 1');
    fireEvent.press(getByTestId('assistant-plan-confirm'));
    await waitFor(() => expect(mockFetch).toHaveBeenCalledWith('http://gw/api/assistant/confirm', expect.anything()));
    const confirmCall = calls.find(([url]) => url.endsWith('/confirm'));
    expect(JSON.parse(confirmCall![1].body).token).toBe('tok9');
  });

  test('R33a: a one-step LLM confirm card renders its single step and confirm posts the token', async () => {
    const turnFetch = { ok: true, json: async () => ({
      reply: 'I understood: Turn right (90°) \u2014 Confirm / Cancel',
      source: 'llm',
      actions: [],
      agent: { pending_plan: { steps: [{ tool: 'turn', args: { angle_deg: 90 }, label: 'Turn right (90°)' }], token: 'one1tok', origin: 'llm' } },
    }) };
    const confirmFetch = { ok: true, json: async () => ({ reply: '1. Turning right 90°.', source: 'confirm', actions: [], agent: {} }) };
    const calls: any[] = [];
    const mockFetch = jest.fn(async (url: string, init: any) => {
      calls.push([url, init]);
      return url.endsWith('/confirm') ? confirmFetch : turnFetch;
    });
    const { getByTestId, findByTestId, queryByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'swing us a quarter turn');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    expect(await findByTestId('assistant-plan-card')).toBeTruthy();
    expect(getByTestId('assistant-plan-step-0').props.children.join('')).toContain('1. Turn right (90°)');
    expect(queryByTestId('assistant-plan-step-1')).toBeNull();
    fireEvent.press(getByTestId('assistant-plan-confirm'));
    await waitFor(() => expect(mockFetch).toHaveBeenCalledWith('http://gw/api/assistant/confirm', expect.anything()));
    expect(JSON.parse(calls.find(([url]) => url.endsWith('/confirm'))![1].body).token).toBe('one1tok');
  });

  test('R33a: a question answer (readiness offer) shows text only - no plan card', async () => {
    const mockFetch = jest.fn().mockResolvedValue({ ok: true, json: async () => ({
      reply: "Yes \u2014 the robot is armed and placed. Say 'map the maze' to start.",
      source: 'grammar',
      actions: [{ tool: 'get_status', args: {}, result: 'ok', origin: 'grammar' }],
      agent: { pending_arm: false, pending_plan: null },
    }) });
    const { getByTestId, findAllByText, queryByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'are we ready to start mapping?');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    expect((await findAllByText(/Say 'map the maze' to start/)).length).toBeGreaterThan(0);
    expect(queryByTestId('assistant-plan-card')).toBeNull();
  });

  test('arm proposal card confirms through /api/assistant/confirm', async () => {
    const mockFetch = jest.fn().mockResolvedValue({
      ok: true,
      json: async () => ({ reply: 'Motors are disarmed. Say arm and confirm.', source: 'grammar',
        actions: [{ tool: 'turn', result: 'refused', code: 'not_armed', why: { en: 'Motors are disarmed.' }, fix: { en: "Say 'arm' and confirm." } }],
        agent: { pending_arm: true, pending_plan: null } }),
    });
    const { getByTestId, findByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'turn right');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    expect(await findByTestId('assistant-arm-card')).toBeTruthy();
    fireEvent.press(getByTestId('assistant-arm-confirm'));
    await waitFor(() => expect(mockFetch).toHaveBeenCalledWith('http://gw/api/assistant/confirm', expect.anything()));
  });

  test('gateway without the agent endpoint falls back to the legacy local flow', async () => {
    const mockFetch = jest.fn()
      .mockResolvedValueOnce({ ok: false })                                     // turn -> 404
      .mockResolvedValueOnce({ ok: true, json: async () => ({ reply: 'AI is offline here.', source: 'fallback', model: null }) });
    const { getByTestId, findByTestId } = render(
      <AssistantPanel status={{ row: 0, col: 0 }} rows={4} cols={4} gatewayBase="http://gw" fetchFn={mockFetch as any} {...handlers} />
    );
    fireEvent.changeText(getByTestId('assistant-mobile-input'), 'something unmatched entirely');
    fireEvent.press(getByTestId('assistant-mobile-send'));
    const badge = await findByTestId('assistant-source');
    expect(badge.props.children).toBe('offline');
  });
});
