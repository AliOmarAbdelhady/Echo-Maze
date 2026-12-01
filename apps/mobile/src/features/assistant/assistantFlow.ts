import type { Intent } from '@rc-car/assistant-core';
import { EMERGENCY_WORDS, STOP_WORDS } from '@rc-car/assistant-core';

export interface AssistantStatus {
  row?: number;
  col?: number;
  progress?: number;
  batteryPct?: number;
}
export interface AssistantStepState { pendingAction?: Intent }
export interface AssistantActionHandlers {
  stop: () => void;
  scan: () => void;
  escape: () => void;
  goto: (row: number, col: number) => void;
}

// --- Echo agent (server gateway) -------------------------------------------------

/** Client-side duplicate of the server fast path (design decision 2026-11-23,
 * change #6): must work with the LLM and the gateway down. Word-boundary match
 * mirroring parseIntent: "please stop" is NOT an emergency. */
export function clientSafetyKind(text: string): 'estop' | 'stop' | null {
  const normalized = (text || '')
    .toLowerCase()
    .replace(/[\u064B-\u065F\u0670\u0640]/g, '')
    .replace(/[٠-٩]/g, (d) => String('٠١٢٣٤٥٦٧٨٩'.indexOf(d)))
    .replace(/[^\p{L}\p{N}\s-]/gu, ' ')
    .replace(/\s+/g, ' ')
    .trim();
  if (!normalized) return null;
  if (/(?:^| )(?:e-stop|estop|e stop|emergency(?: stop)?)(?: |$)/u.test(normalized)) return 'estop';
  if (EMERGENCY_WORDS.some((w) => /[\u0600-\u06ff]/u.test(w) && normalized.includes(w))) return 'estop';
  if (STOP_WORDS.some((w) => new RegExp(`(?:^| )${w}(?: |$)`, 'u').test(normalized))) return 'stop';
  return null;
}

export interface AgentActionRecord {
  tool: string;
  args?: Record<string, unknown>;
  result: 'ok' | 'refused' | string;
  code?: string;
  why?: { en?: string; ar?: string };
  fix?: { en?: string; ar?: string };
  elapsed_ms?: number;
}

export interface AgentTurnResult {
  reply: string;
  source: string;             // llm | grammar | fastpath | fallback | unavailable
  model?: string | null;
  isUnavailable: boolean;
  actions: AgentActionRecord[];
  agent?: {
    pending_arm?: boolean;
    pending_plan?: { steps: Array<{ tool: string; args?: Record<string, unknown>; label: string }>; token: string } | null;
    tool_log?: Array<{ t?: number; tool: string; result?: unknown }>;
    messages?: Array<{ role: string; content: string }>;
  };
}

/** One agent turn on the server. Returns null when the gateway/agent endpoint
 * is unavailable (caller falls back to the legacy local flow). */
export async function submitAssistantTurn(
  gatewayBase: string,
  text: string,
  locale = 'en-US',
  clientId = 'mobile_assistant',
  fetchFn: typeof fetch = fetch,
): Promise<AgentTurnResult | null> {
  try {
    const res = await fetchFn(`${gatewayBase || ''}/api/assistant/turn`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ text, locale, client_id: clientId }),
    });
    if (!res.ok) return null;                       // old bridge without the agent
    const data = await res.json();
    return {
      reply: data.reply || '',
      source: data.source || 'llm',
      model: data.model ?? null,
      isUnavailable: data.source === 'unavailable',
      actions: Array.isArray(data.actions) ? data.actions : [],
      agent: data.agent,
    };
  } catch {
    return null;
  }
}

/** Owner's single tap: confirm or cancel a pending plan / arm proposal. */
export async function confirmAssistant(
  gatewayBase: string,
  decision: 'confirm' | 'cancel',
  token: string | null,
  locale = 'en-US',
  clientId = 'mobile_assistant',
  fetchFn: typeof fetch = fetch,
): Promise<AgentTurnResult | null> {
  try {
    const res = await fetchFn(`${gatewayBase || ''}/api/assistant/confirm`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ decision, token, locale, client_id: clientId }),
    });
    if (!res.ok) return null;
    const data = await res.json();
    return {
      reply: data.reply || '',
      source: 'confirm',
      model: null,
      isUnavailable: false,
      actions: Array.isArray(data.actions) ? data.actions : [],
      agent: data.agent,
    };
  } catch {
    return null;
  }
}

/** Offline-stop assist: zero the wheels through the same teleop path the D-pad
   uses (allowed without a lease; zeros always pass the gate). */
export async function zeroDrive(
  gatewayBase: string,
  clientId = 'mobile_assistant',
  fetchFn: typeof fetch = fetch,
): Promise<void> {
  try {
    await fetchFn(`${gatewayBase || ''}/ws/teleop`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ client_id: clientId, seq: 0, vx: 0, wz: 0, ttl_ms: 300 }),
    });
  } catch {
    /* offline: nothing more we can do honestly */
  }
}

export function assistantStep(state: AssistantStepState, intent: Intent, status: AssistantStatus = {}) {
  if (intent.kind === 'stop') return { reply: 'Stopping now.', state: {}, action: 'stop' as const };
  if (intent.kind === 'confirm') {
    const action = state.pendingAction;
    if (!action || !['scan', 'escape', 'goto'].includes(action.kind)) return { reply: 'There is no pending action to confirm.', state: {} };
    return { reply: 'Confirmed.', state: {}, action };
  }
  if (intent.kind === 'cancel') return { reply: 'Cancelled.', state: {} };
  if (['scan', 'escape', 'goto'].includes(intent.kind)) return { reply: 'Please confirm this action before it starts.', state: { pendingAction: intent } };
  switch (intent.kind) {
    case 'where': return { reply: status.row !== undefined && status.col !== undefined ? `Current position: row ${status.row + 1}, column ${status.col + 1}.` : 'Current position is not available.', state: {} };
    case 'progress': return { reply: status.progress !== undefined ? `Progress: ${status.progress}%.` : 'Progress is not available.', state: {} };
    case 'battery': return { reply: status.batteryPct !== undefined ? `Battery: ${status.batteryPct}%.` : 'Battery status is not available.', state: {} };
    case 'help': return { reply: 'Try scan, escape, go to a row and column, where am I, progress, or battery.', state: {} };
    default: return { reply: 'I did not understand. Try asking for help.', state: {} };
  }
}

export function executeAssistantAction(action: Intent, handlers: AssistantActionHandlers) {
  if (action.kind === 'scan') handlers.scan();
  else if (action.kind === 'escape') handlers.escape();
  else if (action.kind === 'goto') handlers.goto(action.row, action.col);
}

export async function queryAssistantAsk(
  gatewayBase: string,
  question: string,
  locale = 'en-US',
  fetchFn: typeof fetch = fetch,
): Promise<{ reply: string; source: 'AI' | 'offline'; isUnavailable: boolean; rawSource?: string }> {
  try {
    const url = `${gatewayBase || ''}/api/assistant/ask`;
    const res = await fetchFn(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ question, locale }),
    });
    if (!res.ok) {
      return { reply: 'AI assistant is currently offline.', source: 'offline', isUnavailable: false, rawSource: 'fallback' };
    }
    const data = await res.json();
    const isUnavailable = data.source === 'unavailable';
    const sourceBadge: 'AI' | 'offline' = data.source === 'llm' ? 'AI' : 'offline';
    return {
      reply: data.reply || (isUnavailable ? 'AI answers need a Groq key on the laptop' : 'AI assistant is currently offline.'),
      source: sourceBadge,
      isUnavailable,
      rawSource: data.source,
    };
  } catch {
    return { reply: 'AI assistant is currently offline.', source: 'offline', isUnavailable: false, rawSource: 'fallback' };
  }
}
