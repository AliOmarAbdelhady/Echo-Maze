/**
 * assistantAgent.mjs — Echo agent client for the web cockpit (AI agent step
 * (c) of the assistant design. Mirrors the accepted mobile interaction model
 * (apps/mobile/src/features/assistant/assistantFlow.ts): one server turn per
 * utterance, plan/arm confirm cards with a single-use token, a client-side
 * safety duplicate that works with the gateway down, and the legacy
 * /api/assistant/ask flow as fallback on old bridges.
 *
 * Pure logic lives here (no React, no DOM) so node:test covers the token
 * flows, the safety intercept and the refused-action view without a browser.
 */
import { EMERGENCY_WORDS, STOP_WORDS } from '@rc-car/assistant-core';

// --- client-side safety duplicate ---------------------------------------------

/** Client-side duplicate of the server fast path (design decision
 * 2026-11-23, change #6): must work with the LLM and the gateway down.
 * Word-boundary match mirroring parseIntent: "please stop" is NOT an
 * emergency. Byte-identical rule set to the mobile clientSafetyKind. */
export function clientSafetyKind(text) {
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

// --- agent turn / confirm / halt ------------------------------------------------

/** Normalize a gateway /api/assistant/turn|confirm response body. */
export function normalizeTurnResult(data) {
  return {
    reply: data?.reply || '',
    source: data?.source || 'llm',
    model: data?.model ?? null,
    isUnavailable: data?.source === 'unavailable',
    actions: Array.isArray(data?.actions) ? data.actions : [],
    agent: data?.agent,
  };
}

/** One agent turn on the server. Returns null when the gateway/agent endpoint
 * is unavailable (404 on old bridges, network down) — the caller then falls
 * back to the legacy local flow. */
export async function submitAssistantTurn(gatewayBase, text, locale = 'en-US', clientId = 'web_assistant', fetchFn = fetch) {
  try {
    const res = await fetchFn(`${gatewayBase || ''}/api/assistant/turn`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ text, locale, client_id: clientId }),
    });
    if (!res.ok) return null; // old bridge without the agent
    return normalizeTurnResult(await res.json());
  } catch {
    return null;
  }
}

/** Owner's single tap: confirm or cancel a pending plan (token) / arm
 * proposal (token null). Returns null when unreachable. */
export async function confirmAssistant(gatewayBase, decision, token, locale = 'en-US', clientId = 'web_assistant', fetchFn = fetch) {
  try {
    const res = await fetchFn(`${gatewayBase || ''}/api/assistant/confirm`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ decision, token: token ?? null, locale, client_id: clientId }),
    });
    if (!res.ok) return null;
    return normalizeTurnResult(await res.json());
  } catch {
    return null;
  }
}

/** Offline-stop assist: zero the wheels through the same teleop path the
 * D-pad uses (allowed without a lease; zeros always pass the gate). */
export async function zeroDrive(gatewayBase, clientId = 'web_assistant', fetchFn = fetch) {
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

/** Cancel on an action card = the halt tool = STOP (never the E-STOP latch):
 * zero the wheels locally first, then let the server stop fast path run the
 * full stop semantics (agent HALT + autonomy takeover). */
export async function haltRunningAction(gatewayBase, locale = 'en-US', clientId = 'web_assistant', fetchFn = fetch) {
  await zeroDrive(gatewayBase, clientId, fetchFn);
  return submitAssistantTurn(gatewayBase, 'stop', locale, clientId, fetchFn);
}

// --- pure card/view derivation ---------------------------------------------------

export function planCardFromAgent(agent) {
  const p = agent?.pending_plan;
  if (!p || !Array.isArray(p.steps) || p.steps.length === 0 || !p.token) return null;
  return { steps: p.steps.map((s) => ({ tool: s.tool, args: s.args, label: s.label })), token: p.token };
}

export function armProposalFromAgent(agent) {
  return Boolean(agent?.pending_arm);
}

export function toolLogFromAgent(agent, keep = 20) {
  if (!agent || !Array.isArray(agent.tool_log)) return [];
  return agent.tool_log.slice(-keep);
}

/** Fold one turn/confirm result into the panel's card state (pure — this is
 * the plan-token and arm-card lifecycle the unit tests drive). */
export function applyAgentTurn(prev, turn) {
  const agent = turn?.agent;
  return {
    plan: planCardFromAgent(agent),
    pendingArm: armProposalFromAgent(agent),
    actions: Array.isArray(turn?.actions) ? turn.actions : [],
    toolLog: agent ? toolLogFromAgent(agent) : (prev?.toolLog || []),
    source: turn?.source || null,
    isUnavailable: Boolean(turn?.isUnavailable),
  };
}

/** Long-running mode tools: the turn returns as soon as they START; live
 * status comes from the `agent` frames / autonomy stage after that. */
const RUNNING_STAGES = {
  start_scan: ['SCANNING'],
  start_escape: ['ESCAPING'],
  goto_cell: ['NAVIGATING'],
};
const FINISHED_STAGES = {
  start_scan: ['SCAN_COMPLETE', 'SCAN_INCOMPLETE', 'SCAN_PAUSED'],
  start_escape: ['ESCAPED', 'FAULT'],
  goto_cell: ['ARRIVED', 'FAULT'],
};

/** Live card status from the current autonomy stage, or null to keep the
 * turn-result status. */
export function liveStatusFor(tool, stage) {
  if (RUNNING_STAGES[tool]?.includes(stage)) return 'running';
  if (FINISHED_STAGES[tool]?.includes(stage)) return 'done';
  return null;
}

/** Pick the locale string from a bilingual {en, ar} server field. */
export function biField(field, locale) {
  if (!field || typeof field !== 'object') return '';
  return field[locale === 'ar' ? 'ar' : 'en'] || field.en || field.ar || '';
}

/** View model for one action card: status (queued/running/done/refused) plus
 * the refusal reason (WHY) and the fix (HOW TO FIX), localized. */
export function agentActionView(record, locale = 'en', liveStage = null) {
  const tool = record?.tool || '';
  let status;
  if (record?.result === 'refused') status = 'refused';
  else if (record?.result === 'queued') status = 'queued';
  else status = liveStatusFor(tool, liveStage) || 'done';
  return {
    tool,
    status,
    why: status === 'refused' ? biField(record?.why, locale) : '',
    fix: status === 'refused' ? biField(record?.fix, locale) : '',
    elapsedMs: typeof record?.elapsed_ms === 'number' ? record.elapsed_ms : null,
  };
}

export const TOOL_KEYS = [
  'move_forward', 'move_back', 'turn', 'halt', 'start_scan', 'pause_scan',
  'start_escape', 'goto_cell', 'set_mode_manual', 'get_status', 'get_map',
  'get_decisions', 'get_maze_parts', 'request_arm', 'disarm', 'export_map',
  'stop', 'estop', 'arm', 'progress',
];

/** Arabic-Indic digits for Arabic labels (matches the server's bilingual
 * lines, which speak cells 1-based). */
export function localizeDigits(value, locale) {
  const text = String(value);
  if (locale !== 'ar') return text;
  const map = { 0: '٠', 1: '١', 2: '٢', 3: '٣', 4: '٤', 5: '٥', 6: '٦', 7: '٧', 8: '٨', 9: '٩' };
  return text.replace(/[0-9]/g, (d) => map[d]);
}

/** Forward-distance label key with number agreement (rework 3 item 10):
 *  English gains the unit (1 cell / 2 cells / N cells); Arabic uses the
 *  correct form خلية واحدة / خليتين / خلايا / خلية instead of the old
 *  slash form «خلية/خلايا». */
export function forwardCellsKey(cells) {
  const n = Number(cells ?? 1);
  if (n === 1) return 'assistant.forwardCellsOne';
  if (n === 2) return 'assistant.forwardCellsTwo';
  if (n >= 3 && n <= 10) return 'assistant.forwardCellsFew';
  return 'assistant.forwardCellsMany';
}

/** Human label for an action card / plan step, composed through the injected
 * translator so every string lives in en.ts/ar.ts. Direction words come from
 * the table as words (never mirrored glyphs); cells are spoken 1-based like
 * the owner says them. Unknown tools fall back to the raw (Latin) tool name
 * for BidiText isolation. */
export function actionLabel(record, locale = 'en', t = (key, params) => (params ? `${key} ${JSON.stringify(params)}` : key)) {
  const tool = record?.tool || '';
  const args = record?.args || {};
  if (tool === 'move_forward') {
    const cells = Number(args.cells ?? 1);
    return t(forwardCellsKey(cells), { n: localizeDigits(cells, locale) });
  }
  if (tool === 'move_back') return t('assistant.backCell');
  if (tool === 'turn') {
    const angle = Number(args.angle_deg ?? 90);
    if (angle === 180) return t('assistant.turnAround');
    const dirKey = angle < 0 ? 'assistant.dirLeft' : 'assistant.dirRight';
    return t('assistant.turnDir', { dir: t(dirKey), n: localizeDigits(Math.abs(angle), locale) });
  }
  if (tool === 'goto_cell') {
    return t('assistant.gotoCell', {
      row: localizeDigits((args.row ?? 0) + 1, locale),
      col: localizeDigits((args.col ?? 0) + 1, locale),
    });
  }
  if (TOOL_KEYS.includes(tool)) return t(`assistant.tools.${tool}`);
  return tool;
}

/** One `[AGENT] tool=… args=… result=…` log line (spec §4.8 format). */
export function formatToolLogLine(entry) {
  const tool = entry?.tool || '?';
  let args = '{}';
  try {
    args = JSON.stringify(entry?.args ?? {});
  } catch {
    /* keep {} */
  }
  const r = entry?.result;
  let word = 'ok';
  if (typeof r === 'string') word = r;
  else if (r && typeof r === 'object') {
    if (typeof r.result === 'string') word = r.result;
    else if ('en' in r || 'ar' in r) word = 'progress';
  }
  return `[AGENT] tool=${tool} args=${args} result=${word}`;
}

export function isArabicText(text) {
  return /[\u0600-\u06ff]/u.test(text || '');
}

/** Source badge word (spec §6: AI | grammar | fastpath | offline). Owner
 * confirm taps carry no badge — the reply speaks for the action. */
export function sourceBadge(source, isUnavailable = false) {
  if (isUnavailable || source === 'fallback') return 'offline';
  if (source === 'llm') return 'AI';
  if (source === 'grammar' || source === 'fastpath') return source;
  return null;
}
