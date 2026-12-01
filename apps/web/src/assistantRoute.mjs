/** Route parsed intents without performing side effects; STOP is always immediate. */
export function assistantRoute(intent, status = {}) {
  if (!intent || typeof intent.kind !== 'string') return { kind: 'unknown', reply: 'I did not understand that request. Try asking for help.', needsLlm: true };
  if (intent.kind === 'stop') return { kind: 'stop', intent, needsLlm: false };
  if (intent.kind === 'confirm') return { kind: 'confirm', action: 'confirm', needsLlm: false };
  if (intent.kind === 'cancel') return { kind: 'confirm', action: 'cancel', needsLlm: false };
  if (['scan', 'escape', 'goto'].includes(intent.kind)) return { kind: 'confirm', action: intent, needsLlm: false };
  if (intent.kind === 'compound') return { kind: 'answer', reply: 'Chained commands (one then another) run on the newest bridge. Here, ask for one step at a time.', needsLlm: false };
  if (intent.kind === 'where') {
    const pose = status.pose;
    return { kind: 'answer', reply: pose ? `Current position: row ${pose.row + 1}, column ${pose.col + 1}.` : 'Current position is not available.', needsLlm: false };
  }
  if (intent.kind === 'why') return { kind: 'answer', reply: status.lastDecision?.why || 'There is no recent decision explanation.', needsLlm: false };
  if (intent.kind === 'progress') return { kind: 'answer', reply: status.coverage != null ? `Scan progress: ${status.coverage}%.` : 'Scan progress is not available.', needsLlm: false };
  if (intent.kind === 'battery') return { kind: 'answer', reply: status.batteryPct != null ? `Battery: ${status.batteryPct}%.` : 'Battery status is not available.', needsLlm: false };
  if (intent.kind === 'help') return { kind: 'answer', reply: 'Ask me to scan, escape, go to a cell, or ask where the robot is, its progress, or battery.', needsLlm: false };
  return { kind: 'unknown', reply: 'I did not understand that request. Try asking for help.', needsLlm: true };
}

/** Check if intent is a safety-critical command or deterministic action that must never go to LLM. */
export function isDeterministicIntent(intent) {
  if (!intent || typeof intent.kind !== 'string') return false;
  return ['stop', 'confirm', 'cancel', 'scan', 'escape', 'goto', 'where', 'why', 'progress', 'battery', 'help'].includes(intent.kind);
}

/** Query the optional assistant LLM endpoint for unknown questions. */
export async function queryAssistantAsk(question, locale = 'en-US', fetchFn = fetch, baseUrl = '') {
  try {
    const res = await fetchFn(`${baseUrl}/api/assistant/ask`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ question, locale }),
    });
    if (!res.ok) {
      return {
        reply: 'AI assistant is currently offline.',
        source: 'offline',
        rawSource: 'fallback',
        isUnavailable: false,
      };
    }
    const data = await res.json();
    const isUnavailable = data.source === 'unavailable';
    const sourceBadge = data.source === 'llm' ? 'AI' : 'offline';
    return {
      reply: data.reply || (isUnavailable ? 'AI answers need a Groq key on the laptop' : 'AI assistant is currently offline.'),
      source: sourceBadge,
      rawSource: data.source,
      isUnavailable,
      model: data.model,
    };
  } catch (err) {
    return {
      reply: 'AI assistant is currently offline.',
      source: 'offline',
      rawSource: 'fallback',
      isUnavailable: false,
    };
  }
}
