import React, { useRef, useState } from 'react';
import { View, Text, TextInput, TouchableOpacity, StyleSheet } from 'react-native';
import { describeIntent, parseIntent } from '@rc-car/assistant-core';
import type { Intent } from '@rc-car/assistant-core';
import { theme } from '../../theme';
import {
  assistantStep,
  clientSafetyKind,
  confirmAssistant,
  executeAssistantAction,
  queryAssistantAsk,
  submitAssistantTurn,
  zeroDrive,
  type AgentActionRecord,
  type AgentTurnResult,
  type AssistantActionHandlers,
  type AssistantStatus,
} from './assistantFlow';

interface Props extends AssistantActionHandlers {
  status: AssistantStatus;
  rows?: number;
  cols?: number;
  gatewayBase?: string;
  fetchFn?: typeof fetch;
}

interface ChatLine {
  role: 'user' | 'echo';
  text: string;
}

interface PendingPlan {
  steps: Array<{ tool: string; label: string }>;
  token: string;
}

const TOOL_LABELS: Record<string, string> = {
  move_forward: 'Forward', move_back: 'Back', turn: 'Turn', halt: 'Stop',
  start_scan: 'Scan', pause_scan: 'Pause scan', start_escape: 'Escape',
  goto_cell: 'Go to cell', set_mode_manual: 'Manual', get_status: 'Status',
  get_map: 'Map', get_decisions: 'Why', get_maze_parts: 'Maze part',
  request_arm: 'Arm proposal', disarm: 'Disarm', export_map: 'Export map',
  stop: 'STOP', estop: 'E-STOP', arm: 'Arm',
};

function isArabicText(text: string): boolean {
  return /[\u0600-\u06ff]/u.test(text || '');
}

export function AssistantPanel({
  status,
  rows,
  cols,
  stop,
  scan,
  escape,
  goto,
  gatewayBase = 'http://127.0.0.1:8080',
  fetchFn = fetch,
}: Props) {
  const [input, setInput] = useState('');
  const [chat, setChat] = useState<ChatLine[]>([{ role: 'echo', text: 'Talk to the car.' }]);
  const [pending, setPending] = useState<Intent | undefined>();           // legacy fallback card
  const [plan, setPlan] = useState<PendingPlan | null>(null);
  const [pendingArm, setPendingArm] = useState(false);
  const [lastActions, setLastActions] = useState<AgentActionRecord[]>([]);
  const [source, setSource] = useState<'AI' | 'offline' | undefined>();
  const [isUnavailable, setIsUnavailable] = useState(false);
  const [showToolLog, setShowToolLog] = useState(false);
  const [toolLog, setToolLog] = useState<Array<{ t?: number; tool: string }>>([]);
  const clientId = useRef(`mobile_assistant_${Math.random().toString(36).slice(2, 8)}`).current;

  const push = (line: ChatLine) => setChat((prev) => [...prev.slice(-19), line]);
  const say = (text: string) => push({ role: 'echo', text });

  const applyTurn = (result: AgentTurnResult, locale: string) => {
    setLastActions(result.actions || []);
    if (result.agent) {
      const p = result.agent.pending_plan;
      setPlan(p && p.steps && p.steps.length ? { steps: p.steps, token: p.token } : null);
      setPendingArm(Boolean(result.agent.pending_arm));
      if (Array.isArray(result.agent.tool_log)) setToolLog(result.agent.tool_log.slice(-20));
    } else {
      setPlan(null);
      setPendingArm(false);
    }
    setSource(result.source === 'llm' ? 'AI' : result.source === 'fallback' || result.isUnavailable ? 'offline' : undefined);
    setIsUnavailable(result.isUnavailable);
    say(result.reply || (locale.startsWith('ar') ? 'تم.' : 'Done.'));
  };

  const send = async () => {
    const text = input.trim();
    if (!text) return;
    setInput('');
    push({ role: 'user', text });
    const locale = isArabicText(text) ? 'ar-EG' : 'en-US';

    // Client-side safety duplicate (works with the LLM/gateway down):
    // e-stop -> direct E-STOP; plain stop -> zero wheels NOW, then let the
    // server fast path do the full stop semantics.
    const safety = clientSafetyKind(text);
    if (safety === 'estop') {
      setSource(undefined);
      setIsUnavailable(false);
      setPlan(null);
      setPendingArm(false);
      setLastActions([]);
      stop();
      say(locale.startsWith('ar') ? 'إيقاف طارئ فوري.' : 'Immediate E-STOP.');
      return;
    }
    if (safety === 'stop') {
      void zeroDrive(gatewayBase, clientId, fetchFn);
    }

    // Echo agent on the server (one authority: same executor as the web).
    const turn = await submitAssistantTurn(gatewayBase, text, locale, clientId, fetchFn);
    if (turn) {
      applyTurn(turn, locale);
      return;
    }

    // Legacy fallback: old bridge without /api/assistant/turn.
    const intent = parseIntent(text, { rows, cols });
    if (intent.kind === 'unknown') {
      const askResult = await queryAssistantAsk(gatewayBase, text, locale, fetchFn);
      setSource(askResult.source);
      setIsUnavailable(askResult.isUnavailable);
      say(askResult.reply);
      return;
    }
    setSource(undefined);
    setIsUnavailable(false);
    const result = assistantStep({ pendingAction: pending }, intent, status);
    setPending(result.state.pendingAction);
    if (result.action === 'stop') stop();
    else if (result.action && typeof result.action !== 'string') {
      executeAssistantAction(result.action as Intent, { stop, scan, escape, goto });
    }
    say(result.state.pendingAction ? `${describeIntent(intent, locale.startsWith('ar') ? 'ar' : 'en')} Confirm to proceed.` : result.reply);
  };

  const confirmPlan = async (decision: 'confirm' | 'cancel') => {
    const token = plan?.token ?? null;
    setSource(undefined);
    const result = await confirmAssistant(gatewayBase, decision, token, 'en-US', clientId, fetchFn);
    if (result) {
      applyTurn(result, 'en-US');
    } else {
      setPlan(null);
      say(decision === 'confirm' ? 'Confirmation could not reach the car.' : 'Cancelled.');
    }
  };

  const confirmArm = async (decision: 'confirm' | 'cancel') => {
    setSource(undefined);
    const result = await confirmAssistant(gatewayBase, decision, null, 'en-US', clientId, fetchFn);
    if (result) {
      applyTurn(result, 'en-US');
    } else {
      setPendingArm(false);
      say(decision === 'confirm' ? 'Arm confirmation could not reach the car.' : 'Cancelled.');
    }
  };

  const legacyConfirm = () => {
    if (!pending) return;
    setSource(undefined);
    setIsUnavailable(false);
    const result = assistantStep({ pendingAction: pending }, { kind: 'confirm' }, status);
    setPending(undefined);
    if (result.action) executeAssistantAction(result.action as Intent, { stop, scan, escape, goto });
    say(result.reply);
  };

  const legacyCancel = () => {
    setPending(undefined);
    setSource(undefined);
    setIsUnavailable(false);
    say(assistantStep({ pendingAction: pending }, { kind: 'cancel' }, status).reply);
  };

  const renderAction = (action: AgentActionRecord, index: number) => {
    const refused = action.result === 'refused';
    const why = action.why?.en || '';
    const fix = action.fix?.en || '';
    return (
      <View key={`${action.tool}-${index}`} testID={`assistant-action-card-${index}`} style={styles.actionCard}>
        <Text testID={`assistant-action-status-${index}`} style={[styles.actionTitle, refused && styles.actionRefused]}>
          {TOOL_LABELS[action.tool] || action.tool}: {refused ? 'refused' : 'ok'}
          {action.elapsed_ms != null ? ` · ${Math.round(action.elapsed_ms)} ms` : ''}
        </Text>
        {refused && why ? <Text style={styles.actionWhy}>{why} {fix}</Text> : null}
      </View>
    );
  };

  const lastEcho = [...chat].reverse().find((l) => l.role === 'echo');
  const lastEchoIndex = lastEcho ? chat.map((l) => l.role).lastIndexOf('echo') : -1;
  const historyLines = chat
    .map((line, index) => ({ line, index }))
    .filter(({ index }) => index !== lastEchoIndex)
    .slice(-6);

  return (
    <View style={styles.card}>
      <Text style={styles.title}>Talk to the car</Text>
      <TouchableOpacity testID="assistant-mobile-stop" accessibilityRole="button" accessibilityLabel="Stop or E-Stop motors" onPress={stop} style={styles.stop}>
        <Text style={styles.stopText}>STOP / E-STOP</Text>
      </TouchableOpacity>
      <View style={styles.row}>
        <TextInput
          testID="assistant-mobile-input"
          accessibilityLabel="Type assistant command"
          value={input}
          onChangeText={setInput}
          placeholder="Type a command"
          placeholderTextColor={theme.colors.textMuted}
          style={styles.input}
        />
        <TouchableOpacity testID="assistant-mobile-send" accessibilityRole="button" accessibilityLabel="Send command" onPress={send} style={styles.send}>
          <Text style={styles.sendText}>Send</Text>
        </TouchableOpacity>
      </View>

      <View testID="assistant-messages" style={styles.messages}>
        {historyLines.map(({ line, index }) => (
          <Text
            key={index}
            testID={line.role === 'user' ? 'assistant-chat-user' : 'assistant-chat-echo'}
            style={[styles.chatLine, line.role === 'user' ? styles.chatUser : styles.chatEcho,
              isArabicText(line.text) ? { textAlign: 'right' } : null]}
          >
            {line.text}
          </Text>
        ))}
      </View>

      <View style={styles.replyContainer}>
        <Text testID="assistant-mobile-reply" style={[styles.reply, isArabicText(lastEcho?.text || '') ? { textAlign: 'right' } : null]}>
          {lastEcho?.text || ''}
        </Text>
        {source ? (
          <Text testID="assistant-source" style={styles.sourceBadge}>
            {source}
          </Text>
        ) : null}
      </View>

      {isUnavailable ? (
        <Text testID="assistant-unavailable-data" style={styles.unavailableNotice}>
          AI answers need a Groq key on the laptop
        </Text>
      ) : null}

      {lastActions.length > 0 && (
        <View testID="assistant-action-list" style={styles.actionList}>
          {lastActions.map(renderAction)}
        </View>
      )}

      {pendingArm && (
        <View testID="assistant-arm-card" style={styles.confirmCard}>
          <Text style={styles.reply}>Arm the motors?</Text>
          <View style={styles.row}>
            <TouchableOpacity testID="assistant-arm-confirm" accessibilityRole="button" accessibilityLabel="Confirm arm" onPress={() => confirmArm('confirm')} style={styles.send}>
              <Text style={styles.sendText}>Arm</Text>
            </TouchableOpacity>
            <TouchableOpacity testID="assistant-arm-cancel" accessibilityRole="button" accessibilityLabel="Cancel arm" onPress={() => confirmArm('cancel')} style={styles.cancel}>
              <Text style={styles.sendText}>Cancel</Text>
            </TouchableOpacity>
          </View>
        </View>
      )}

      {plan && plan.steps && plan.steps.length > 0 && (
        <View testID="assistant-plan-card" style={styles.confirmCard}>
          <Text style={styles.reply}>Plan:</Text>
          {plan.steps.map((s, i) => (
            <Text key={i} testID={`assistant-plan-step-${i}`} style={styles.planStep}>{i + 1}. {s.label}</Text>
          ))}
          <View style={styles.row}>
            <TouchableOpacity testID="assistant-plan-confirm" accessibilityRole="button" accessibilityLabel="Confirm plan" onPress={() => confirmPlan('confirm')} style={styles.send}>
              <Text style={styles.sendText}>Confirm</Text>
            </TouchableOpacity>
            <TouchableOpacity testID="assistant-plan-cancel" accessibilityRole="button" accessibilityLabel="Cancel plan" onPress={() => confirmPlan('cancel')} style={styles.cancel}>
              <Text style={styles.sendText}>Cancel</Text>
            </TouchableOpacity>
          </View>
        </View>
      )}

      {pending && (
        <View style={styles.confirmCard} testID="assistant-mobile-confirm-card">
          <Text style={styles.reply}>{describeIntent(pending)}</Text>
          <View style={styles.row}>
            <TouchableOpacity testID="assistant-mobile-confirm" accessibilityRole="button" accessibilityLabel="Confirm action" onPress={legacyConfirm} style={styles.send}>
              <Text style={styles.sendText}>Confirm</Text>
            </TouchableOpacity>
            <TouchableOpacity testID="assistant-mobile-cancel" accessibilityRole="button" accessibilityLabel="Cancel action" onPress={legacyCancel} style={styles.cancel}>
              <Text style={styles.sendText}>Cancel</Text>
            </TouchableOpacity>
          </View>
        </View>
      )}

      {toolLog.length > 0 && (
        <View style={styles.toolLogWrap}>
          <TouchableOpacity testID="assistant-tool-log-toggle" accessibilityRole="button" accessibilityLabel="Toggle tool log" onPress={() => setShowToolLog((v) => !v)}>
            <Text style={styles.toolLogToggle}>{showToolLog ? 'Hide' : 'Show'} tool log ({toolLog.length})</Text>
          </TouchableOpacity>
          {showToolLog && (
            <View testID="assistant-tool-log" style={styles.toolLog}>
              {toolLog.map((entry, i) => (
                <Text key={i} style={styles.toolLogLine}>{entry.tool}</Text>
              ))}
            </View>
          )}
        </View>
      )}
    </View>
  );
}

const styles = StyleSheet.create({
  card: {
    backgroundColor: theme.colors.bgCard,
    borderColor: theme.colors.border,
    borderWidth: 1,
    borderRadius: theme.radius.lg,
    padding: 16,
    marginVertical: 12,
  },
  title: {
    color: theme.colors.textMain,
    fontSize: theme.typography.sizes.lg,
    fontWeight: '700',
    marginBottom: 12,
  },
  stop: {
    backgroundColor: theme.colors.danger,
    minHeight: 52,
    alignItems: 'center',
    justifyContent: 'center',
    borderRadius: theme.radius.md,
    marginBottom: 12,
  },
  stopText: {
    color: theme.colors.textMain,
    fontWeight: '800',
    fontSize: theme.typography.sizes.lg,
  },
  row: {
    flexDirection: 'row',
    gap: 8,
  },
  input: {
    flex: 1,
    color: theme.colors.textMain,
    borderColor: theme.colors.border,
    borderWidth: 1,
    borderRadius: theme.radius.md,
    paddingHorizontal: 12,
    minHeight: 44,
  },
  send: {
    backgroundColor: theme.colors.primary,
    paddingHorizontal: 16,
    justifyContent: 'center',
    alignItems: 'center',
    borderRadius: theme.radius.md,
    minHeight: 44,
  },
  cancel: {
    backgroundColor: theme.colors.danger,
    paddingHorizontal: 16,
    justifyContent: 'center',
    alignItems: 'center',
    borderRadius: theme.radius.md,
    minHeight: 44,
  },
  sendText: {
    color: theme.colors.textMain,
    fontWeight: '700',
  },
  messages: {
    marginTop: 10,
    gap: 4,
    maxHeight: 150,
  },
  chatLine: {
    fontSize: theme.typography.sizes.sm,
  },
  chatUser: {
    color: theme.colors.textDim,
    alignSelf: 'flex-end',
  },
  chatEcho: {
    color: theme.colors.textMain,
  },
  replyContainer: {
    marginTop: 10,
    gap: 4,
  },
  reply: {
    color: theme.colors.textMain,
  },
  sourceBadge: {
    alignSelf: 'flex-start',
    color: theme.colors.textDim,
    fontSize: 10,
    fontWeight: '700',
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.border,
    textTransform: 'uppercase',
  },
  unavailableNotice: {
    color: theme.colors.danger,
    fontSize: 12,
    marginTop: 6,
    padding: 6,
    backgroundColor: 'rgba(239, 68, 68, 0.1)',
    borderRadius: theme.radius.sm,
  },
  actionList: {
    marginTop: 8,
    gap: 6,
  },
  actionCard: {
    borderColor: theme.colors.border,
    borderWidth: 1,
    borderRadius: theme.radius.md,
    padding: 8,
    backgroundColor: theme.colors.bgSurface,
  },
  actionTitle: {
    color: theme.colors.textMain,
    fontWeight: '700',
    fontSize: 12,
  },
  actionRefused: {
    color: theme.colors.danger,
  },
  actionWhy: {
    color: theme.colors.textDim,
    fontSize: 12,
    marginTop: 4,
  },
  planStep: {
    color: theme.colors.textMain,
    paddingLeft: 8,
  },
  confirmCard: {
    borderTopColor: theme.colors.border,
    borderTopWidth: 1,
    marginTop: 10,
    paddingTop: 8,
    gap: 6,
  },
  toolLogWrap: {
    marginTop: 10,
  },
  toolLogToggle: {
    color: theme.colors.textDim,
    fontSize: 12,
    fontWeight: '700',
  },
  toolLog: {
    marginTop: 6,
    gap: 2,
  },
  toolLogLine: {
    color: theme.colors.textDim,
    fontSize: 10,
    fontFamily: 'monospace',
  },
});
