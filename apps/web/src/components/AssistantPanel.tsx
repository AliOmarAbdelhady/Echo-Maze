import React, { useEffect, useMemo, useRef, useState } from 'react';
import { describeIntent, parseIntent, type Intent } from '@rc-car/assistant-core';
// @ts-ignore JavaScript helper has node:test coverage in its colocated .mjs test.
import { assistantRoute, queryAssistantAsk } from '../assistantRoute.mjs';
import { BidiText } from './BidiText';
import {
  actionLabel,
  agentActionView,
  armProposalFromAgent,
  clientSafetyKind,
  confirmAssistant,
  formatToolLogLine,
  haltRunningAction,
  isArabicText,
  localizeDigits,
  planCardFromAgent,
  sourceBadge,
  submitAssistantTurn,
  toolLogFromAgent,
  zeroDrive,
  type AgentActionRecord,
  type AgentFrame,
  type AgentPlanStep,
  type AgentToolLogEntry,
  type AgentTurnResult,
} from '../assistantAgent.mjs';
import { useI18n, speechLocale } from '../i18n';

type Locale = 'en-US' | 'ar-EG';
type Status = { pose?: { row: number; col: number } | null; coverage?: number | null; batteryPct?: number | null; lastDecision?: { why?: string } | null };
interface SpeechApi {
  lang: string;
  continuous: boolean;
  interimResults: boolean;
  onresult: ((event: any) => void) | null;
  onerror: ((event: any) => void) | null;
  onend: (() => void) | null;
  start(): void;
  stop(): void;
}
interface Props {
  status: Status;
  rows: number;
  cols: number;
  gatewayBase: string;
  /** Compact `agent` field from the /ws/maze frames (live card status). */
  agentFrame?: AgentFrame | null;
  autonomyMode?: string;
  autonomyStage?: string;
  onStop(): void;
  onScan(): void;
  onEscape(): void;
  onGoto(row: number, col: number): void;
  speakEnabled: boolean;
  onToggleSpeak(): void;
  echoSoundEnabled: boolean;
  echoSoundAvailable: boolean;
  onToggleEchoSound(): void;
}

interface ChatLine {
  role: 'user' | 'echo';
  text: string;
}

/** Long-running cards offer Cancel; done/refused cards have nothing to stop. */
const CANCELLABLE = new Set(['queued', 'running']);

export function AssistantPanel({ status, rows, cols, gatewayBase, agentFrame, autonomyStage, onStop, onScan, onEscape, onGoto, speakEnabled, onToggleSpeak, echoSoundEnabled, echoSoundAvailable, onToggleEchoSound }: Props) {
  const { locale: uiLocale, setLocale, isRtl, t } = useI18n();
  // Voice language follows the cockpit UI language (Defect 8): switching the
  // header language toggle also switches speech synthesis/recognition.
  const locale: Locale = speechLocale(uiLocale);
  const lang: 'en' | 'ar' = isRtl ? 'ar' : 'en';
  const [text, setText] = useState('');
  // Rework 3 item 3: the greeting is NOT frozen into state — the stored
  // locale loads one tick after mount, so a useState initializer captured the
  // English intro forever. It is derived per render instead, always in the
  // current language.
  const [chat, setChat] = useState<ChatLine[]>([]);
  const lines = useMemo<ChatLine[]>(() => [{ role: 'echo', text: t('assistant.intro') }, ...chat], [chat, t]);
  const [legacyPending, setLegacyPending] = useState<Intent | null>(null);
  const [plan, setPlan] = useState<{ steps: AgentPlanStep[]; token: string } | null>(null);
  const [pendingArm, setPendingArm] = useState(false);
  const [actions, setActions] = useState<AgentActionRecord[]>([]);
  const [toolLog, setToolLog] = useState<AgentToolLogEntry[]>([]);
  const [showToolLog, setShowToolLog] = useState(false);
  const [source, setSource] = useState<string | null>(null);
  const [isUnavailable, setIsUnavailable] = useState(false);
  const [speechAvailable, setSpeechAvailable] = useState(false);
  const recognition = useRef<SpeechApi | null>(null);
  const clientId = useRef(`web_assistant_${Math.random().toString(36).slice(2, 8)}`).current;
  // Guards against a stale /ws/maze frame (broadcast before a card existed)
  // clearing a card that a newer turn response just created.
  const planSetAtRef = useRef(0);
  const armSetAtRef = useRef(0);
  const lastFrameToolRef = useRef('');

  useEffect(() => {
    if (typeof window === 'undefined') return;
    const speechWindow = window as typeof window & { SpeechRecognition?: new () => SpeechApi; webkitSpeechRecognition?: new () => SpeechApi };
    setSpeechAvailable(Boolean(speechWindow.SpeechRecognition || speechWindow.webkitSpeechRecognition));
    return () => recognition.current?.stop();
  }, []);

  // Live status from the `agent` frames on /ws/maze (2 Hz): append new tool
  // lines, and drop cards the server has already resolved elsewhere.
  useEffect(() => {
    if (!agentFrame) return;
    const lastTool = agentFrame.last_tool;
    if (lastTool && lastTool.tool && typeof lastTool.t === 'number') {
      const key = `${lastTool.t}|${lastTool.tool}`;
      if (lastFrameToolRef.current !== key) {
        lastFrameToolRef.current = key;
        setToolLog((prev) => [...prev.slice(-19), lastTool as AgentToolLogEntry]);
      }
    }
    if (agentFrame.pending_plan === false && Date.now() - planSetAtRef.current > 2000) {
      setPlan((prev) => (prev ? null : prev));
    }
    if (agentFrame.pending_arm === false && Date.now() - armSetAtRef.current > 2000) {
      setPendingArm((prev) => (prev ? false : prev));
    }
  }, [agentFrame]);

  const push = (line: ChatLine) => setChat((prev) => [...prev.slice(-19), line]);
  const say = (value: string) => {
    push({ role: 'echo', text: value });
    if (speakEnabled && typeof window !== 'undefined' && 'speechSynthesis' in window) {
      window.speechSynthesis.cancel();
      const utterance = new SpeechSynthesisUtterance(value);
      utterance.lang = locale;
      window.speechSynthesis.speak(utterance);
    }
  };

  const clearCards = () => {
    setLegacyPending(null);
    setPlan(null);
    setPendingArm(false);
    setActions([]);
  };

  const applyTurn = (turn: AgentTurnResult) => {
    setActions(turn.actions || []);
    if (turn.agent) {
      const card = planCardFromAgent(turn.agent);
      setPlan(card);
      if (card) planSetAtRef.current = Date.now();
      const arm = armProposalFromAgent(turn.agent);
      setPendingArm(arm);
      if (arm) armSetAtRef.current = Date.now();
      setToolLog(toolLogFromAgent(turn.agent));
    } else {
      setPlan(null);
      setPendingArm(false);
    }
    setSource(sourceBadge(turn.source, turn.isUnavailable));
    setIsUnavailable(turn.isUnavailable);
  };

  const runMotion = (intent: Intent) => {
    if (intent.kind === 'scan') onScan();
    else if (intent.kind === 'escape') onEscape();
    else if (intent.kind === 'goto') onGoto(intent.row, intent.col);
  };

  const submitText = async (value: string) => {
    push({ role: 'user', text: value });

    // 1. Client-side safety duplicate (works with the LLM and the gateway
    //    down): e-stop fires the existing E-STOP handler locally BEFORE any
    //    network call; plain stop zeroes the wheels now, then the server turn
    //    runs the full stop semantics.
    const safety = clientSafetyKind(value);
    if (safety === 'estop') {
      clearCards();
      setSource(null);
      setIsUnavailable(false);
      onStop();
      say(t('assistant.estopImmediate'));
      return;
    }
    if (safety === 'stop') {
      void zeroDrive(gatewayBase, clientId);
    }

    // 2. One agent turn on the server (same executor as the mobile panel).
    const turn = await submitAssistantTurn(gatewayBase, value, locale, clientId);
    if (turn) {
      setLegacyPending(null);
      applyTurn(turn);
      say(turn.reply || t('assistant.done'));
      return;
    }

    // 3. Legacy fallback: old bridge without /api/assistant/turn.
    const intent = parseIntent(value, { rows, cols });
    const routed = assistantRoute(intent, status);

    if (routed.kind === 'stop') {
      setSource(null);
      setIsUnavailable(false);
      clearCards();
      onStop();
      say(describeIntent(intent, locale));
    } else if (routed.kind === 'confirm' && routed.action === 'confirm') {
      setSource(null);
      setIsUnavailable(false);
      if (!legacyPending) { say(t('assistant.noPending')); return; }
      runMotion(legacyPending); setLegacyPending(null);
      say(t('assistant.confirmed'));
    } else if (routed.kind === 'confirm' && routed.action === 'cancel') {
      setSource(null);
      setIsUnavailable(false);
      setLegacyPending(null); say(t('assistant.cancelled'));
    } else if (routed.kind === 'confirm') {
      setSource(null);
      setIsUnavailable(false);
      setLegacyPending(routed.action as Intent);
      say(`${describeIntent(routed.action as Intent, locale)} ${t('assistant.sayConfirm')}`);
    } else if (routed.kind === 'answer') {
      setSource(null);
      setIsUnavailable(false);
      const message = routed.reply ?? t('assistant.notUnderstood');
      if (locale === 'ar-EG' && intent.kind === 'where') {
        say(status.pose ? t('assistant.where', { row: status.pose.row + 1, col: status.pose.col + 1 }) : t('assistant.whereUnknown'));
      } else if (locale === 'ar-EG' && intent.kind === 'why') {
        say(status.lastDecision?.why || t('assistant.noDecision'));
      } else if (locale === 'ar-EG' && intent.kind === 'help') {
        say(t('assistant.help'));
      } else if (locale === 'ar-EG' && intent.kind === 'progress') {
        say(status.coverage != null ? t('assistant.progress', { n: status.coverage }) : t('assistant.progressUnknown'));
      } else if (locale === 'ar-EG' && intent.kind === 'battery') {
        say(status.batteryPct != null ? t('assistant.battery', { n: status.batteryPct }) : t('assistant.batteryUnknown'));
      } else say(message);
    } else {
      // Unmatched unknown query -> Optional LLM layer
      const askResult = await queryAssistantAsk(value, locale);
      setSource(askResult.source);
      setIsUnavailable(Boolean(askResult.isUnavailable));
      say(askResult.reply);
    }
  };

  const send = () => { const value = text.trim(); if (!value) return; setText(''); void submitText(value); };
  const listen = () => {
    const speechWindow = window as typeof window & { SpeechRecognition?: new () => SpeechApi; webkitSpeechRecognition?: new () => SpeechApi };
    const Recognition = speechWindow.SpeechRecognition || speechWindow.webkitSpeechRecognition;
    if (!Recognition) { setSpeechAvailable(false); return; }
    const instance = new Recognition();
    recognition.current = instance;
    instance.lang = locale; instance.continuous = false; instance.interimResults = false;
    instance.onresult = (event) => {
      const transcript = event.results?.[0]?.[0]?.transcript ?? '';
      setText(transcript); void submitText(transcript);
    };
    instance.onerror = () => say(t('assistant.micError'));
    instance.start();
  };

  // Plan card: ONE Confirm / Cancel — the token is consumed by the first tap
  // (single-use server-side too; assistant_agent invalidates it).
  const confirmPlan = async (decision: 'confirm' | 'cancel') => {
    if (!plan) return;
    const token = plan.token;
    const steps = plan.steps;
    setPlan(null);
    if (decision === 'confirm') {
      // The steps are genuinely queued on the server while it runs them.
      setActions(steps.map((s) => ({ tool: s.tool, args: s.args, result: 'queued' })));
    }
    const result = await confirmAssistant(gatewayBase, decision, token, locale, clientId);
    if (result) {
      applyTurn(result);
      say(result.reply || t(decision === 'confirm' ? 'assistant.confirmed' : 'assistant.cancelled'));
    } else {
      say(t(decision === 'confirm' ? 'assistant.confirmUnreachable' : 'assistant.cancelled'));
    }
  };

  // Arm card: the single tap is the authorization; the confirm runs
  // the EXISTING arm path on the gateway (the agent can only propose).
  const confirmArm = async (decision: 'confirm' | 'cancel') => {
    setPendingArm(false);
    const result = await confirmAssistant(gatewayBase, decision, null, locale, clientId);
    if (result) {
      applyTurn(result);
      say(result.reply || t(decision === 'confirm' ? 'assistant.confirmed' : 'assistant.cancelled'));
    } else {
      say(t(decision === 'confirm' ? 'assistant.armUnreachable' : 'assistant.cancelled'));
    }
  };

  // Cancel on an action card = the halt tool = STOP (never the E-STOP latch):
  // local wheel zeros first, then the server stop fast path.
  const cancelRunningAction = async () => {
    say(t('assistant.stopImmediate'));
    const result = await haltRunningAction(gatewayBase, locale, clientId);
    if (result) applyTurn(result);
  };

  const legacyCancel = () => { setLegacyPending(null); setSource(null); setIsUnavailable(false); say(t('assistant.cancelled')); };

  const lastEcho = [...lines].reverse().find((l) => l.role === 'echo');
  // Rework 3 item 7: the newest Echo line renders ONCE — in the big reply
  // bubble below. The scrollable history keeps every older line, so the same
  // sentence never appears twice on screen.
  const lastEchoIndex = lastEcho ? lines.map((l) => l.role).lastIndexOf('echo') : -1;
  const historyLines = lines
    .map((line, index) => ({ line, index }))
    .filter(({ index }) => index !== lastEchoIndex)
    .slice(-8);

  const statusStyle = (s: string): React.CSSProperties =>
    s === 'refused' ? styles.statusRefused
      : s === 'running' ? styles.statusRunning
        : s === 'queued' ? styles.statusQueued
          : styles.statusDone;

  const renderAction = (action: AgentActionRecord, index: number) => {
    const view = agentActionView(action, lang, autonomyStage);
    const label = actionLabel(action, lang, (key, params) => t(key as Parameters<typeof t>[0], params));
    return (
      <div key={`${action.tool}-${index}`} data-testid={`assistant-action-card-${index}`} style={{ ...styles.actionCard, ...(view.status === 'refused' ? styles.actionCardRefused : null) }}>
        <div style={styles.actionTitleRow}>
          <span data-testid={`assistant-action-label-${index}`} style={styles.actionLabel}><BidiText text={label} /></span>
          <span data-testid={`assistant-action-status-${index}`} style={{ ...styles.statusChip, ...statusStyle(view.status) }}>{t(`assistant.status${view.status.charAt(0).toUpperCase()}${view.status.slice(1)}` as any)}</span>
        </div>
        {view.elapsedMs != null && (
          <span data-testid={`assistant-action-elapsed-${index}`} style={styles.elapsed}><bdi dir="ltr">{t('assistant.elapsedMs', { n: localizeDigits(Math.round(view.elapsedMs), lang) })}</bdi></span>
        )}
        {view.status === 'refused' && (view.why || view.fix) ? (
          <div data-testid={`assistant-action-why-${index}`} style={styles.actionWhy}><BidiText text={`${view.why} ${view.fix}`.trim()} /></div>
        ) : null}
        {CANCELLABLE.has(view.status) && (
          <button data-testid={`assistant-action-cancel-${index}`} type="button" onClick={() => void cancelRunningAction()} title={t('assistant.cancelActionTitle')} style={styles.cancel}>{t('assistant.cancel')}</button>
        )}
      </div>
    );
  };

  return <section data-testid="assistant-panel" style={styles.panel}>
    {/* Rework 2 item 7: in Arabic the header stacked awkwardly (title wrapped
        2-3 lines next to the controls cluster). RTL now stacks title above
        the controls with Arabic-friendly line-height, so the card breathes. */}
    <header style={{ ...styles.header, ...(isRtl ? { flexDirection: 'column', alignItems: 'flex-start', gap: 6 } : null) }}>
      <div><strong style={{ ...styles.heading, lineHeight: isRtl ? 1.6 : undefined }}>{t('assistant.title')}</strong><div style={{ ...styles.subheading, lineHeight: isRtl ? 1.7 : undefined }}>{t('assistant.subtitle')}</div></div>
      <div style={styles.controls}>
        <button data-testid="echo-sound-toggle" type="button" aria-pressed={echoSoundEnabled} disabled={!echoSoundAvailable} onClick={onToggleEchoSound} style={styles.smallButton} title={echoSoundAvailable ? t('assistant.echoTitle') : t('assistant.micUnsupported')}>{echoSoundEnabled ? t('assistant.echoOn') : t('assistant.echoOff')}</button>
        <button data-testid="assistant-speak-toggle" type="button" aria-pressed={speakEnabled} onClick={onToggleSpeak} style={styles.smallButton} title={t('assistant.speakTitle')}>{speakEnabled ? t('header.voiceOn') : t('header.voiceOff')}</button>
        {speechAvailable ? <><button type="button" style={styles.smallButton} onClick={() => setLocale(uiLocale === 'en' ? 'ar' : 'en')} title={t('assistant.switchTitle')}>{locale === 'en-US' ? 'EN' : 'AR'}</button><button data-testid="assistant-mic" type="button" onClick={listen} style={styles.micButton} title={t('assistant.micTitle')}>🎙</button></> : <span title={t('assistant.micUnsupported')} style={styles.tooltip}>{t('assistant.micUnavailable')}</span>}
      </div>
    </header>
    <div style={styles.entry}><input data-testid="assistant-input" value={text} onChange={event => setText(event.target.value)} onKeyDown={event => { if (event.key === 'Enter') send(); }} placeholder={t('assistant.placeholder')} dir={isRtl ? 'rtl' : 'ltr'} style={styles.input}/><button data-testid="assistant-send" type="button" onClick={send} style={styles.send}>{t('assistant.send')}</button></div>

    {/* Chat history (agent step c): the words and Echo's replies.
        The newest Echo line lives only in the reply bubble (item 7). */}
    <div data-testid="assistant-messages" dir={isRtl ? 'rtl' : 'ltr'} style={styles.messages}>
      {historyLines.map(({ line, index }) => (
        <div
          key={index}
          data-testid={line.role === 'user' ? 'assistant-chat-user' : 'assistant-chat-echo'}
          dir={isArabicText(line.text) ? 'rtl' : 'ltr'}
          style={{ ...styles.chatLine, ...(line.role === 'user' ? styles.chatUser : null), textAlign: isArabicText(line.text) ? 'right' : 'left' }}
        >
          <bdi><BidiText text={line.text} /></bdi>
        </div>
      ))}
    </div>

    <div data-testid="assistant-reply" dir={isArabicText(lastEcho?.text || '') ? 'rtl' : 'ltr'} style={{ ...styles.reply, textAlign: isArabicText(lastEcho?.text || '') ? 'right' : 'left' }}>
      <div><bdi>{lastEcho ? <BidiText text={lastEcho.text} /> : null}</bdi></div>
      {source && <span data-testid="assistant-source" style={styles.sourceBadge}><bdi dir="ltr">{source}</bdi></span>}
    </div>
    {isUnavailable && <div data-testid="assistant-unavailable-data" style={styles.unavailableNotice}>{t('assistant.groqNotice')}</div>}

    {/* Action cards: live status (queued / running / done / refused + WHY +
        HOW TO FIX) straight from the turn results and the agent frames. */}
    {actions.length > 0 && (
      <div data-testid="assistant-action-list" style={styles.actionList}>
        {actions.map(renderAction)}
      </div>
    )}

    {/* Arm-confirm card: request_arm proposal -> owner taps -> existing ARM. */}
    {pendingArm && (
      <div data-testid="assistant-arm-card" style={styles.confirmCard}>
        <div style={styles.confirmText}>{t('assistant.armTitle')}</div>
        <div style={styles.confirmHint}>{t('assistant.armHint')}</div>
        <div style={styles.confirmButtons}>
          <button data-testid="assistant-arm-confirm" type="button" onClick={() => void confirmArm('confirm')} style={styles.confirm}>{t('assistant.armConfirm')}</button>
          <button data-testid="assistant-arm-cancel" type="button" onClick={() => void confirmArm('cancel')} style={styles.cancel}>{t('assistant.cancel')}</button>
        </div>
      </div>
    )}

    {/* Plan card: numbered steps, ONE Confirm / Cancel (single-use token). */}
    {plan && plan.steps.length > 0 && (
      <div data-testid="assistant-plan-card" style={styles.confirmCard}>
        <div style={styles.confirmText}>{t('assistant.planTitle')}</div>
        <div style={styles.confirmHint}>{t('assistant.planHint')}</div>
        {plan.steps.map((s, i) => (
          <div key={i} data-testid={`assistant-plan-step-${i}`} style={styles.planStep}><bdi dir="ltr">{localizeDigits(i + 1, lang)}.</bdi> <BidiText text={s.label} /></div>
        ))}
        <div style={styles.confirmButtons}>
          <button data-testid="assistant-plan-confirm" type="button" onClick={() => void confirmPlan('confirm')} style={styles.confirm}>{t('assistant.confirm')}</button>
          <button data-testid="assistant-plan-cancel" type="button" onClick={() => void confirmPlan('cancel')} style={styles.cancel}>{t('assistant.cancel')}</button>
        </div>
      </div>
    )}

    {/* Legacy pending-action card (old bridge fallback only). */}
    {legacyPending && <div data-testid="assistant-legacy-card" style={styles.confirmCard}><div style={styles.confirmText}>{describeIntent(legacyPending, locale)}</div><div style={styles.confirmButtons}><button data-testid="assistant-confirm" type="button" onClick={() => void submitText(locale === 'ar-EG' ? 'تأكيد' : 'confirm')} style={styles.confirm}>{t('assistant.confirm')}</button><button data-testid="assistant-cancel" type="button" onClick={legacyCancel} style={styles.cancel}>{t('assistant.cancel')}</button></div></div>}

    {/* Collapsible tool log: [AGENT] tool=… args=… result=… */}
    {toolLog.length > 0 && (
      <div style={styles.toolLogWrap}>
        <button data-testid="assistant-tool-log-toggle" type="button" onClick={() => setShowToolLog(v => !v)} style={styles.toolLogToggle}>
          {showToolLog ? t('assistant.toolLogHide', { n: toolLog.length }) : t('assistant.toolLogShow', { n: toolLog.length })}
        </button>
        {showToolLog && (
          <div data-testid="assistant-tool-log" style={styles.toolLog}>
            {toolLog.map((entry, i) => (
              /* Rework 3 item 8: each key=value token is an unbreakable unit —
                 lines wrap BETWEEN tokens (at the spaces), so a token like
                 result=refused is never split mid-word. overflow-wrap:anywhere
                 stays as a last resort for a token wider than the panel. */
              <div key={i} data-testid={`assistant-tool-log-line-${i}`} dir="ltr" style={styles.toolLogLine}>
                <bdi>{formatToolLogLine(entry).split(' ').map((token, ti) => (
                  <React.Fragment key={ti}>
                    {ti > 0 && ' '}
                    <span style={styles.toolLogToken}>{token}</span>
                  </React.Fragment>
                ))}</bdi>
              </div>
            ))}
          </div>
        )}
      </div>
    )}
  </section>;
}

const styles: Record<string, React.CSSProperties> = {
  panel:{background:'var(--color-bg-card)',border:'1px solid var(--color-border-subtle)',borderRadius:'var(--radius-md)',padding:16,color:'var(--color-text-main)',display:'flex',flexDirection:'column',gap:10},
  header:{display:'flex',alignItems:'center',justifyContent:'space-between',gap:8},heading:{fontSize:15},subheading:{fontSize:11,color:'var(--color-text-muted)',marginTop:2},controls:{display:'flex',alignItems:'center',gap:6,flexWrap:'wrap'},
  /* Rework 3 item 5: voice buttons never wrap their own label — the cluster
     wraps BETWEEN buttons instead (shorter Arabic labels too, see ar.ts). */
  smallButton:{background:'var(--color-bg-surface)',color:'var(--color-text-main)',border:'1px solid var(--color-border-subtle)',borderRadius:'var(--radius-sm)',padding:'6px 8px',cursor:'pointer',whiteSpace:'nowrap'},micButton:{background:'var(--color-primary)',color:'var(--color-text-main)',border:0,borderRadius:'var(--radius-sm)',padding:'7px 10px',cursor:'pointer'},tooltip:{fontSize:11,color:'var(--color-text-dim)',cursor:'help'},entry:{display:'flex',gap:8},input:{flex:1,minWidth:0,minHeight:40,padding:'8px 10px',borderRadius:'var(--radius-sm)',border:'1px solid var(--color-border-subtle)',background:'var(--color-bg-surface)',color:'var(--color-text-main)'},send:{background:'var(--color-primary)',color:'var(--color-text-main)',border:0,borderRadius:'var(--radius-sm)',padding:'8px 14px',fontWeight:700,cursor:'pointer',whiteSpace:'nowrap'},
  messages:{display:'flex',flexDirection:'column',gap:4,maxHeight:150,overflowY:'auto',padding:'2px 2px'},
  chatLine:{fontSize:12},
  chatUser:{color:'var(--color-text-dim)'},
  reply:{background:'var(--color-bg-surface)',padding:10,borderRadius:'var(--radius-sm)',minHeight:38,display:'flex',flexDirection:'column',gap:4},
  sourceBadge:{alignSelf:'flex-start',fontSize:10,fontWeight:700,padding:'2px 6px',borderRadius:4,background:'var(--color-bg-card)',border:'1px solid var(--color-border-subtle)',color:'var(--color-text-muted)',textTransform:'uppercase',direction:'ltr',unicodeBidi:'isolate'},
  unavailableNotice:{fontSize:12,color:'var(--color-danger, #ef4444)',padding:'6px 10px',background:'rgba(239, 68, 68, 0.1)',borderRadius:'var(--radius-sm, 4px)',border:'1px solid rgba(239, 68, 68, 0.2)'},
  actionList:{display:'flex',flexDirection:'column',gap:6},
  actionCard:{border:'1px solid var(--color-border-subtle)',borderRadius:'var(--radius-sm)',padding:8,background:'var(--color-bg-surface)',display:'flex',flexDirection:'column',gap:6,alignItems:'flex-start'},
  actionCardRefused:{borderColor:'var(--color-danger)'},
  actionTitleRow:{display:'flex',alignItems:'center',gap:8,flexWrap:'wrap'},
  actionLabel:{fontSize:12,fontWeight:700},
  statusChip:{fontSize:10,fontWeight:700,padding:'2px 6px',borderRadius:4,border:'1px solid var(--color-border-subtle)',textTransform:'uppercase'},
  statusDone:{color:'var(--color-success)',borderColor:'var(--color-success-border)'},
  statusRunning:{color:'var(--color-primary)',borderColor:'var(--color-primary-border)'},
  statusQueued:{color:'var(--color-text-muted)'},
  statusRefused:{color:'var(--color-danger)',borderColor:'var(--color-danger-border)'},
  elapsed:{fontSize:10,color:'var(--color-text-dim)'},
  actionWhy:{fontSize:11,color:'var(--color-text-muted)'},
  cancel:{background:'var(--color-bg-card)',color:'var(--color-text-main)',border:'1px solid var(--color-border-subtle)',borderRadius:'var(--radius-sm)',padding:'6px 12px',cursor:'pointer',fontSize:12,fontWeight:700},
  confirmCard:{borderTop:'1px solid var(--color-border-subtle)',paddingTop:10},confirmText:{fontSize:13,fontWeight:700,marginBottom:2},confirmHint:{fontSize:11,color:'var(--color-text-muted)',marginBottom:8},
  /* Rework 3 item 11: breathing room above Confirm/Cancel so the buttons
     never touch the plan step list above them. */
  confirmButtons:{display:'flex',gap:8,marginTop:8},
  planStep:{fontSize:12,paddingInlineStart:8},
  confirm:{background:'var(--color-success)',color:'var(--color-text-main)',border:0,borderRadius:'var(--radius-sm)',padding:'8px 14px',fontWeight:700,cursor:'pointer'},
  toolLogWrap:{borderTop:'1px solid var(--color-border-subtle)',paddingTop:8},
  toolLogToggle:{background:'transparent',color:'var(--color-text-dim)',border:0,padding:0,cursor:'pointer',fontSize:11,fontWeight:700},
  toolLog:{marginTop:6,display:'flex',flexDirection:'column',gap:2,maxHeight:120,overflowY:'auto'},
  toolLogLine:{fontSize:10,color:'var(--color-text-dim)',fontFamily:'ui-monospace, SFMono-Regular, Menlo, monospace',whiteSpace:'pre-wrap',textAlign:'left'},
  /* One key=value token per unbreakable unit (item 8): wrapping happens at
     the spaces between tokens; mid-token breaks only if a single token is
     wider than the whole panel. */
  toolLogToken:{display:'inline-block',whiteSpace:'nowrap',maxWidth:'100%',overflowWrap:'anywhere'},
};
