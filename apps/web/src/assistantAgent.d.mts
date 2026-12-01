/**
 * Type surface of assistantAgent.mjs for the TS cockpit (same pattern as
 * scanHistory.mjs.d.ts). Runtime stays plain .mjs so node:test loads it
 * without a build step.
 */

/** 'estop' | 'stop' | null — the client-side fast-path duplicate. */
export function clientSafetyKind(text: string): 'estop' | 'stop' | null;

export interface AgentActionRecord {
  tool: string;
  args?: Record<string, unknown>;
  result: 'ok' | 'refused' | 'queued' | string;
  code?: string;
  why?: { en?: string; ar?: string };
  fix?: { en?: string; ar?: string };
  elapsed_ms?: number;
}

export interface AgentPlanStep {
  tool: string;
  args?: Record<string, unknown>;
  label: string;
}

export interface AgentToolLogEntry {
  t?: number;
  tool: string;
  args?: Record<string, unknown>;
  result?: unknown;
}

export interface AgentSnapshot {
  client_id?: string;
  pending_arm?: boolean;
  pending_plan?: { steps: AgentPlanStep[]; token: string } | null;
  tool_log?: AgentToolLogEntry[];
  messages?: Array<{ role: string; content: string }>;
}

/** Compact `agent` field piggybacked on /ws/maze frames (2 Hz). */
export interface AgentFrame {
  clients?: number;
  pending_arm?: boolean;
  pending_plan?: boolean;
  last_tool?: AgentToolLogEntry | null;
}

export interface AgentTurnResult {
  reply: string;
  source: string;
  model?: string | null;
  isUnavailable: boolean;
  actions: AgentActionRecord[];
  agent?: AgentSnapshot;
}

export interface AgentCardState {
  plan: { steps: AgentPlanStep[]; token: string } | null;
  pendingArm: boolean;
  actions: AgentActionRecord[];
  toolLog: AgentToolLogEntry[];
  source: string | null;
  isUnavailable: boolean;
}

export function normalizeTurnResult(data: unknown): AgentTurnResult;
export function submitAssistantTurn(
  gatewayBase: string,
  text: string,
  locale?: string,
  clientId?: string,
  fetchFn?: typeof fetch,
): Promise<AgentTurnResult | null>;
export function confirmAssistant(
  gatewayBase: string,
  decision: 'confirm' | 'cancel',
  token: string | null,
  locale?: string,
  clientId?: string,
  fetchFn?: typeof fetch,
): Promise<AgentTurnResult | null>;
export function zeroDrive(gatewayBase: string, clientId?: string, fetchFn?: typeof fetch): Promise<void>;
export function haltRunningAction(
  gatewayBase: string,
  locale?: string,
  clientId?: string,
  fetchFn?: typeof fetch,
): Promise<AgentTurnResult | null>;
export function planCardFromAgent(agent?: AgentSnapshot): { steps: AgentPlanStep[]; token: string } | null;
export function armProposalFromAgent(agent?: AgentSnapshot): boolean;
export function toolLogFromAgent(agent?: AgentSnapshot, keep?: number): AgentToolLogEntry[];
export function applyAgentTurn(prev: Partial<AgentCardState> | null | undefined, turn: AgentTurnResult | null): AgentCardState;
export function liveStatusFor(tool: string, stage: string | null | undefined): 'running' | 'done' | null;
export function biField(field: { en?: string; ar?: string } | undefined | null, locale: string): string;
export interface AgentActionView {
  tool: string;
  status: 'queued' | 'running' | 'done' | 'refused';
  why: string;
  fix: string;
  elapsedMs: number | null;
}
export function agentActionView(record: AgentActionRecord, locale?: string, liveStage?: string | null): AgentActionView;
export const TOOL_KEYS: string[];
export function localizeDigits(value: string | number, locale: string): string;
export function actionLabel(
  record: AgentActionRecord | AgentPlanStep,
  locale?: string,
  t?: (key: string, params?: Record<string, string | number>) => string,
): string;
export function formatToolLogLine(entry: AgentToolLogEntry): string;
export function isArabicText(text: string): boolean;
export function sourceBadge(source: string | null | undefined, isUnavailable?: boolean): string | null;
