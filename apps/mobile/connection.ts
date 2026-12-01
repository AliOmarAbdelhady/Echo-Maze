export const INITIAL_RECONNECT_DELAY_MS = 1000;
export const MAX_RECONNECT_DELAY_MS = 10000;

export function nextReconnectDelay(delayMs: number): number {
  return Math.min(MAX_RECONNECT_DELAY_MS, Math.max(INITIAL_RECONNECT_DELAY_MS, delayMs) * 2);
}

export function normalizeHost(host: string): string {
  const trimmed = (host || '').trim().replace(/^https?:\/\//, '').replace(/^wss?:\/\//, '').replace(/\/+$/, '');
  return trimmed || 'echomaze.local';
}

export function getGatewayHost(host: string): string {
  const norm = normalizeHost(host);
  return norm.includes(':') ? norm : `${norm}:8080`;
}

export function getGatewayHttpUrl(host: string, path: string = ''): string {
  const cleanPath = path ? (path.startsWith('/') ? path : `/${path}`) : '';
  return `http://${getGatewayHost(host)}${cleanPath}`;
}

export function getGatewayWsUrl(host: string, path: string = ''): string {
  const cleanPath = path ? (path.startsWith('/') ? path : `/${path}`) : '';
  return `ws://${getGatewayHost(host)}${cleanPath}`;
}
