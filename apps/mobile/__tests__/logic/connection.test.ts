import {
  INITIAL_RECONNECT_DELAY_MS,
  MAX_RECONNECT_DELAY_MS,
  nextReconnectDelay,
  normalizeHost,
  getGatewayHost,
  getGatewayHttpUrl,
  getGatewayWsUrl,
} from '../../connection';

describe('connection helpers', () => {
  it('implements exponential backoff capped at MAX_RECONNECT_DELAY_MS', () => {
    expect(nextReconnectDelay(500)).toBe(2000);
    expect(nextReconnectDelay(1000)).toBe(2000);
    expect(nextReconnectDelay(2000)).toBe(4000);
    expect(nextReconnectDelay(4000)).toBe(8000);
    expect(nextReconnectDelay(8000)).toBe(MAX_RECONNECT_DELAY_MS);
    expect(nextReconnectDelay(10000)).toBe(MAX_RECONNECT_DELAY_MS);
  });

  it('normalizes host addresses by stripping protocol and trailing slashes', () => {
    expect(normalizeHost('http://192.168.1.100:8080/')).toBe('192.168.1.100:8080');
    expect(normalizeHost('ws://echomaze.local/')).toBe('echomaze.local');
    expect(normalizeHost('')).toBe('echomaze.local');
  });

  it('adds default port 8080 if not specified', () => {
    expect(getGatewayHost('192.168.1.50')).toBe('192.168.1.50:8080');
    expect(getGatewayHost('192.168.1.50:9000')).toBe('192.168.1.50:9000');
  });

  it('generates HTTP and WS URLs with appropriate paths', () => {
    expect(getGatewayHttpUrl('echomaze.local', '/api/status')).toBe('http://echomaze.local:8080/api/status');
    expect(getGatewayWsUrl('echomaze.local', 'ws/telemetry')).toBe('ws://echomaze.local:8080/ws/telemetry');
  });
});
