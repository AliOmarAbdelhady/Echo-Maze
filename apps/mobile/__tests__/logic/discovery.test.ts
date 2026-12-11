import { discoverGateway, isPrivateIpv4, probeGateway, subnetCandidates } from '../../src/logic/discovery';
import { HEADING_ARROWS, nextPlacement, validateMazeForm } from '../../src/logic/setupLogic';

const okStatus = { ok: true, json: async () => ({ robot_state: 'DISARMED', armed: false, connected: true }) };

describe('laptop gateway discovery ("always offline" fix, 2026-12-09)', () => {
  it('only sweeps private IPv4 networks', () => {
    expect(isPrivateIpv4('192.168.1.23')).toBe(true);
    expect(isPrivateIpv4('10.0.0.5')).toBe(true);
    expect(isPrivateIpv4('172.20.1.1')).toBe(true);
    expect(isPrivateIpv4('172.32.1.1')).toBe(false);
    expect(isPrivateIpv4('8.8.8.8')).toBe(false);
    expect(isPrivateIpv4('0.0.0.0')).toBe(false);          // expo-network when the address is unknown
    expect(isPrivateIpv4('192.168.1.300')).toBe(false);
    expect(subnetCandidates('100.64.0.1')).toEqual([]);
  });

  it('lists the other 253 hosts of the /24, nearest first, never the phone itself', () => {
    const c = subnetCandidates('192.168.1.50');
    expect(c).toHaveLength(253);
    expect(c).not.toContain('192.168.1.50');
    expect(c.slice(0, 3)).toEqual(['192.168.1.49', '192.168.1.51', '192.168.1.48']);
    expect(new Set(c).size).toBe(253);
  });

  it('accepts only an answer that looks like the EchoMaze gateway', async () => {
    expect(await probeGateway('192.168.1.48', jest.fn(async () => okStatus) as any)).toBe(true);
    expect(await probeGateway('192.168.1.1', jest.fn(async () => ({ ok: true, json: async () => ({ hello: 1 }) })) as any)).toBe(false);
    expect(await probeGateway('192.168.1.2', jest.fn(async () => ({ ok: false, json: async () => ({}) })) as any)).toBe(false);
    expect(await probeGateway('192.168.1.3', jest.fn(async () => { throw new Error('refused'); }) as any)).toBe(false);
  });

  it('a host that never answers times out instead of hanging the sweep', async () => {
    const never = jest.fn(() => new Promise(() => {})) as any;
    expect(await probeGateway('192.168.1.9', never, 30)).toBe(false);
  });

  it('finds the laptop on the phone subnet and probes port 8080 /api/status', async () => {
    const fetchFn = jest.fn(async (url: string) => (url === 'http://192.168.1.48:8080/api/status'
      ? okStatus
      : Promise.reject(new Error('no route')))) as any;
    expect(await discoverGateway('192.168.1.23', fetchFn, { concurrency: 16, timeoutMs: 50 })).toBe('192.168.1.48');
  });

  it('returns null when no gateway answers, and stops when cancelled', async () => {
    const fail = jest.fn(async () => { throw new Error('no route'); }) as any;
    expect(await discoverGateway('10.0.0.7', fail, { concurrency: 32, timeoutMs: 20 })).toBeNull();
    const counted = jest.fn(async () => { throw new Error('no route'); }) as any;
    expect(await discoverGateway('10.0.0.7', counted, { concurrency: 4, isCancelled: () => true })).toBeNull();
    expect(counted).not.toHaveBeenCalled();
  });
});

describe('owner setup rules (same as apps/web/src/setupLogic.ts)', () => {
  it('tap picks, tap again turns clockwise, a new square keeps the facing', () => {
    let p = nextPlacement({ row: 0, col: 0, heading: 0, picked: false }, 0, 0);
    expect(p).toEqual({ row: 0, col: 0, heading: 0, picked: true });
    p = nextPlacement(p, 0, 0);
    expect(HEADING_ARROWS[p.heading]).toBe('→');
    p = nextPlacement(p, 3, 2);
    expect(p).toEqual({ row: 3, col: 2, heading: 1, picked: true });
  });

  it('maze limits match the brain', () => {
    expect(validateMazeForm({ rows: 4, cols: 4, innerMm: 350, wallMm: 15 })).toBe('');
    expect(validateMazeForm({ rows: 17, cols: 4, innerMm: 350, wallMm: 15 })).not.toBe('');
    expect(validateMazeForm({ rows: 4, cols: 4, innerMm: 601, wallMm: 15 })).not.toBe('');
    expect(validateMazeForm({ rows: 4, cols: 4, innerMm: 350, wallMm: 2 })).not.toBe('');
  });
});
