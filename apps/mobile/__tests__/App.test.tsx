import React from 'react';
import { AppState } from 'react-native';
import { act, fireEvent, render, waitFor, cleanup } from '@testing-library/react-native';
import AsyncStorage from '@react-native-async-storage/async-storage';
import App from '../App';
import { INITIAL_RECONNECT_DELAY_MS, MAX_RECONNECT_DELAY_MS, nextReconnectDelay } from '../connection';

jest.mock('@react-native-async-storage/async-storage', () => ({
  __esModule: true,
  default: { getItem: jest.fn(async () => null), setItem: jest.fn(async () => undefined) },
}));

const sockets: MockSocket[] = [];
class MockSocket {
  onopen: (() => void) | null = null;
  onmessage: ((event: { data: string }) => void) | null = null;
  onerror: (() => void) | null = null;
  onclose: (() => void) | null = null;
  close = jest.fn();
  constructor(public url: string) { sockets.push(this); }
}

let stateChangeListener: ((state: string) => void) | undefined;
const appStateSpy = jest.spyOn(AppState, 'addEventListener');

beforeEach(() => {
  sockets.length = 0;
  stateChangeListener = undefined;
  appStateSpy.mockImplementation((_type: any, listener: any) => {
    stateChangeListener = listener;
    return { remove: jest.fn() } as any;
  });
  Object.defineProperty(AppState, 'currentState', { configurable: true, value: 'active' });
  (globalThis as any).WebSocket = MockSocket;
  globalThis.fetch = jest.fn(async () => ({ ok: true, json: async () => ({ width: 1, height: 1, data: [0] }) })) as any;
});
afterEach(() => cleanup());

describe('EchoMaze mobile connection and screens', () => {
  it('uses 1 to 10 second reconnect backoff', () => {
    let delay = INITIAL_RECONNECT_DELAY_MS;
    expect(delay).toBe(1000);
    delay = nextReconnectDelay(delay);
    expect(delay).toBe(2000);
    delay = nextReconnectDelay(delay);
    expect(delay).toBe(4000);
    expect(nextReconnectDelay(8000)).toBe(MAX_RECONNECT_DELAY_MS);
    expect(nextReconnectDelay(MAX_RECONNECT_DELAY_MS)).toBe(MAX_RECONNECT_DELAY_MS);
  });

  it('shows "no echo" (not a red 0 mm) when a sonar has no reading', async () => {
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({ data: JSON.stringify({ state: 'DISARMED', range_mm: 0, left_range_mm: 0, right_range_mm: 250 }) });
    });
    await waitFor(() => expect([].concat(screen.getByTestId('sonar-right').props.children).join('')).toBe('250 mm'));
    expect([].concat(screen.getByTestId('sonar-front').props.children).join('')).toBe('-- (no echo)');
    expect([].concat(screen.getByTestId('sonar-left').props.children).join('')).toBe('-- (no echo)');
  });

  it('shows connection, battery and all three live sonar fields', async () => {
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    expect(sockets[0].url).toContain('echomaze.local:8080');
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({ data: JSON.stringify({
        state: 'DISARMED', battery_mv: 7777, battery_pct: 70,
        range_mm: 210, left_range_mm: 430, right_range_mm: 520,
      }) });
    });
    await waitFor(() => expect(screen.getByText('ONLINE')).toBeTruthy());
    expect(screen.getByText(/7777 mV/)).toBeTruthy();
    expect([].concat(screen.getByTestId('sonar-front').props.children).join('')).toBe('210 mm');
    expect([].concat(screen.getByTestId('sonar-left').props.children).join('')).toBe('430 mm');
    expect([].concat(screen.getByTestId('sonar-right').props.children).join('')).toBe('520 mm');
    expect(screen.getByText('2D OCCUPANCY GRID & NAV')).toBeTruthy();
  });

  it('persists the gateway host and sends maze and E-STOP commands', async () => {
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    fireEvent.changeText(screen.getByLabelText('Gateway host'), 'robot-room.local');
    fireEvent.press(screen.getByText('SAVE HOST'));
    await waitFor(() => expect(AsyncStorage.setItem).toHaveBeenCalledWith('echomaze.gatewayHost', 'robot-room.local'));
    await waitFor(() => expect(sockets.some((socket) => socket.url.includes('robot-room.local:8080'))).toBe(true));
    fireEvent.press(screen.getByText('MAZE MODE'));
    fireEvent.press(screen.getByLabelText('E-STOP'));
    await waitFor(() => {
      const calls = (globalThis.fetch as jest.Mock).mock.calls.map(([url, options]) => [String(url), options]);
      expect(calls.some(([url]) => url.endsWith('/ws/maze'))).toBe(true);
      expect(calls.some(([url]) => url.endsWith('/api/estop'))).toBe(true);
      expect(calls.some(([url, options]) => {
        if (!url.endsWith('/ws/teleop')) return false;
        const body = JSON.parse(options.body);
        return body.vx === 0 && body.wz === 0 && typeof body.client_id === 'string' && body.ttl_ms === 300;
      })).toBe(true);
    });
  });

  it('closes in the background and reconnects in the foreground', async () => {
    render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    const first = sockets[0];
    act(() => stateChangeListener?.('background'));
    expect(first.close).toHaveBeenCalled();
    act(() => stateChangeListener?.('active'));
    expect(sockets.length).toBe(2);
  });

  it('mirrors the Escape / Autonomous / Manual buttons and posts the owner-mode API', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string, options?: any) => {
      if (String(url).endsWith('/api/autonomy/start')) {
        const body = JSON.parse(options.body);
        return { ok: true, status: 200, json: async () => ({ mode: body.mode, stage: body.mode === 'ESCAPE' ? 'ESCAPING' : 'IDLE', goal: body.goal_cell ?? null }) };
      }
      if (String(url).endsWith('/api/autonomy')) {
        return { ok: true, status: 200, json: async () => ({ mode: 'MANUAL', stage: 'IDLE', maze: { rows: 8, cols: 8, cell_size_m: 0.35 } }) };
      }
      return { ok: true, status: 200, json: async () => ({ width: 1, height: 1, data: [0] }) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({ data: JSON.stringify({ state: 'ARMED' }) });
    });
    await waitFor(() => expect(screen.getByText('ONLINE')).toBeTruthy());

    expect(screen.getByLabelText('AUTONOMOUS').props.accessibilityState.disabled).toBe(false);
    fireEvent.press(screen.getByLabelText('ESCAPE'));
    await waitFor(() => expect(screen.getByTestId('autonomy-status').props.children.join('')).toContain('MODE: ESCAPE'));
    fireEvent.press(screen.getByLabelText('MANUAL'));

    const posts = () => (globalThis.fetch as jest.Mock).mock.calls
      .filter(([url]) => String(url).endsWith('/api/autonomy/start'))
      .map(([, options]) => JSON.parse(options.body));
    await waitFor(() => expect(posts().map((b) => b.mode)).toEqual(['ESCAPE', 'MANUAL']));
  });

  it('shows the gateway error when a mission is refused (e.g. the car cannot arm)', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/autonomy/start')) {
        return { ok: false, status: 504, json: async () => ({ detail: 'The car did not arm (state FAULT_SENSOR). Check that it is switched on and connected.' }) };
      }
      return { ok: true, status: 200, json: async () => ({ width: 1, height: 1, data: [0] }) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); });
    fireEvent.press(screen.getByLabelText('ESCAPE'));
    await waitFor(() => expect(screen.getByTestId('autonomy-error').props.children).toContain('The car did not arm'));
  });

  it('shows action error banner when ESTOP request fails', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/estop')) {
        return { ok: false, status: 503, json: async () => ({ detail: 'ESTOP service unavailable; check bridge connection' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); });
    fireEvent.press(screen.getByLabelText('E-STOP'));
    await waitFor(() => expect(screen.getByTestId('action-error-text').props.children.join('')).toContain('ESTOP FAILED TO TRANSMIT'));
  });

  it('shows action error banner when ESTOP network request throws', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/estop')) {
        throw new Error('Network request failed');
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); });
    fireEvent.press(screen.getByLabelText('E-STOP'));
    await waitFor(() => expect(screen.getByTestId('action-error-text').props.children.join('')).toContain('ESTOP FAILED TO TRANSMIT: Cannot reach gateway'));
  });

  it('shows action error banner when maze toggle request fails', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/ws/maze')) {
        return { ok: false, status: 503, json: async () => ({ detail: 'Maze autonomy engine unavailable' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); });
    fireEvent.press(screen.getByText('MAZE MODE'));
    await waitFor(() => expect(screen.getByTestId('action-error-text').props.children.join('')).toContain('Maze autonomy engine unavailable'));
  });

  it('D-pad drives with ONE client_id while real sonar telemetry keeps changing', async () => {
    // Real-car regression: the TeleopController was rebuilt on every front-sonar change, so each
    // press used a new client_id and the lease held by the previous id refused it (409, no motion).
    let leaseOwner: string | null = null;
    const acquireIds: string[] = [];
    const driveIds: string[] = [];
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string, init?: any) => {
      const body = init?.body ? JSON.parse(init.body) : {};
      if (String(url).endsWith('/api/teleop/acquire')) {
        acquireIds.push(body.client_id);
        if (leaseOwner && leaseOwner !== body.client_id) {
          return { ok: false, status: 409, json: async () => ({ granted: false, detail: 'held by another client' }) };
        }
        leaseOwner = body.client_id;
        return { ok: true, status: 200, json: async () => ({ granted: true, lease: { client_id: body.client_id, expires_at_ms: Date.now() + 1500 } }) };
      }
      if (String(url).endsWith('/ws/teleop')) {
        driveIds.push(body.client_id);
        return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    const frame = (range: number) => act(() => {
      sockets[0].onmessage?.({ data: JSON.stringify({ state: 'ARMED', range_mm: range, left_range_mm: 300, right_range_mm: 300 }) });
    });
    act(() => { sockets[0].onopen?.(); });
    frame(400);
    for (const range of [410, 395, 420]) {
      fireEvent.press(screen.getByTestId('dpad-up'));
      frame(range);
      await waitFor(() => expect(driveIds.length).toBeGreaterThan(0));
    }
    await waitFor(() => expect(driveIds.length).toBeGreaterThanOrEqual(3));
    expect(new Set([...acquireIds, ...driveIds]).size).toBe(1);
  });

  it('shows action error banner when teleop drive lease is rejected', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/teleop/acquire')) {
        return { ok: false, status: 409, json: async () => ({ detail: 'Active lease held by another controller' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); });
    // Press D-pad up button
    fireEvent.press(screen.getByTestId('dpad-up'));
    await waitFor(() => expect(screen.getByTestId('action-error-text').props.children.join('')).toContain('Teleop lease rejected: Active lease held by another controller'));
  });

  it('Place robot posts the cell and facing to /api/brain/realign and shows the result', async () => {
    const calls: any[] = [];
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string, init?: any) => {
      if (String(url).endsWith('/api/brain/realign')) {
        calls.push(JSON.parse(init.body));
        return { ok: true, status: 200, json: async () => ({ status: 'OK', message: 'placed at (2,1); pick a mission' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); sockets[0].onmessage?.({ data: JSON.stringify({ state: 'DISARMED' }) }); });
    for (let i = 0; i < 3; i++) fireEvent.press(screen.getByTestId('place-cell-2-1'));   // pick (N), then E, then S
    fireEvent.press(screen.getByTestId('btn-place-robot'));
    await waitFor(() => expect(screen.getByTestId('place-robot-msg')).toBeTruthy());
    expect(calls).toEqual([{ start_row: 2, start_col: 1, start_heading: 2 }]);
  });

  it('Place robot refusal and network failure show the error banner', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/brain/realign')) {
        return { ok: false, status: 409, json: async () => ({ detail: 'realign refused: robot is ARMED; DISARM first' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); sockets[0].onmessage?.({ data: JSON.stringify({ state: 'DISARMED' }) }); });
    fireEvent.press(screen.getByTestId('place-cell-0-0'));
    fireEvent.press(screen.getByTestId('btn-place-robot'));
    await waitFor(() => expect(screen.getByTestId('action-error-text').props.children.join('')).toContain('DISARM first'));
  });

  it('Place robot stays available while ARMED and there is no ARM button', async () => {
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => { sockets[0].onopen?.(); sockets[0].onmessage?.({ data: JSON.stringify({ state: 'ARMED' }) }); });
    await waitFor(() => expect(screen.getByTestId('place-robot')).toBeTruthy());
    expect(screen.queryByTestId('btn-arm')).toBeNull();
    expect(screen.queryByText(/ARM MOTORS/)).toBeNull();
  });

  it('one Place tap while ARMED sends only realign: the gateway disarms first (2026-12-09)', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (url.endsWith('/api/brain/realign')) return { ok: true, status: 200, json: async () => ({ status: 'OK', message: 'Robot placed' }) };
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({ data: JSON.stringify({ state: 'ARMED' }) });
    });
    fireEvent.press(screen.getByTestId('place-cell-1-1'));
    fireEvent.press(screen.getByTestId('btn-place-robot'));
    await waitFor(() => expect((globalThis.fetch as jest.Mock).mock.calls.some(([url]) => String(url).endsWith('/api/brain/realign'))).toBe(true));
    const urls = (globalThis.fetch as jest.Mock).mock.calls.map(([url]) => String(url));
    expect(urls.some((url) => url.endsWith('/api/disarm') || url.endsWith('/api/arm'))).toBe(false);
  });

  it('shows the exact autonomy-start refusal message when position is unknown after manual driving', async () => {
    const refusalDetail =
      'position unknown after manual driving: the sonar signature does not pin one cell (dead-reckon 400 mm/0 deg from (0,0) leaves 3 candidate cells). Place the robot (DISARM -> PLACE ROBOT -> ARM), or in the simulation use "Use simulator position" in the Recover panel';

    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/autonomy/start')) {
        return {
          ok: false,
          status: 400,
          json: async () => ({ detail: refusalDetail }),
        };
      }
      return { ok: true, status: 200, json: async () => ({ width: 1, height: 1, data: [0] }) };
    });

    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({ data: JSON.stringify({ state: 'ARMED' }) });
    });

    fireEvent.press(screen.getByLabelText('ESCAPE'));
    await waitFor(() => {
      const err = screen.getByTestId('autonomy-error');
      expect(err).toBeTruthy();
      expect(err.props.children).toBe(refusalDetail);
    });
  });

  it('a lost position shows the place grid and never a Recover button', async () => {
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({
        data: JSON.stringify({ state: 'FAULT', fault_reason: 'position uncertain', pose: { row: 3, col: 3, heading: 0, pose_known: false } }),
      });
    });
    await waitFor(() => expect(screen.getByTestId('place-grid')).toBeTruthy());
    expect(screen.queryByTestId('btn-recover')).toBeNull();     // no Recover button at all
    expect(screen.queryByTestId('recover-modal')).toBeNull();
  });

  it('displays live manual blocked banner and Forward Blocked status when manualBlocked is active', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/teleop/acquire')) {
        return { ok: true, status: 200, json: async () => ({ granted: true, lease: { expires_at_ms: Date.now() + 5000 } }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });

    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({
        data: JSON.stringify({
          state: 'ARMED',
          pwm_l: 0,
          pwm_r: 0,
          pwm_source: 'firmware_applied',
          manual_blocked: 'obstacle',
        }),
      });
    });

    // PressIn on Dpad Up button starts hold and sets keysActive
    fireEvent(screen.getByTestId('dpad-up'), 'pressIn');

    // StatusBanner displays 'Forward Blocked'
    await waitFor(() => {
      expect(screen.getByTestId('status-banner-title').props.children).toBe('Forward Blocked');
    });

    // Live manual-blocked banner appears
    await waitFor(() => {
      const liveBanner = screen.getByTestId('manual-blocked-live');
      expect(liveBanner).toBeTruthy();
      expect(liveBanner.props.children.props.children).toContain('Forward is blocked by the safety gate');
    });
  });

  it('the sticky E-STOP still works one-tap while the car is faulted', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      if (String(url).endsWith('/api/estop')) {
        return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });
    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({ data: JSON.stringify({ state: 'FAULT_ESTOP', fault_mask: 1, fault_reason: 'E-STOP latched' }) });
    });
    fireEvent.press(screen.getByTestId('btn-estop-mobile'));
    await waitFor(() => {
      const calls = (globalThis.fetch as jest.Mock).mock.calls.map(([url]) => String(url));
      expect(calls.some((url) => url.endsWith('/api/estop'))).toBe(true);
    });
  });

  it('calls fetchAutonomy a bounded number of times after connect and does not infinite loop', async () => {
    let autonomyFetches = 0;
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string) => {
      const u = String(url);
      if (u.endsWith('/api/autonomy')) {
        autonomyFetches++;
        return {
          ok: true,
          status: 200,
          json: async () => ({
            mode: 'MANUAL',
            stage: 'IDLE',
            goal: { row: 2, col: 3 },
            maze: { rows: 5, cols: 7, cell_size_m: 0.35 },
          }),
        };
      }
      if (u.endsWith('/api/map')) {
        return {
          ok: true,
          status: 200,
          json: async () => ({ width: 7, height: 5, data: [], occupied_cells: [] }),
        };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });

    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));

    // Simulate socket open and multiple telemetry frames
    act(() => {
      sockets[0].onopen?.();
      for (let i = 0; i < 5; i++) {
        sockets[0].onmessage?.({
          data: JSON.stringify({
            state: 'ARMED',
            ms: i * 100,
            pwm_l: 100,
            pwm_r: 100,
          }),
        });
      }
    });

    await waitFor(() => {
      expect(screen.getByTestId('status-banner-title')).toBeTruthy();
    });

    // Verify bounded call count: exactly 1-2 times, never unbounded/infinite loop
    expect(autonomyFetches).toBeGreaterThanOrEqual(1);
    expect(autonomyFetches).toBeLessThanOrEqual(3);
  });

  it('integrates Scan the maze mode: start, telemetry progress, stop, and persistent E-STOP', async () => {
    (globalThis.fetch as jest.Mock).mockImplementation(async (url: string, options?: any) => {
      const u = String(url);
      if (u.endsWith('/api/autonomy/start')) {
        return {
          ok: true,
          status: 200,
          json: async () => ({
            mode: 'SCAN',
            stage: 'SCANNING',
            scan: {
              coverage_pct: 10,
              frontier_count: 5,
              reachable_cells: 5,
              surveyed_cells: 1,
              known_edges: 8,
              wall_edges: 2,
            },
          }),
        };
      }
      if (u.endsWith('/api/autonomy/stop')) {
        return {
          ok: true,
          status: 200,
          json: async () => ({
            status: 'ACCEPTED',
            mode: 'SCAN',
            stage: 'SCAN_STOPPING',
            scan: {
              coverage_pct: 40,
              frontier_count: 3,
              reachable_cells: 10,
              surveyed_cells: 4,
              known_edges: 15,
              wall_edges: 6,
            },
          }),
        };
      }
      if (u.endsWith('/api/map')) {
        return { ok: true, status: 200, json: async () => ({ width: 8, height: 8, data: [] }) };
      }
      return { ok: true, status: 200, json: async () => ({}) };
    });

    const screen = render(<App />);
    await waitFor(() => expect(sockets.length).toBe(1));

    // 1. Robot is ARMED and placed
    act(() => {
      sockets[0].onopen?.();
      sockets[0].onmessage?.({
        data: JSON.stringify({
          state: 'ARMED',
          battery_mv: 7850,
          battery_pct: 80,
          autonomy: {
            mode: 'MANUAL',
            stage: 'IDLE',
            scan: null,
          },
        }),
      });
    });

    await waitFor(() => {
      expect(screen.getByTestId('card-scan')).toBeTruthy();
    });

    const btnScan = screen.getByTestId('btn-scan');
    const btnStop = screen.getByTestId('btn-stop-scan');
    const stickyEstop = screen.getByTestId('btn-estop-mobile');

    expect(btnScan.props.accessibilityLabel).toBe('Start scan');
    expect(btnScan.props.accessibilityState.disabled).toBe(false);
    expect(btnStop.props.accessibilityState.disabled).toBe(true);
    expect(stickyEstop).toBeTruthy();

    // 2. Click Start scan
    await act(async () => {
      fireEvent.press(btnScan);
    });

    expect((globalThis.fetch as jest.Mock)).toHaveBeenCalledWith(
      expect.stringContaining('/api/autonomy/start'),
      expect.objectContaining({
        method: 'POST',
        body: JSON.stringify({ mode: 'SCAN' }),
      }),
    );

    // 3. Telemetry broadcast arrives with SCANNING stage and progress
    act(() => {
      sockets[0].onmessage?.({
        data: JSON.stringify({
          state: 'ARMED',
          autonomy: {
            mode: 'SCAN',
            stage: 'SCANNING',
            scan: {
              coverage_pct: 40,
              frontier_count: 4,
              reachable_cells: 12,
              surveyed_cells: 5,
              known_edges: 18,
              wall_edges: 8,
            },
          },
        }),
      });
    });

    await waitFor(() => {
      expect(screen.getByTestId('scan-progress')).toBeTruthy();
      expect(screen.getByText(/Coverage: 40%/)).toBeTruthy();
      expect(screen.getByTestId('btn-stop-scan').props.accessibilityState.disabled).toBe(false);
    });

    // 4. Click Stop scanning
    await act(async () => {
      fireEvent.press(screen.getByTestId('btn-stop-scan'));
    });

    expect((globalThis.fetch as jest.Mock)).toHaveBeenCalledWith(
      expect.stringContaining('/api/autonomy/stop'),
      expect.objectContaining({ method: 'POST' }),
    );

    // 5. E-STOP is still visible and functional
    expect(screen.getByTestId('btn-estop-mobile')).toBeTruthy();
  });
});


describe('always armed (owner decision 2026-12-09)', () => {
  it('the state badge never shows ARM words', () => {
    const { carStateLabel } = require('../App');
    expect(carStateLabel('ARMED')).toBe('READY');
    expect(carStateLabel('DISARMED')).toBe('STARTING');
    expect(carStateLabel('')).toBe('STARTING');
    expect(carStateLabel('FAULT_LINK')).toBe('NO LINK');
    expect(carStateLabel('FAULT_ESTOP')).toBe('E-STOP');
  });
});
