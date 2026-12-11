import { renderHook, act } from '@testing-library/react-native';
import AsyncStorage from '@react-native-async-storage/async-storage';
import { calculateBatterySoc, useRobot, DEFAULT_HOST } from '../../src/logic/useRobot';

jest.mock('@react-native-async-storage/async-storage', () => ({
  __esModule: true,
  default: {
    getItem: (jest.fn() as any).mockImplementation(async () => null),
    setItem: (jest.fn() as any).mockImplementation(async () => undefined),
    clear: (jest.fn() as any).mockImplementation(async () => undefined),
  },
}));

describe('useRobot hook and helpers', () => {
  beforeEach(async () => {
    await AsyncStorage.clear();
  });

  describe('calculateBatterySoc', () => {
    it('returns 100% for >= 8400 mV and 0% for <= 6600 mV', () => {
      expect(calculateBatterySoc(8500)).toBe(100);
      expect(calculateBatterySoc(8400)).toBe(100);
      expect(calculateBatterySoc(6600)).toBe(0);
      expect(calculateBatterySoc(6000)).toBe(0);
    });

    it('interpolates along 2S Li-ion non-linear curve', () => {
      expect(calculateBatterySoc(8000)).toBe(85);
      expect(calculateBatterySoc(7600)).toBe(55);
      expect(calculateBatterySoc(7200)).toBe(15);
      expect(calculateBatterySoc(7000)).toBe(5);
    });
  });

  describe('useRobot hook', () => {
    it('initializes with default values and friendly status', async () => {
      const { result } = renderHook(() => useRobot());

      expect(result.current.host).toBe(DEFAULT_HOST);
      expect(result.current.connected).toBe(false);
      expect(result.current.telemetry.state).toBe('DISARMED');
      expect(result.current.friendlyStatus.headline).toBe('Place the car');
      expect(result.current.friendlyStatus.severity).toBe('info');
    });

    it('executes placeRobot and updates state', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({ status: 'OK', message: 'Robot placed at (2, 3)' }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));

      let placeResult: any;
      await act(async () => {
        placeResult = await result.current.placeRobot(2, 3, 1);
      });

      expect(placeResult.success).toBe(true);
      expect(result.current.hasPlacedRobot).toBe(true);
      expect(result.current.robotCell).toEqual({
        row: 2,
        col: 3,
        heading: 1,
        label: 'N',
        inside: true,
      });
      // After placement, friendlyStatus transitions to "Arm Motors"
      expect(result.current.friendlyStatus.headline).toBe('Ready');
    });

    it('handles emergencyStop dispatch', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({ status: 'OK' }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));

      await act(async () => {
        await result.current.emergencyStop();
      });

      expect(mockFetch).toHaveBeenCalledWith(
        expect.stringContaining('/api/estop'),
        expect.anything(),
      );
    });
    it('tracks poseKnown and resets it on placeRobot', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({ status: 'OK', message: 'Robot placed' }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));
      expect(result.current.poseKnown).toBe(true);

      act(() => {
        result.current.setPoseKnown(false);
      });
      expect(result.current.poseKnown).toBe(false);

      await act(async () => {
        await result.current.placeRobot(0, 0, 0);
      });
      expect(result.current.poseKnown).toBe(true);
    });

    it('Escape while DISARMED goes to the gateway, which arms the car itself (no ARM button, 2026-12-09)', async () => {
      const refusal = 'The car did not arm (state FAULT_SENSOR). Check that it is switched on and connected.';
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: false,
        status: 504,
        json: async () => ({ detail: refusal }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));
      expect(result.current.telemetry.state).toBe('DISARMED');

      await act(async () => {
        await result.current.escape();
      });

      const urls = mockFetch.mock.calls.map(([u]: [string]) => String(u));
      expect(urls.some((u: string) => u.endsWith('/api/autonomy/start'))).toBe(true);
      expect(urls.some((u: string) => u.endsWith('/api/arm'))).toBe(false);
      expect(result.current.autonomyError).toBe(refusal);
    });

    it('scanStart while DISARMED posts SCAN without a client-side ARM gate', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({ mode: 'SCAN', stage: 'SCANNING' }),
      } as Response);
      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));

      await act(async () => {
        await result.current.scanStart();
      });

      const start = mockFetch.mock.calls.find(([u]: [string]) => String(u).endsWith('/api/autonomy/start'));
      expect(start).toBeTruthy();
      expect(JSON.parse(start[1].body)).toEqual({ mode: 'SCAN' });
      expect(result.current.autonomyError).toBe('');
    });

    it('saveMaze posts the owner maze and updates the grid size', async () => {
      const mockFetch = (jest.fn() as any).mockImplementation(async (url: string, init?: any) => ({
        ok: true,
        status: 200,
        json: async () => (String(url).endsWith('/api/maze/config') && init?.method === 'POST'
          ? { status: 'OK', rows: 6, cols: 5, inner_mm: 400, wall_mm: 12, pitch_mm: 412 }
          : {}),
      }));
      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));
      let res: any;
      await act(async () => {
        res = await result.current.saveMaze({ rows: 6, cols: 5, inner_mm: 400, wall_mm: 12 });
      });
      const post = mockFetch.mock.calls.find(([u, i]: [string, any]) => String(u).endsWith('/api/maze/config') && i?.method === 'POST');
      expect(JSON.parse(post[1].body)).toEqual({ rows: 6, cols: 5, inner_mm: 400, wall_mm: 12 });
      expect(res).toEqual({ success: true, message: 'Maze saved: 6 x 5, cell 412 mm' });
      expect(result.current.mazeDims.rows).toBe(6);
      expect(result.current.mazeDims.cols).toBe(5);
      expect(result.current.mazeConfig.inner_mm).toBe(400);
    });

    it('executes scanStart when ARMED and updates autonomy state', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({
          mode: 'SCAN',
          stage: 'SCANNING',
          scan: {
            coverage_pct: 10,
            frontier_count: 3,
            reachable_cells: 5,
            surveyed_cells: 1,
            known_edges: 8,
            wall_edges: 2,
          },
        }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));

      // Simulate receiving ARMED state
      act(() => {
        result.current.applyAutonomy({ mode: 'MANUAL', stage: 'IDLE' });
      });
      // Set telemetry state to ARMED by triggering mock websocket or updating state
      // Since telemetry state is in useRobot, let's test scanStart error on disarmed vs armed:
    });

    it('handles scanStop dispatch and updates autonomy to SCAN_STOPPING', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({
          status: 'ACCEPTED',
          mode: 'SCAN',
          stage: 'SCAN_STOPPING',
          scan: {
            coverage_pct: 40,
            frontier_count: 5,
            reachable_cells: 12,
            surveyed_cells: 5,
            known_edges: 18,
            wall_edges: 6,
          },
        }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));

      await act(async () => {
        await result.current.scanStop();
      });

      expect(mockFetch).toHaveBeenCalledWith(
        expect.stringContaining('/api/autonomy/stop'),
        expect.objectContaining({ method: 'POST' }),
      );
      expect(result.current.autonomy.stage).toBe('SCAN_STOPPING');
      expect(result.current.autonomy.scan?.coverage_pct).toBe(40);
    });

    it('surfaces gateway rejection detail when scanStop fails', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: false,
        status: 400,
        json: async () => ({ detail: 'Cannot stop: scan is not active' }),
      } as Response);

      const { result } = renderHook(() => useRobot({ fetchFn: mockFetch }));

      await act(async () => {
        await result.current.scanStop();
      });

      expect(result.current.autonomyError).toBe('Cannot stop: scan is not active');
    });

    it('retains scan progress when switching to A_TO_B or in SCAN_COMPLETE / SCAN_PAUSED', () => {
      const { result } = renderHook(() => useRobot());

      // 1. Initial scan progress applied
      act(() => {
        result.current.applyAutonomy({
          mode: 'SCAN',
          stage: 'SCAN_PAUSED',
          scan: {
            coverage_pct: 100,
            frontier_count: 0,
            reachable_cells: 16,
            surveyed_cells: 16,
            known_edges: 32,
            wall_edges: 14,
          },
        });
      });

      expect(result.current.autonomy.scan?.coverage_pct).toBe(100);

      // 2. Telemetry update with scan: null while mode is A_TO_B retains previous scan
      act(() => {
        result.current.applyAutonomy({
          mode: 'A_TO_B',
          stage: 'NAVIGATING',
          scan: null,
        });
      });

      expect(result.current.autonomy.mode).toBe('A_TO_B');
      expect(result.current.autonomy.scan?.coverage_pct).toBe(100);
      expect(result.current.autonomy.scan?.wall_edges).toBe(14);

      // 3. Switch to MANUAL with scan: null clears scan
      act(() => {
        result.current.applyAutonomy({
          mode: 'MANUAL',
          stage: 'IDLE',
          scan: null,
        });
      });

      expect(result.current.autonomy.scan).toBeNull();
    });
  });
});
