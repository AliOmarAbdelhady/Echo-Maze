import {
  computeDrive,
  checkManualBlock,
  TeleopController,
  MANUAL_BLOCK_RANGE_MM,
} from '../../src/logic/teleop';

describe('teleop', () => {
  describe('computeDrive', () => {
    it('computes correct velocities for Dpad directions', () => {
      expect(computeDrive('UP', 0.5)).toEqual({ vx: 0.5, wz: 0 });
      expect(computeDrive('DOWN', 0.5)).toEqual({ vx: -0.5, wz: 0 });
      expect(computeDrive('LEFT', 0.5)).toEqual({ vx: 0, wz: 1.5 }); // 0.5 * 3
      expect(computeDrive('RIGHT', 0.5)).toEqual({ vx: 0, wz: -1.5 });
      expect(computeDrive('STOP', 0.5)).toEqual({ vx: 0, wz: 0 });
    });
  });

  describe('checkManualBlock', () => {
    it('refuses forward motion within 150mm of a wall with exact wording', () => {
      const { blocked, notice } = checkManualBlock(0.5, 120);
      expect(blocked).toBe(true);
      expect(notice).toBe(
        'Forward is refused: the wall ahead is only 120 mm away. Turn or reverse to move.',
      );
    });

    it('allows forward motion beyond 150mm', () => {
      const { blocked, notice } = checkManualBlock(0.5, 300);
      expect(blocked).toBe(false);
      expect(notice).toBeNull();
    });

    it('allows reverse and turning motions even when close to a wall', () => {
      expect(checkManualBlock(-0.5, 50).blocked).toBe(false);
      expect(checkManualBlock(0, 50).blocked).toBe(false);
    });
  });

  describe('TeleopController', () => {
    let mockFetch: any;
    let ctl: TeleopController;
    let robotState = 'ARMED';
    let frontRange = 400;
    const notices: (string | null)[] = [];

    beforeEach(() => {
      jest.useFakeTimers();
      robotState = 'ARMED';
      frontRange = 400;
      notices.length = 0;

      mockFetch = (jest.fn() as any).mockImplementation(async (url: any) => {
        if (String(url).endsWith('/api/teleop/acquire')) {
          return {
            ok: true,
            status: 200,
            json: async () => ({
              granted: true,
              lease: { client_id: 'test-client', expires_at_ms: Date.now() + 5000 },
            }),
          } as Response;
        }
        if (String(url).endsWith('/ws/teleop')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        return { ok: true, status: 200, json: async () => ({}) } as Response;
      });

      ctl = new TeleopController({
        gatewayBase: 'http://localhost:8080',
        clientId: 'test-client',
        getRobotState: () => robotState,
        getFrontRangeMm: () => frontRange,
        onNotice: (n) => notices.push(n),
        fetchFn: mockFetch,
      });
    });

    afterEach(() => {
      ctl.destroy();
      jest.useRealTimers();
    });

    it('does not send drive command if robot is DISARMED', async () => {
      robotState = 'DISARMED';
      await ctl.sendDrive(0.5, 0);
      expect(mockFetch).not.toHaveBeenCalled();
    });

    it('acquires lease and sends drive command when ARMED', async () => {
      await ctl.sendDrive(0.5, 0);

      // Verify acquire was called
      expect(mockFetch).toHaveBeenCalledWith(
        'http://localhost:8080/api/teleop/acquire',
        expect.anything(),
      );

      // Verify drive was sent
      expect(mockFetch).toHaveBeenCalledWith(
        'http://localhost:8080/ws/teleop',
        expect.objectContaining({
          body: JSON.stringify({
            client_id: 'test-client',
            seq: 0,
            vx: 0.5,
            wz: 0,
            ttl_ms: 300,
          }),
        }),
      );
    });

    it('surfaces manual block notice when driving forward near wall', async () => {
      frontRange = 100;
      await ctl.sendDrive(0.5, 0);
      expect(notices[notices.length - 1]).toContain('Forward is refused: the wall ahead is only 100 mm away');
    });

    it('repeats drive command on hold and sends (0,0) on release after hold', async () => {
      await ctl.acquireLease(5000);
      ctl.startHold('UP', 0.5);
      await Promise.resolve();

      // Tick 1 (100ms)
      jest.advanceTimersByTime(100);
      await Promise.resolve();

      // Tick 2 (100ms)
      jest.advanceTimersByTime(100);
      await Promise.resolve();

      // Tick 3 (50ms - total elapsed 250ms)
      jest.advanceTimersByTime(50);
      await Promise.resolve();

      // Release hold
      ctl.stopHold(true);
      await Promise.resolve();

      const calls = mockFetch.mock.calls
        .filter(([url]: any[]) => String(url).endsWith('/ws/teleop'))
        .map(([, init]: any[]) => JSON.parse((init as any).body));

      expect(calls.length).toBeGreaterThanOrEqual(3);
      expect(calls[calls.length - 1].vx).toBe(0);
      expect(calls[calls.length - 1].wz).toBe(0);
    });
  });
});
