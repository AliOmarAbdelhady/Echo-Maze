import {
  waitForRobotState,
  isCellMismatch,
  executeDisarmStep,
  executePlacementAndArm,
} from '../../src/logic/recoverFlow';

describe('recoverFlow', () => {
  const gatewayBase = 'http://127.0.0.1:8080';

  describe('isCellMismatch', () => {
    it('returns false when entered coordinates match last known coordinates', () => {
      expect(isCellMismatch(2, 3, 2, 3)).toBe(false);
    });

    it('returns true when row or col differs by >= 1', () => {
      expect(isCellMismatch(2, 4, 2, 3)).toBe(true);
      expect(isCellMismatch(1, 3, 2, 3)).toBe(true);
      expect(isCellMismatch(0, 0, 2, 3)).toBe(true);
    });
  });

  describe('waitForRobotState', () => {
    it('resolves when robot state matches wanted state for 2 consecutive polls', async () => {
      let callCount = 0;
      const mockFetch = (jest.fn() as any).mockImplementation(async () => {
        callCount++;
        // 1st poll: FAULT_ESTOP, 2nd poll: DISARMED, 3rd poll: DISARMED
        const state = callCount === 1 ? 'FAULT_ESTOP' : 'DISARMED';
        return {
          ok: true,
          status: 200,
          json: async () => ({ robot_state: state }),
        } as Response;
      });

      await waitForRobotState(gatewayBase, 'DISARMED', 1000, 10, mockFetch);
      expect(callCount).toBe(3); // 1 non-match + 2 stable matches
    });

    it('throws timeout error if wanted state is not confirmed', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({ robot_state: 'ARMED' }),
      } as Response);

      await expect(
        waitForRobotState(gatewayBase, 'DISARMED', 50, 10, mockFetch),
      ).rejects.toThrow('the robot did not confirm state DISARMED in time');
    });
  });

  describe('executeDisarmStep', () => {
    it('executes disarm, waits for DISARMED state, and transitions step to ASK_POSITION', async () => {
      const steps: string[] = [];
      const msgs: string[] = [];

      let pollCount = 0;
      const mockFetch = (jest.fn() as any).mockImplementation(async (url: any) => {
        if (String(url).endsWith('/api/disarm')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        if (String(url).endsWith('/api/status')) {
          pollCount++;
          return {
            ok: true,
            status: 200,
            json: async () => ({ robot_state: 'DISARMED' }),
          } as Response;
        }
        return { ok: true, status: 200, json: async () => ({}) } as Response;
      });

      await executeDisarmStep(
        gatewayBase,
        {
          onStepChange: (s) => steps.push(s),
          onStatusMsg: (m) => msgs.push(m),
        },
        mockFetch,
      );

      expect(steps).toEqual(['DISARMING', 'ASK_POSITION']);
      expect(msgs[msgs.length - 1]).toContain('Step 1 complete: Disarmed');
    });

    it('handles disarm failure by setting ERROR step', async () => {
      const steps: string[] = [];
      const errors: string[] = [];

      const mockFetch = (jest.fn() as any).mockImplementation(async (url: any) => {
        if (String(url).endsWith('/api/disarm')) {
          return {
            ok: false,
            status: 500,
            json: async () => ({ detail: 'DISARM communication error' }),
          } as Response;
        }
        return { ok: true, status: 200, json: async () => ({}) } as Response;
      });

      await expect(
        executeDisarmStep(
          gatewayBase,
          {
            onStepChange: (s) => steps.push(s),
            onErrorMsg: (e) => errors.push(e),
          },
          mockFetch,
        ),
      ).rejects.toThrow();

      expect(steps).toContain('ERROR');
      expect(errors[errors.length - 1]).toContain('DISARM communication error');
    });
  });

  describe('executePlacementAndArm', () => {
    it('realigns then arms successfully with confirmed ARMED state', async () => {
      const steps: string[] = [];
      let successCalled = false;

      const mockFetch = (jest.fn() as any).mockImplementation(async (url: any) => {
        if (String(url).endsWith('/api/brain/realign')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        if (String(url).endsWith('/api/arm')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        if (String(url).endsWith('/api/status')) {
          return { ok: true, status: 200, json: async () => ({ robot_state: 'ARMED' }) } as Response;
        }
        return { ok: true, status: 200, json: async () => ({}) } as Response;
      });

      await executePlacementAndArm({
        gatewayBase,
        row: 1,
        col: 2,
        heading: 0,
        fetchFn: mockFetch,
        onStepChange: (s) => steps.push(s),
        onRecoverSuccess: () => {
          successCalled = true;
        },
      });

      expect(steps).toEqual(['PLACING', 'ARMING', 'DONE']);
      expect(successCalled).toBe(true);
    });

    it('retries ARM bounded times if initial ARM fails', async () => {
      const steps: string[] = [];
      let armAttempts = 0;

      const mockFetch = (jest.fn() as any).mockImplementation(async (url: any) => {
        if (String(url).endsWith('/api/brain/realign')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        if (String(url).endsWith('/api/arm')) {
          armAttempts++;
          if (armAttempts === 1) {
            return {
              ok: false,
              status: 409,
              json: async () => ({ detail: 'ERR_BAD_STATE: not ready yet' }),
            } as Response;
          }
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        if (String(url).endsWith('/api/status')) {
          const state = armAttempts >= 2 ? 'ARMED' : 'DISARMED';
          return { ok: true, status: 200, json: async () => ({ robot_state: state }) } as Response;
        }
        return { ok: true, status: 200, json: async () => ({}) } as Response;
      });

      await executePlacementAndArm({
        gatewayBase,
        row: 1,
        col: 2,
        heading: 0,
        maxArmAttempts: 3,
        fetchFn: mockFetch,
        onStepChange: (s) => steps.push(s),
      });

      expect(armAttempts).toBe(2);
      expect(steps).toContain('DONE');
    });

    it('fails with bounded retry error if all arm attempts fail', async () => {
      const steps: string[] = [];
      const errors: string[] = [];

      const mockFetch = (jest.fn() as any).mockImplementation(async (url: any) => {
        if (String(url).endsWith('/api/brain/realign')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) } as Response;
        }
        if (String(url).endsWith('/api/arm')) {
          return {
            ok: false,
            status: 409,
            json: async () => ({ detail: 'ERR_BAD_STATE' }),
          } as Response;
        }
        if (String(url).endsWith('/api/status')) {
          return { ok: true, status: 200, json: async () => ({ robot_state: 'DISARMED' }) } as Response;
        }
        return { ok: true, status: 200, json: async () => ({}) } as Response;
      });

      await expect(
        executePlacementAndArm({
          gatewayBase,
          row: 1,
          col: 2,
          heading: 0,
          maxArmAttempts: 2,
          fetchFn: mockFetch,
          onStepChange: (s) => steps.push(s),
          onErrorMsg: (e) => errors.push(e),
        }),
      ).rejects.toThrow('Arm did not succeed after 2 attempts');

      expect(steps).toContain('ERROR');
      expect(errors[errors.length - 1]).toContain('Arm did not succeed after 2 attempts');
    });
  });
});
