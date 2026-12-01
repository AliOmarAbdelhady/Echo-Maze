import { api, ApiError } from '../../src/logic/api';

describe('api client', () => {
  const gatewayBase = 'http://127.0.0.1:8080';

  it('fetchStatus sends GET /api/status and parses response', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ robot_state: 'ARMED', fault_mask: 0 }),
    } as Response);

    const res = await api.fetchStatus(gatewayBase, mockFetch);
    expect(res.robot_state).toBe('ARMED');
    expect(mockFetch).toHaveBeenCalledWith(`${gatewayBase}/api/status`, { method: 'GET' });
  });

  it('fetchSimPose sends GET /api/sim/pose', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ available: true, row: 1, col: 2, heading: 0, heading_label: 'N' }),
    } as Response);

    const res = await api.fetchSimPose(gatewayBase, mockFetch);
    expect(res.available).toBe(true);
    expect(res.row).toBe(1);
    expect(mockFetch).toHaveBeenCalledWith(`${gatewayBase}/api/sim/pose`, { method: 'GET' });
  });

  it('postArm sends POST /api/arm', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK' }),
    } as Response);

    const res = await api.postArm(gatewayBase, mockFetch);
    expect(res.status).toBe('OK');
    expect(mockFetch).toHaveBeenCalledWith(`${gatewayBase}/api/arm`, { method: 'POST' });
  });

  it('postDisarm sends POST /api/disarm', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK' }),
    } as Response);

    const res = await api.postDisarm(gatewayBase, mockFetch);
    expect(res.status).toBe('OK');
    expect(mockFetch).toHaveBeenCalledWith(`${gatewayBase}/api/disarm`, { method: 'POST' });
  });

  it('postEstop sends POST /api/estop', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK' }),
    } as Response);

    const res = await api.postEstop(gatewayBase, mockFetch);
    expect(res.status).toBe('OK');
    expect(mockFetch).toHaveBeenCalledWith(`${gatewayBase}/api/estop`, { method: 'POST' });
  });

  it('postRealign sends JSON payload to /api/brain/realign', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK', message: 'placed at (2, 3)' }),
    } as Response);

    const res = await api.postRealign(
      gatewayBase,
      { start_row: 2, start_col: 3, start_heading: 1 },
      mockFetch,
    );
    expect(res.status).toBe('OK');
    expect(mockFetch).toHaveBeenCalledWith(
      `${gatewayBase}/api/brain/realign`,
      expect.objectContaining({
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ start_row: 2, start_col: 3, start_heading: 1 }),
      }),
    );
  });

  it('postAutonomyStart sends mode and goal_cell to /api/autonomy/start', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ mode: 'A_TO_B', stage: 'TRACKING_PATH' }),
    } as Response);

    const res = await api.postAutonomyStart(
      gatewayBase,
      { mode: 'A_TO_B', goal_cell: { row: 4, col: 5 } },
      mockFetch,
    );
    expect(res.mode).toBe('A_TO_B');
    expect(mockFetch).toHaveBeenCalledWith(
      `${gatewayBase}/api/autonomy/start`,
      expect.objectContaining({
        method: 'POST',
        body: JSON.stringify({ mode: 'A_TO_B', goal_cell: { row: 4, col: 5 } }),
      }),
    );
  });

  it('fetchMap sends GET /api/map and returns occupancy grid', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ width: 10, height: 10, resolution: 0.05, data: [0, 100] }),
    } as Response);

    const res = await api.fetchMap(gatewayBase, mockFetch);
    expect(res.width).toBe(10);
    expect(res.data.length).toBe(2);
  });

  it('postAutonomyStart sends mode SCAN to /api/autonomy/start', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({
        mode: 'SCAN',
        stage: 'SCANNING',
        scan: {
          coverage_pct: 0,
          frontier_count: 1,
          reachable_cells: 1,
          surveyed_cells: 0,
          known_edges: 0,
          wall_edges: 0,
        },
      }),
    } as Response);

    const res = await api.postAutonomyStart(gatewayBase, { mode: 'SCAN' }, mockFetch);
    expect(res.mode).toBe('SCAN');
    expect(res.stage).toBe('SCANNING');
    expect(res.scan?.coverage_pct).toBe(0);
    expect(mockFetch).toHaveBeenCalledWith(
      `${gatewayBase}/api/autonomy/start`,
      expect.objectContaining({
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ mode: 'SCAN' }),
      }),
    );
  });

  it('postAutonomyStop sends bodyless POST to /api/autonomy/stop', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({
        status: 'ACCEPTED',
        message: 'Scan stop requested',
        mode: 'SCAN',
        stage: 'SCAN_STOPPING',
      }),
    } as Response);

    const res = await api.postAutonomyStop(gatewayBase, mockFetch);
    expect(res.stage).toBe('SCAN_STOPPING');
    expect(mockFetch).toHaveBeenCalledWith(
      `${gatewayBase}/api/autonomy/stop`,
      { method: 'POST' },
    );
  });

  it('extracts gateway rejection detail for scan stop in progress (HTTP 409)', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: false,
      status: 409,
      json: async () => ({ detail: 'Scan stop in progress. Cannot start autonomy until safely paused.' }),
    } as Response);

    await expect(api.postAutonomyStart(gatewayBase, { mode: 'SCAN' }, mockFetch)).rejects.toThrow(ApiError);
    try {
      await api.postAutonomyStart(gatewayBase, { mode: 'SCAN' }, mockFetch);
    } catch (err: any) {
      expect(err.status).toBe(409);
      expect(err.detail).toBe('Scan stop in progress. Cannot start autonomy until safely paused.');
      expect(err.endpoint).toBe(`${gatewayBase}/api/autonomy/start`);
    }
  });

  it('extracts gateway rejection detail when brain is unavailable (HTTP 503)', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: false,
      status: 503,
      json: async () => ({ detail: 'Brain /autonomy/set service is not available.' }),
    } as Response);

    await expect(api.postAutonomyStop(gatewayBase, mockFetch)).rejects.toThrow(ApiError);
    try {
      await api.postAutonomyStop(gatewayBase, mockFetch);
    } catch (err: any) {
      expect(err.status).toBe(503);
      expect(err.detail).toBe('Brain /autonomy/set service is not available.');
      expect(err.endpoint).toBe(`${gatewayBase}/api/autonomy/stop`);
    }
  });


  it('postTeleopAcquire acquires teleop lease', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({
        granted: true,
        lease: { client_id: 'c1', expires_at_ms: Date.now() + 2000 },
      }),
    } as Response);

    const res = await api.postTeleopAcquire(gatewayBase, { client_id: 'c1', duration_ms: 2000 }, mockFetch);
    expect(res.granted).toBe(true);
    expect(res.lease?.client_id).toBe('c1');
  });

  it('postTeleopDrive sends drive command to /ws/teleop', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK' }),
    } as Response);

    const res = await api.postTeleopDrive(
      gatewayBase,
      { client_id: 'c1', seq: 12, vx: 0.5, wz: 0, ttl_ms: 300 },
      mockFetch,
    );
    expect(res.status).toBe('OK');
  });

  it('postMazeToggle sends algorithm and active state to /ws/maze', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK' }),
    } as Response);

    const res = await api.postMazeToggle(
      gatewayBase,
      { algorithm: 'FLOOD_FILL', active: true },
      mockFetch,
    );
    expect(res.status).toBe('OK');
  });

  it('postMazeSolve sends algorithm to /api/maze/solve', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK' }),
    } as Response);

    const res = await api.postMazeSolve(gatewayBase, { algorithm: 'WALL_LEFT' }, mockFetch);
    expect(res.status).toBe('OK');
  });

  it('extracts detail on HTTP error and throws ApiError', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: false,
      status: 409,
      json: async () => ({ detail: 'Robot is not ARMED. Arm it before starting autonomous mode.' }),
    } as Response);

    await expect(api.postAutonomyStart(gatewayBase, { mode: 'ESCAPE' }, mockFetch)).rejects.toThrow(
      ApiError,
    );
    try {
      await api.postAutonomyStart(gatewayBase, { mode: 'ESCAPE' }, mockFetch);
    } catch (err: any) {
      expect(err.status).toBe(409);
      expect(err.detail).toContain('not ARMED');
      expect(err.endpoint).toBe(`${gatewayBase}/api/autonomy/start`);
    }
  });

  it('handles network failure cleanly as ApiError with status 0', async () => {
    const mockFetch = (jest.fn() as any).mockRejectedValue(new Error('Connection refused'));

    await expect(api.fetchStatus(gatewayBase, mockFetch)).rejects.toThrow(ApiError);
    try {
      await api.fetchStatus(gatewayBase, mockFetch);
    } catch (err: any) {
      expect(err.status).toBe(0);
      expect(err.detail).toContain('Connection refused');
    }
  });
});
