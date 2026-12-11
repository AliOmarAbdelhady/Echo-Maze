import {
  describeFaultReason,
  getFriendlyStatus,
  type StatusInput,
} from '../../src/logic/statusMapping';

describe('statusMapping', () => {
  it('maps FAULT_LINK to the one required recovery action', () => {
    const status = getFriendlyStatus({ robotState: 'FAULT_LINK', mode: 'MANUAL', stage: 'IDLE' });
    expect(status.headline).toBe('Connection lost');
    expect(status.nextAction).toContain('continues by itself');
  });

  it('shows the two-second stillness step after link-fault DISARM', () => {
    const status = getFriendlyStatus({ robotState: 'DISARMED', mode: 'MANUAL', stage: 'IDLE', postLinkDisarm: true });
    expect(status.headline).toBe('Keep the car still');
    expect(status.nextAction).toContain('2 seconds');
  });

  it('explains that firmware FAULT_SENSOR can be the battery cut-off', () => {
    const status = getFriendlyStatus({ robotState: 'FAULT_SENSOR', mode: 'MANUAL', stage: 'IDLE' });
    expect(status.headline).toBe('Sensor or battery safety fault');
    expect(status.nextAction).toContain('the battery');
  });
  describe('describeFaultReason', () => {
    it('returns default wording for empty or missing reason', () => {
      const w = describeFaultReason('');
      expect(w.headline).toBe('Robot Stopped');
      expect(w.description).toBe('The robot stopped for safety.');
      expect(w.nextAction).toBe('Place the car again (tap its square), then pick a mission.');
    });

    it('maps E-STOP latched', () => {
      const w = describeFaultReason('E-STOP latched by operator');
      expect(w.headline).toBe('Emergency Stop Active');
      expect(w.description).toContain('motors are cut for safety');
    });

    it('maps NO EXIT FOUND with accurate wording (does not say "not sure where it is")', () => {
      const w = describeFaultReason('no exit found: every border edge is a wall');
      expect(w.headline).toBe('No Exit Found');
      expect(w.description).toBe(
        'The robot checked the maze border it could reach and every edge there has a wall, so no way out was found.',
      );
      expect(w.nextAction).toContain('Place the car again');
    });

    it('maps goal unreachable', () => {
      const w = describeFaultReason('goal unreachable: path blocked by walls');
      expect(w.headline).toBe('Target Unreachable');
      expect(w.description).toContain('walls the robot has confirmed block every path');
    });

    it('maps link lost', () => {
      const w = describeFaultReason('link lost after 500ms timeout');
      expect(w.headline).toBe('Connection Lost');
      expect(w.description).toContain('stopped hearing from the controller');
    });

    it('maps escape not confirmed', () => {
      const w = describeFaultReason('escape not confirmed by side sensors');
      expect(w.headline).toBe('Exit Not Confirmed');
      expect(w.description).toContain('side sensors did not confirm open space');
    });

    it('maps arrival not confirmed', () => {
      const w = describeFaultReason('arrival not confirmed at target cell');
      expect(w.headline).toBe('Arrival Not Confirmed');
      expect(w.description).toContain('walls the robot sees do not match its map');
    });

    it('maps pose lost', () => {
      const w = describeFaultReason('pose lost: no cell match');
      expect(w.headline).toBe('Position Lost');
      expect(w.description).toContain('no longer match any cell it knows');
    });

    it('maps position uncertain', () => {
      const w = describeFaultReason('position uncertain: high variance in distance');
      expect(w.headline).toBe('Position Uncertain');
      expect(w.description).toContain('distance measurements do not agree');
    });

    it('maps FWD_CELL blocked repeatedly to Path Blocked', () => {
      const w = describeFaultReason('FWD_CELL blocked repeatedly: 3 forward moves rejected');
      expect(w.headline).toBe('Path Blocked');
      expect(w.description).toContain('forward moves were refused several times');
    });

    it('maps bounded repeated failures, including the new four-attempt budget', () => {
      const w = describeFaultReason('primitive command failed twice in cell (1,2)');
      expect(w.headline).toBe('Move Failed Repeatedly');
      expect(w.description).toContain('retried up to four times');
      expect(describeFaultReason('TURN_L90 failed 4 times (timeout)').headline).toBe('Move Failed Repeatedly');
    });

    it('maps slip to Traction Lost', () => {
      const w = describeFaultReason('wheel slip detected during turn');
      expect(w.headline).toBe('Traction Lost');
      expect(w.description).toContain('Wheel slip was detected');
    });

    it('maps sonar alert', () => {
      const w = describeFaultReason('front sonar timeout');
      expect(w.headline).toBe('Sensor Alert');
      expect(w.description).toContain('ultrasonic sensor problem');
    });

    it('falls back to raw technical reason for unknown strings without inventing interpretations', () => {
      const w = describeFaultReason('motor_driver_thermal_throttling_95C');
      expect(w.headline).toBe('Robot Faulted');
      expect(w.description).toBe(
        'The robot stopped for safety. Technical reason: "motor_driver_thermal_throttling_95C"',
      );
      expect(w.nextAction).toBe('Place the car again (tap its square), then pick a mission.');
    });
  });

  describe('getFriendlyStatus', () => {
    it('surfaces E-STOP as danger and latched', () => {
      const input: StatusInput = {
        robotState: 'FAULT_ESTOP',
        mode: 'MANUAL',
        stage: 'IDLE',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('danger');
      expect(status.headline).toBe('Emergency Stop Active');
      expect(status.isEstopLatched).toBe(true);
      expect(status.requiresRecover).toBe(true);
    });

    it('surfaces fault mask 0x01 as E-STOP if disarmed', () => {
      const input: StatusInput = {
        robotState: 'DISARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        faultMask: 0x01,
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('danger');
      expect(status.headline).toBe('Emergency Stop Active');
      expect(status.isEstopLatched).toBe(true);
      expect(status.requiresRecover).toBe(true);
    });

    it('surfaces fault_reason when present', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'ESCAPE',
        stage: 'FAULT',
        faultReason: 'no exit found: perimeter closed',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('danger');
      expect(status.headline).toBe('No Exit Found');
      expect(status.requiresRecover).toBe(true);
      expect(status.isEstopLatched).toBe(false);
    });

    it('surfaces invalid sensor readings as Sensor Alert', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        valid: false,
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('danger');
      expect(status.headline).toBe('Sensor Alert');
      expect(status.requiresRecover).toBe(true);
    });

    it('prompts Place the car when DISARMED and not placed', () => {
      const input: StatusInput = {
        robotState: 'DISARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        hasPlacedRobot: false,
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('info');
      expect(status.headline).toBe('Place the car');
      expect(status.requiresRecover).toBe(false);
    });

    it('says Ready (pick a mission) when DISARMED and already placed', () => {
      const input: StatusInput = {
        robotState: 'DISARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        hasPlacedRobot: true,
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('info');
      expect(status.headline).toBe('Ready');
      expect(status.requiresRecover).toBe(false);
    });

    it('surfaces Escaped! on ESCAPED stage', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'ESCAPE',
        stage: 'ESCAPED',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('success');
      expect(status.headline).toBe('Escaped!');
    });

    it('surfaces Arrived! on ARRIVED stage', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'A_TO_B',
        stage: 'ARRIVED',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('success');
      expect(status.headline).toBe('Arrived!');
    });

    it('surfaces Checking Exit on CONFIRMING_EXIT stage', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'ESCAPE',
        stage: 'CONFIRMING_EXIT',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('warning');
      expect(status.headline).toBe('Checking Exit...');
    });

    it('surfaces Exploring Maze on EXPLORING stage', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'ESCAPE',
        stage: 'EXPLORING',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('warning');
      expect(status.headline).toBe('Exploring Maze...');
    });

    it('surfaces Driving to Target on TRACKING_PATH or NAVIGATING', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'A_TO_B',
        stage: 'TRACKING_PATH',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('info');
      expect(status.headline).toBe('Driving to Target...');
    });

    it('surfaces Driving Manually when mode is MANUAL and keysActive', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        keysActive: true,
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('success');
      expect(status.headline).toBe('Driving Manually');
    });

    it('surfaces Forward Blocked over Driving Manually when manualBlocked is set', () => {
      const inputObstacle: StatusInput = {
        robotState: 'ARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        keysActive: true,
        manualBlocked: 'obstacle',
      };
      const statusObstacle = getFriendlyStatus(inputObstacle);
      expect(statusObstacle.severity).toBe('warning');
      expect(statusObstacle.headline).toBe('Forward Blocked');
      expect(statusObstacle.description).toContain('obstacle too close ahead');

      const inputRefused: StatusInput = {
        robotState: 'ARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
        keysActive: true,
        manualBlocked: 'refused',
      };
      const statusRefused = getFriendlyStatus(inputRefused);
      expect(statusRefused.severity).toBe('warning');
      expect(statusRefused.headline).toBe('Forward Blocked');
      expect(statusRefused.description).toContain('refused the drive command');
    });

    it('surfaces Ready — Target Selected when selectedCell is set and ARMED', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'A_TO_B',
        stage: 'IDLE',
        selectedCell: { row: 3, col: 4 },
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('success');
      expect(status.headline).toBe('Ready — Target Selected');
      expect(status.description).toContain('(3, 4)');
    });

    it('surfaces Ready — Choose a Mode when ARMED and idle', () => {
      const input: StatusInput = {
        robotState: 'ARMED',
        mode: 'MANUAL',
        stage: 'IDLE',
      };
      const status = getFriendlyStatus(input);
      expect(status.severity).toBe('success');
      expect(status.headline).toBe('Ready — Choose a Mode');
    });

    describe('Scan mode stages parity', () => {
      it('surfaces SCANNING stage with coverage and frontier count when armed', () => {
        const input: StatusInput = {
          robotState: 'ARMED',
          mode: 'SCAN',
          stage: 'SCANNING',
          scan: {
            coverage_pct: 40,
            frontier_count: 5,
            reachable_cells: 10,
            surveyed_cells: 4,
            known_edges: 15,
            wall_edges: 6,
          },
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('warning');
        expect(status.headline).toBe('Scanning Maze...');
        expect(status.description).toBe('Mapping walls and exploring frontiers (40% coverage, 5 frontiers)...');
        expect(status.nextAction).toBe('Use Stop scanning to pause at any time.');
        expect(status.requiresRecover).toBe(false);
      });

      it('surfaces SCANNING fallback description when scan object is null', () => {
        const input: StatusInput = {
          robotState: 'ARMED',
          mode: 'SCAN',
          stage: 'SCANNING',
          scan: null,
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('warning');
        expect(status.headline).toBe('Scanning Maze...');
        expect(status.description).toBe('Robot is mapping walls and exploring frontiers...');
      });

      it('surfaces SCAN_STOPPING stage when armed', () => {
        const input: StatusInput = {
          robotState: 'ARMED',
          mode: 'SCAN',
          stage: 'SCAN_STOPPING',
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('warning');
        expect(status.headline).toBe('Stopping...');
        expect(status.description).toBe('Stopping scan and reconciling robot position...');
        expect(status.nextAction).toBe('Stand by while scan halts safely.');
      });

      it('surfaces SCAN_PAUSED stage when armed', () => {
        const input: StatusInput = {
          robotState: 'ARMED',
          mode: 'SCAN',
          stage: 'SCAN_PAUSED',
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('info');
        expect(status.headline).toBe('Scan Paused');
        expect(status.description).toBe('Map and scan progress retained. Motors armed.');
        expect(status.nextAction).toBe('Click Resume scan or choose another mode.');
      });

      it('surfaces SCAN_COMPLETE stage with wall count when armed', () => {
        const input: StatusInput = {
          robotState: 'ARMED',
          mode: 'SCAN',
          stage: 'SCAN_COMPLETE',
          scan: {
            coverage_pct: 100,
            frontier_count: 0,
            reachable_cells: 16,
            surveyed_cells: 16,
            known_edges: 32,
            wall_edges: 12,
          },
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('success');
        expect(status.headline).toBe('Scan complete');
        expect(status.description).toBe('Scan complete: 100% of reachable cells, 12 walls found.');
        expect(status.nextAction).toBe('Ready for A→B navigation or next run.');
      });

      it('surfaces SCAN_COMPLETE stage when disarmed', () => {
        const input: StatusInput = {
          robotState: 'DISARMED',
          mode: 'SCAN',
          stage: 'SCAN_COMPLETE',
          scan: {
            coverage_pct: 100,
            frontier_count: 0,
            reachable_cells: 16,
            surveyed_cells: 16,
            known_edges: 32,
            wall_edges: 8,
          },
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('success');
        expect(status.headline).toBe('Scan complete');
        expect(status.description).toBe('Scan complete: 100% of reachable cells, 8 walls found.');
        expect(status.nextAction).toBe('Ready for next navigation run.');
      });

      it('surfaces SCAN_INCOMPLETE stage with reason when armed', () => {
        const input: StatusInput = {
          robotState: 'ARMED',
          mode: 'SCAN',
          stage: 'SCAN_INCOMPLETE',
          scan: {
            coverage_pct: 75,
            frontier_count: 2,
            reachable_cells: 12,
            surveyed_cells: 8,
            known_edges: 20,
            wall_edges: 7,
            reason: 'Position uncertain: localization lost near border',
          },
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('warning');
        expect(status.headline).toBe('Scan incomplete');
        expect(status.description).toBe('The robot could not confirm which cell it is in, so it parked safely.');
        expect(status.nextAction).toBe('Go to a cell or Escape now, or press Scan to start a fresh map.');
        expect(status.requiresRecover).toBe(false);
      });

      it('surfaces SCAN_INCOMPLETE stage when disarmed', () => {
        const input: StatusInput = {
          robotState: 'DISARMED',
          mode: 'SCAN',
          stage: 'SCAN_INCOMPLETE',
          scan: {
            coverage_pct: 50,
            frontier_count: 4,
            reachable_cells: 8,
            surveyed_cells: 4,
            known_edges: 10,
            wall_edges: 3,
            reason: 'Scan stopped before all frontiers were explored.',
          },
        };
        const status = getFriendlyStatus(input);
        expect(status.severity).toBe('warning');
        expect(status.headline).toBe('Scan incomplete');
        expect(status.description).toBe('Some maze edges are still unconfirmed, so the saved map is incomplete.');
        expect(status.nextAction).toBe('Go to a cell or Escape now, or press Scan to start a fresh map.');
        expect(status.requiresRecover).toBe(false);
      });
    });

  });

  describe('no maze around the car (real-car open room, 2026-12-08)', () => {
    const base: StatusInput = {
      robotState: 'ARMED', mode: 'SCAN', stage: 'SCAN_INCOMPLETE',
      scan: { coverage_pct: 10, frontier_count: 3, reachable_cells: 16, surveyed_cells: 1, known_edges: 2, wall_edges: 0,
              reason: 'Markov recovery unresolved after 5 steps' },
    };
    it('says "No maze detected" when no sonar sees anything within two cells', () => {
      const s = getFriendlyStatus({ ...base, sonarMm: { front: 1506, left: 2672, right: 0 } });
      expect(s.headline).toBe('No maze detected');
      expect(s.nextAction).toBe('Put the car inside the maze and tap its square.');
      expect(s.requiresRecover).toBe(true);
    });
    it('keeps the normal scan-incomplete message when a wall is close', () => {
      const s = getFriendlyStatus({ ...base, sonarMm: { front: 169, left: 1200, right: 0 } });
      expect(s.headline).toBe('Scan incomplete');
    });
    it('never claims "no maze" for a lost link or without sonar data', () => {
      expect(getFriendlyStatus({ ...base, stage: 'FAULT', faultReason: 'link lost', sonarMm: { front: 0, left: 0, right: 0 } }).headline)
        .not.toBe('No maze detected');
      expect(getFriendlyStatus(base).headline).toBe('Scan incomplete');
    });
  });
});

describe('owner decision 2026-12-09: no ARM/DISARM/Recover buttons', () => {
  it('RECONNECTING says the car continues by itself; E-STOP still wins', () => {
    const r = getFriendlyStatus({ robotState: 'FAULT_LINK', mode: 'SCAN', stage: 'RECONNECTING', faultReason: 'link lost' } as any);
    expect(r.headline).toBe('Reconnecting...');
    expect(r.requiresRecover).toBe(false);
    const e = getFriendlyStatus({ robotState: 'FAULT_ESTOP', mode: 'SCAN', stage: 'RECONNECTING' } as any);
    expect(e.isEstopLatched).toBe(true);
  });

  it('no guidance tells the owner to press ARM, DISARM or Recover', () => {
    const fs = require('fs');
    const path = require('path');
    const src = fs.readFileSync(path.resolve(process.cwd(), 'src/logic/statusMapping.ts'), 'utf8');
    expect(src).not.toMatch(/press (ARM|DISARM|Recover)\b|\bre-arm\b|Arm Motors/i);
  });
});
