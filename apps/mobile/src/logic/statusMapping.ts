export type BannerSeverity = 'info' | 'success' | 'warning' | 'danger';

export interface FriendlyStatus {
  severity: BannerSeverity;
  headline: string;
  description: string;
  nextAction: string;
  requiresRecover: boolean;
  isEstopLatched: boolean;
}

export interface FaultWording {
  headline: string;
  description: string;
  nextAction: string;
}

export interface ScanProgress {
  coverage_pct: number;
  frontier_count: number;
  reachable_cells: number;
  surveyed_cells: number;
  known_edges: number;
  wall_edges: number;
  unreachable_cells?: number | null;
  unreachable_edges?: number | null;
  reason?: string | null;
}

export interface StatusInput {
  robotState: string;
  mode: string;
  stage: string;
  faultReason?: string;
  faultMask?: number;
  valid?: boolean;
  keysActive?: boolean;
  /** Firmware refusal reason while a manual command is held ('refused' | 'obstacle').
   *  When set, the banner must not claim "driving active": the motors are at 0. */
  manualBlocked?: string;
  selectedCell?: { row: number; col: number } | null;
  hasPlacedRobot?: boolean;
  scan?: ScanProgress | null;
  /** Live sonar distances (mm, 0 = no echo) for the 'no maze around the car' hint. */
  sonarMm?: SonarSnapshot | null;
  /** True after a FAULT_LINK was cleared by DISARM, until the next ARM. */
  postLinkDisarm?: boolean;
}

// ---------------------------------------------------------------------------
// fault_reason -> plain language. Every distinct reason the brain can emit
// (echomaze_brain brain_node.py + core/navigator.py, audited 2026-11-18) gets
// its OWN correct sentence; unknown strings fall back to showing the raw
// technical reason instead of a wrong generic guess ("not sure where it is"
// was shown for 'no exit found: every border edge is a wall' — fixed).
// The brain appends measured numbers to several reasons (mm, cells, detail),
// so most entries match by prefix / containment.
// ---------------------------------------------------------------------------
const FAULT_REASON_MAPPINGS: Array<{ how: 'prefix' | 'contains'; needle: string; wording: FaultWording }> = [
  {
    how: 'prefix', needle: 'E-STOP latched',
    wording: {
      headline: 'Emergency Stop Active',
      description: 'Emergency stop is on. The motors are cut for safety.',
      nextAction: 'Tap a mission to continue from here, or place the car again if you moved it.',
    },
  },
  {
    how: 'prefix', needle: 'no exit found',
    wording: {
      headline: 'No Exit Found',
      description: 'The robot checked the maze border it could reach and every edge there has a wall, so no way out was found.',
      nextAction: 'Place the car again, or use a maze that has an exit.',
    },
  },
  {
    how: 'prefix', needle: 'goal unreachable',
    wording: {
      headline: 'Target Unreachable',
      description: 'The walls the robot has confirmed block every path to the chosen target cell.',
      nextAction: 'Pick a different target cell on the map, or place the car again.',
    },
  },
  {
    how: 'prefix', needle: 'link lost',
    wording: {
      headline: 'Connection Lost',
      description: 'The robot stopped hearing from the controller and cut the motors for safety.',
      nextAction: 'The car continues by itself when the link is back. Check that the laptop stack is running.',
    },
  },
  {
    how: 'prefix', needle: 'escape not confirmed',
    wording: {
      headline: 'Exit Not Confirmed',
      description: 'A gap was found, but the side sensors did not confirm open space outside the maze, so the robot did not drive out.',
      nextAction: 'Place the car again and try Escape.',
    },
  },
  {
    how: 'prefix', needle: 'arrival not confirmed',
    wording: {
      headline: 'Arrival Not Confirmed',
      description: 'At the goal cell, the walls the robot sees do not match its map, so arrival could not be confirmed.',
      nextAction: 'Place the car again, then pick the target.',
    },
  },
  {
    how: 'prefix', needle: 'pose lost',
    wording: {
      headline: 'Position Lost',
      description: 'The robot\u2019s sensor readings no longer match any cell it knows, so it stopped instead of guessing.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: 'position uncertain',
    wording: {
      headline: 'Position Uncertain',
      description: 'The distance measurements do not agree with the robot\u2019s map, so it stopped rather than guess its cell.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: 'brain first observed the robot already ARMED',
    wording: {
      headline: 'Position Reference Invalid',
      description: 'The robot was already armed when its brain started, so the map\u2019s heading reference is unknown.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: "the car's facing is unknown",
    wording: {
      headline: 'Position Reference Invalid',
      description: 'The robot was already armed when its brain started, so the map\u2019s heading reference is unknown.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: 'heading frame reset',
    wording: {
      headline: 'Position Reference Reset',
      description: 'The car was restarted, so it no longer knows which way it faces on the map.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: "the car restarted",
    wording: {
      headline: 'Position Reference Reset',
      description: 'The car was restarted, so it no longer knows which way it faces on the map.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: 'waiting for DISARMED state before first ARM',
    wording: {
      headline: 'Waiting for First Arm',
      description: 'The car must stop once so it can learn which way it faces.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: 'no CELL_OBS after primitive',
    wording: {
      headline: 'Sensors Not Responding',
      description: 'No fresh sonar observation arrived after the last move (sensor or link problem).',
      nextAction: 'Place the car again; if it repeats, restart the stack.',
    },
  },
  {
    how: 'prefix', needle: 'no fresh CELL_OBS',
    wording: {
      headline: 'Sensors Not Responding',
      description: 'No fresh sonar observation arrived to confirm the robot\u2019s position.',
      nextAction: 'Place the car again; if it repeats, restart the stack.',
    },
  },
  {
    how: 'prefix', needle: 'no fresh observation after failed primitive',
    wording: {
      headline: 'Sensors Not Responding',
      description: 'After a failed move, no fresh sonar observation arrived, so the robot stopped for safety.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    },
  },
  {
    how: 'prefix', needle: 'FWD_CELL blocked repeatedly',
    wording: {
      headline: 'Path Blocked',
      description: 'Something blocks the road ahead: forward moves were refused several times in a row.',
      nextAction: 'Place the car again, or drive away with the arrows.',
    },
  },
  {
    how: 'contains', needle: 'failed ',
    wording: {
      headline: 'Move Failed Repeatedly',
      description: 'A move or turn still failed after the robot stopped, re-sensed, and retried up to four times.',
      nextAction: 'Place the car again, then try again.',
    },
  },
  {
    how: 'contains', needle: 'slip',
    wording: {
      headline: 'Traction Lost',
      description: 'Wheel slip was detected on the surface.',
      nextAction: 'Check the wheels and the floor, then pick a mission again.',
    },
  },
  {
    how: 'contains', needle: 'sonar',
    wording: {
      headline: 'Sensor Alert',
      description: 'An ultrasonic sensor problem stopped the robot.',
      nextAction: 'Check the front and side sensor clearance, then pick a mission again.',
    },
  },
];

export function describeFaultReason(reason: string): FaultWording {
  const r = (reason || '').trim();
  if (r.length === 0) {
    return {
      headline: 'Robot Stopped',
      description: 'The robot stopped for safety.',
      nextAction: 'Place the car again (tap its square), then pick a mission.',
    };
  }
  for (const m of FAULT_REASON_MAPPINGS) {
    const hit = m.how === 'prefix' ? r.startsWith(m.needle) : r.includes(m.needle);
    if (hit) return m.wording;
  }
  // Unknown reason: NEVER invent an interpretation - show the raw technical
  // reason (the details drawer shows it verbatim anyway) with a clear next step.
  return {
    headline: 'Robot Faulted',
    description: `The robot stopped for safety. Technical reason: "${r}"`,
    nextAction: 'Place the car again (tap its square), then pick a mission.',
  };
}

export function describeScanIncompleteReason(reason?: string | null): string {
  const r = (reason || '').toLowerCase();
  if (/markov|position uncertain|disconnected|demotion|uncertain position/.test(r)) {
    return 'The robot could not confirm which cell it is in, so it parked safely.';
  }
  if (/turn failed/.test(r)) return 'The scan could not complete a turn even after gyro-based recovery attempts.';
  if (/front blanking|no fresh|no cell_obs|sensor/.test(r)) return 'The scan stopped because fresh sonar data did not arrive.';
  if (/blocked/.test(r)) return 'The scan found an unexpected obstacle on an edge it had believed was open.';
  return 'Some maze edges are still unconfirmed, so the saved map is incomplete.';
}

// "No maze around the car" (2026-12-08, real car in an open room): when a scan stops or faults
// because the robot cannot place itself, and no sonar sees anything within two maze cells, say
// plainly that there is no maze instead of the technical localisation reason. Text only: it never
// blocks driving. Every sensor must have measured something (> 0 = echo, 0/absent = no echo).
export const NO_MAZE_RANGE_MM = 730; // 2 x 365 mm cell pitch (hardware/MAZE.md)
export interface SonarSnapshot { front?: number | null; left?: number | null; right?: number | null }
export function noMazeAroundCar(s?: SonarSnapshot | null): boolean {
  if (!s) return false;
  const vals = [s.front, s.left, s.right];
  if (vals.some((v) => v === undefined)) return false;
  return vals.every((v) => v === null || v === 0 || (typeof v === 'number' && v > NO_MAZE_RANGE_MM));
}

export function getFriendlyStatus(input: StatusInput): FriendlyStatus {
  const {
    robotState,
    mode,
    stage,
    faultReason = '',
    faultMask = 0,
    valid = true,
    keysActive = false,
    manualBlocked = '',
    selectedCell = null,
    hasPlacedRobot = false,
    scan = null,
    sonarMm = null,
    postLinkDisarm = false,
  } = input;

  const stateUpper = (robotState || 'DISARMED').toUpperCase();
  const stageUpper = (stage || 'IDLE').toUpperCase();
  const modeUpper = (mode || 'MANUAL').toUpperCase();

  // 0. Auto-resume after a link drop (owner decision 2026-12-09): the brain re-arms and continues by itself.
  //    E-STOP always wins over it. Mirrors apps/web/src/statusMapping.ts.
  if (stageUpper === 'RECONNECTING' && stateUpper !== 'FAULT_ESTOP') {
    return {
      severity: 'warning',
      headline: 'Reconnecting...',
      description: 'The link dropped during the mission. The car remembers where it is and continues by itself.',
      nextAction: 'Wait a moment. Press E-STOP to cancel.',
      requiresRecover: false,
      isEstopLatched: false,
    };
  }

  if (stateUpper === 'FAULT_LINK') {
    return {
      severity: 'danger',
      headline: 'Connection lost',
      description: 'The car lost the laptop link and stopped. It remembers where it is.',
      nextAction: 'It continues by itself when the link is back. Or tap a mission to continue now.',
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 1. Emergency Stop Latched (Highest Priority)
  if (stateUpper === 'FAULT_ESTOP' || (faultMask & 0x01) !== 0 && stateUpper !== 'ARMED') {
    return {
      severity: 'danger',
      headline: 'Emergency Stop Active',
      description: 'Emergency stop is on. The motors are off.',
      nextAction: 'Tap a mission to continue from here, or place the car again if you moved it.',
      requiresRecover: true,
      isEstopLatched: true,
    };
  }

  if (stateUpper === 'FAULT_SENSOR') {
    return {
      severity: 'danger',
      headline: 'Sensor or battery safety fault',
      description: 'The firmware stopped the motors because a sensor failed or battery voltage reached the safety cut-off.',
      nextAction: 'Check the sonar readings and the battery, then pick a mission again.',
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 1b. Scan stopped / faulted for lack of position AND nothing within two cells: no maze here.
  if ((stageUpper === 'SCAN_INCOMPLETE' || stageUpper === 'FAULT') && !/link/i.test(faultReason)
      && noMazeAroundCar(sonarMm)) {
    return {
      severity: 'warning',
      headline: 'No maze detected',
      description: 'No maze walls detected around the car: no sensor sees a wall within 73 cm. The car stopped safely.',
      nextAction: 'Put the car inside the maze and tap its square.',
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 2. Hardware / Autonomy Faults - one plain sentence per distinct fault_reason
  // (see describeFaultReason); unknown reasons surface the raw technical text
  // instead of a generic guess.
  if (stateUpper === 'FAULT' || stageUpper === 'FAULT' || faultReason.trim().length > 0) {
    const w = describeFaultReason(faultReason);
    return {
      severity: 'danger',
      headline: w.headline,
      description: w.description,
      nextAction: w.nextAction,
      requiresRecover: true,
      isEstopLatched: false,
    };
  }
  if (!valid) {
    return {
      severity: 'danger',
      headline: 'Sensor Alert',
      description: 'Stopped: Ultrasonic sensor timeout or bad readings.',
      nextAction: 'Check the front and side sensor clearance, then pick a mission again.',
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 3. Disarmed States
  if (stateUpper === 'DISARMED') {
    if (postLinkDisarm) {
      return {
        severity: 'warning',
        headline: 'Keep the car still',
        description: 'The link fault is cleared. The gyro is recalibrating while the car is still.',
        nextAction: 'Do not touch the car for 2 seconds, then pick a mission.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (stageUpper === 'SCAN_COMPLETE') {
      const walls = scan?.wall_edges ?? 0;
      return {
        severity: 'success',
        headline: 'Scan complete',
        description: `Scan complete: 100% of reachable cells, ${walls} walls found.`,
        nextAction: 'Ready for next navigation run.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (stageUpper === 'SCAN_INCOMPLETE') {
      return {
        severity: 'warning',
        headline: 'Scan incomplete',
        description: describeScanIncompleteReason(scan?.reason),
        nextAction: 'Go to a cell or Escape now, or press Scan to start a fresh map.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (!hasPlacedRobot) {
      return {
        severity: 'info',
        headline: 'Place the car',
        description: 'Tap the square where the car stands. Tap it again to turn the arrow to where it faces.',
        nextAction: 'Tap its square, then SET CAR HERE.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    return {
      severity: 'info',
      headline: 'Ready',
      description: 'The car knows where it is and is connecting; it arms by itself.',
      nextAction: 'Pick a mission: Scan, Go to a cell or Escape.',
      requiresRecover: false,
      isEstopLatched: false,
    };
  }

  // 4. Armed States
  if (stateUpper === 'ARMED') {
    if (stageUpper === 'SCAN_COMPLETE') {
      const walls = scan?.wall_edges ?? 0;
      return {
        severity: 'success',
        headline: 'Scan complete',
        description: `Scan complete: 100% of reachable cells, ${walls} walls found.`,
        nextAction: 'Ready for A→B navigation or next run.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCAN_INCOMPLETE') {
      return {
        severity: 'warning',
        headline: 'Scan incomplete',
        description: describeScanIncompleteReason(scan?.reason),
        nextAction: 'Go to a cell or Escape now, or press Scan to start a fresh map.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCAN_STOPPING') {
      return {
        severity: 'warning',
        headline: 'Stopping...',
        description: 'Stopping scan and reconciling robot position...',
        nextAction: 'Stand by while scan halts safely.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCANNING') {
      const cov = scan?.coverage_pct;
      const front = scan?.frontier_count;
      return {
        severity: 'warning',
        headline: 'Scanning Maze...',
        description:
          cov !== undefined && front !== undefined
            ? `Mapping walls and exploring frontiers (${cov}% coverage, ${front} frontiers)...`
            : 'Robot is mapping walls and exploring frontiers...',
        nextAction: 'Use Stop scanning to pause at any time.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCAN_PAUSED') {
      return {
        severity: 'info',
        headline: 'Scan Paused',
        description: 'Map and scan progress retained. Motors armed.',
        nextAction: 'Click Resume scan or choose another mode.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'ESCAPED') {
      return {
        severity: 'success',
        headline: 'Escaped!',
        description: 'The robot found the perimeter exit and escaped the maze!',
        nextAction: 'Mission complete. Choose another mission.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'ARRIVED') {
      return {
        severity: 'success',
        headline: 'Arrived!',
        description: 'The robot successfully reached destination cell B!',
        nextAction: 'Pick a new target cell or choose another mode.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'CONFIRMING_EXIT') {
      return {
        severity: 'warning',
        headline: 'Checking Exit...',
        description: 'Exit opening detected! Checking side sonar before exiting...',
        nextAction: 'Stand by while the robot confirms the boundary opening.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'EXPLORING') {
      return {
        severity: 'warning',
        headline: 'Exploring Maze...',
        description: 'Robot is mapping walls and searching the maze...',
        nextAction: 'Stand by. Use E-STOP at any time to pause.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'TRACKING_PATH' || stageUpper === 'NAVIGATING') {
      return {
        severity: 'info',
        headline: 'Driving to Target...',
        description: 'Driving to your target...',
        nextAction: 'Following shortest computed path to destination cell.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SPEED_RUN') {
      return {
        severity: 'info',
        headline: 'Speed Run Active',
        description: 'Executing fastest path through the solved maze...',
        nextAction: 'Stand by while speed run executes.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SOLVED' || stageUpper === 'COMPLETED') {
      return {
        severity: 'success',
        headline: 'Maze Solved!',
        description: 'Maze exploration is fully complete!',
        nextAction: 'Ready for next navigation run.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (modeUpper === 'MANUAL' && keysActive && manualBlocked) {
      return {
        severity: 'warning',
        headline: 'Forward Blocked',
        description:
          manualBlocked === 'obstacle'
            ? 'The safety gate is holding the motors at 0: obstacle too close ahead.'
            : 'The robot refused the drive command: motors at 0.',
        nextAction: 'Reverse and turns still work. Move away, then drive again.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (modeUpper === 'MANUAL' && keysActive) {
      return {
        severity: 'success',
        headline: 'Driving Manually',
        description: 'Keyboard arrow keys / D-pad driving active.',
        nextAction: 'Release keys or D-pad button to stop.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    // Armed and idle
    if (selectedCell) {
      return {
        severity: 'success',
        headline: 'Ready — Target Selected',
        description: `Target cell set to (${selectedCell.row}, ${selectedCell.col}).`,
        nextAction: 'Click Go to cell or choose Escape the maze.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    return {
      severity: 'success',
      headline: 'Ready — Choose a Mode',
      description: 'Motors armed and ready.',
      nextAction: 'Select Escape the maze, Drive with arrow keys, or click the map.',
      requiresRecover: false,
      isEstopLatched: false,
    };
  }

  // Fallback
  return {
    severity: 'info',
    headline: 'Standby',
    description: 'System initializing...',
    nextAction: 'Stand by for telemetry connection.',
    requiresRecover: false,
    isEstopLatched: false,
  };
}
