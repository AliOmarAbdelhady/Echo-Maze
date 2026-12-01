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
      nextAction: 'Press Recover to clear the latch, reposition the robot, and re-arm.',
    },
  },
  {
    how: 'prefix', needle: 'no exit found',
    wording: {
      headline: 'No Exit Found',
      description: 'The robot checked the maze border it could reach and every edge there has a wall, so no way out was found.',
      nextAction: 'Press Recover to reposition the robot, or restart with a maze that has an exit.',
    },
  },
  {
    how: 'prefix', needle: 'goal unreachable',
    wording: {
      headline: 'Target Unreachable',
      description: 'The walls the robot has confirmed block every path to the chosen target cell.',
      nextAction: 'Pick a different target cell on the map, or press Recover.',
    },
  },
  {
    how: 'prefix', needle: 'link lost',
    wording: {
      headline: 'Connection Lost',
      description: 'The robot stopped hearing from the controller and cut the motors for safety.',
      nextAction: 'Check that the stack is running, then press Recover and re-arm.',
    },
  },
  {
    how: 'prefix', needle: 'escape not confirmed',
    wording: {
      headline: 'Exit Not Confirmed',
      description: 'A gap was found, but the side sensors did not confirm open space outside the maze, so the robot did not drive out.',
      nextAction: 'Press Recover to reposition the robot and try Escape again.',
    },
  },
  {
    how: 'prefix', needle: 'arrival not confirmed',
    wording: {
      headline: 'Arrival Not Confirmed',
      description: 'At the goal cell, the walls the robot sees do not match its map, so arrival could not be confirmed.',
      nextAction: 'Press Recover to reposition, then pick the target again.',
    },
  },
  {
    how: 'prefix', needle: 'pose lost',
    wording: {
      headline: 'Position Lost',
      description: 'The robot\u2019s sensor readings no longer match any cell it knows, so it stopped instead of guessing.',
      nextAction: 'Press Recover to say where the robot is, then re-arm.',
    },
  },
  {
    how: 'prefix', needle: 'position uncertain',
    wording: {
      headline: 'Position Uncertain',
      description: 'The distance measurements do not agree with the robot\u2019s map, so it stopped rather than guess its cell.',
      nextAction: 'Press Recover to reposition the robot, then re-arm.',
    },
  },
  {
    how: 'prefix', needle: 'brain first observed the robot already ARMED',
    wording: {
      headline: 'Position Reference Invalid',
      description: 'The robot was already armed when its brain started, so the map\u2019s heading reference is unknown.',
      nextAction: 'Press Recover (DISARM \u2192 place robot \u2192 ARM) to set the heading reference.',
    },
  },
  {
    how: 'prefix', needle: 'heading frame reset',
    wording: {
      headline: 'Position Reference Reset',
      description: 'A fresh DISARM\u2192ARM reset the heading reference, so the robot no longer knows which way it faces on the map.',
      nextAction: 'Press Recover to confirm where the robot is, then re-arm.',
    },
  },
  {
    how: 'prefix', needle: 'waiting for DISARMED state before first ARM',
    wording: {
      headline: 'Waiting for First Arm',
      description: 'The robot must be disarmed once so the first ARM can set the heading reference.',
      nextAction: 'Press DISARM, then place the robot, then ARM.',
    },
  },
  {
    how: 'prefix', needle: 'no CELL_OBS after primitive',
    wording: {
      headline: 'Sensors Not Responding',
      description: 'No fresh sonar observation arrived after the last move (sensor or link problem).',
      nextAction: 'Press Recover to reposition; if it repeats, restart the stack.',
    },
  },
  {
    how: 'prefix', needle: 'no fresh CELL_OBS',
    wording: {
      headline: 'Sensors Not Responding',
      description: 'No fresh sonar observation arrived to confirm the robot\u2019s position.',
      nextAction: 'Press Recover to reposition; if it repeats, restart the stack.',
    },
  },
  {
    how: 'prefix', needle: 'no fresh observation after failed primitive',
    wording: {
      headline: 'Sensors Not Responding',
      description: 'After a failed move, no fresh sonar observation arrived, so the robot stopped for safety.',
      nextAction: 'Press Recover to reposition the robot, then re-arm.',
    },
  },
  {
    how: 'prefix', needle: 'FWD_CELL blocked repeatedly',
    wording: {
      headline: 'Path Blocked',
      description: 'Something blocks the road ahead: forward moves were refused several times in a row.',
      nextAction: 'Press Recover to reposition, or drive away manually with the arrows.',
    },
  },
  {
    how: 'contains', needle: 'failed twice',
    wording: {
      headline: 'Move Failed Twice',
      description: 'A move or turn command failed twice in a row, so the robot stopped safely.',
      nextAction: 'Press Recover to reposition, then try again.',
    },
  },
  {
    how: 'contains', needle: 'slip',
    wording: {
      headline: 'Traction Lost',
      description: 'Wheel slip was detected on the surface.',
      nextAction: 'Check the wheels/surface, then press Recover to resume.',
    },
  },
  {
    how: 'contains', needle: 'sonar',
    wording: {
      headline: 'Sensor Alert',
      description: 'An ultrasonic sensor problem stopped the robot.',
      nextAction: 'Check the front/side sensor clearance, then press Recover.',
    },
  },
];

export function describeFaultReason(reason: string): FaultWording {
  const r = (reason || '').trim();
  if (r.length === 0) {
    return {
      headline: 'Robot Stopped',
      description: 'The robot stopped for safety.',
      nextAction: 'Press Recover to reposition and re-arm.',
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
    nextAction: 'Press Recover to reposition and re-arm.',
  };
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
  } = input;

  const stateUpper = (robotState || 'DISARMED').toUpperCase();
  const stageUpper = (stage || 'IDLE').toUpperCase();
  const modeUpper = (mode || 'MANUAL').toUpperCase();

  // 1. Emergency Stop Latched (Highest Priority)
  if (stateUpper === 'FAULT_ESTOP' || (faultMask & 0x01) !== 0 && stateUpper !== 'ARMED') {
    return {
      severity: 'danger',
      headline: 'Emergency Stop Active',
      description: 'Emergency stop is on. Press Recover to continue.',
      nextAction: 'Press Recover to clear the safety latch, reposition, and re-arm.',
      requiresRecover: true,
      isEstopLatched: true,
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
      nextAction: 'Check front/side sensor clearance and press Recover.',
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 3. Disarmed States
  if (stateUpper === 'DISARMED') {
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
        description: scan?.reason || 'Scan stopped before all frontiers were explored.',
        nextAction: 'Check robot pose or press Recover.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (!hasPlacedRobot) {
      return {
        severity: 'info',
        headline: 'Place Robot',
        description: 'Robot is stopped and disarmed. Place robot in the maze to begin.',
        nextAction: 'Confirm row, column and facing direction, then click Place Robot.',
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    return {
      severity: 'info',
      headline: 'Arm Motors',
      description: 'Robot is positioned. Motors are disarmed for safety.',
      nextAction: 'Click Arm Motors to enable vehicle motion.',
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
        description: scan?.reason || 'Scan stopped before all frontiers were explored.',
        nextAction: 'Check robot pose or press Recover.',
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
        nextAction: 'Mission complete. Disarm motors or choose another target.',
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
