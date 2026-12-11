import { tEn, type Translator } from './i18n/index.ts';
import type { MessageKey } from './i18n/en';
import type { TelemetryFreshness } from './telemetryFormat';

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

/** Honesty (rework 3 item 1): the scan chip numbers come ONLY from a real
 *  scan payload. `null` means "no data yet" and the UI must render an
 *  explicit unknown label — never a fabricated 0%/0 that reads as a real
 *  reading while the bridge is offline. */
export function scanChipParts(scan?: ScanProgress | null): {
  coverage: number | null;
  frontiers: number | null;
  walls: number | null;
} {
  return {
    coverage: typeof scan?.coverage_pct === 'number' ? scan.coverage_pct : null,
    frontiers: typeof scan?.frontier_count === 'number' ? scan.frontier_count : null,
    walls: typeof scan?.wall_edges === 'number' ? scan.wall_edges : null,
  };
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
  /** Link honesty (BLOCKER fix): 'none' = no telemetry frame ever received,
   *  'stale' = link down (or silent) with last-known readings on screen.
   *  When omitted the telemetry is treated as live (legacy callers/tests). */
  telemetryFreshness?: TelemetryFreshness;
  /** Age of the last telemetry frame in seconds (used by the stale banner). */
  telemetryAgeSeconds?: number;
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
// Wordings live in the i18n tables (status.fault.*); English is the source of
// truth and the default so tests and Playwright suites keep their strings.
// ---------------------------------------------------------------------------
interface FaultKeys {
  headline: MessageKey;
  description: MessageKey;
  nextAction: MessageKey;
}

const FAULT_REASON_MAPPINGS: Array<{ how: 'prefix' | 'contains'; needle: string; keys: FaultKeys }> = [
  {
    how: 'prefix', needle: 'E-STOP latched',
    keys: {
      headline: 'status.fault.estopLatch.headline',
      description: 'status.fault.estopLatch.description',
      nextAction: 'status.fault.estopLatch.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'no exit found',
    keys: {
      headline: 'status.fault.noExitFound.headline',
      description: 'status.fault.noExitFound.description',
      nextAction: 'status.fault.noExitFound.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'goal unreachable',
    keys: {
      headline: 'status.fault.goalUnreachable.headline',
      description: 'status.fault.goalUnreachable.description',
      nextAction: 'status.fault.goalUnreachable.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'link lost',
    keys: {
      headline: 'status.fault.linkLost.headline',
      description: 'status.fault.linkLost.description',
      nextAction: 'status.fault.linkLost.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'escape not confirmed',
    keys: {
      headline: 'status.fault.exitNotConfirmed.headline',
      description: 'status.fault.exitNotConfirmed.description',
      nextAction: 'status.fault.exitNotConfirmed.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'arrival not confirmed',
    keys: {
      headline: 'status.fault.arrivalNotConfirmed.headline',
      description: 'status.fault.arrivalNotConfirmed.description',
      nextAction: 'status.fault.arrivalNotConfirmed.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'pose lost',
    keys: {
      headline: 'status.fault.poseLost.headline',
      description: 'status.fault.poseLost.description',
      nextAction: 'status.fault.poseLost.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'position uncertain',
    keys: {
      headline: 'status.fault.positionUncertain.headline',
      description: 'status.fault.positionUncertain.description',
      nextAction: 'status.fault.positionUncertain.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'brain first observed the robot already ARMED',
    keys: {
      headline: 'status.fault.positionReferenceInvalid.headline',
      description: 'status.fault.positionReferenceInvalid.description',
      nextAction: 'status.fault.positionReferenceInvalid.nextAction',
    },
  },
  {
    how: 'prefix', needle: "the car's facing is unknown",
    keys: {
      headline: 'status.fault.positionReferenceInvalid.headline',
      description: 'status.fault.positionReferenceInvalid.description',
      nextAction: 'status.fault.positionReferenceInvalid.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'heading frame reset',
    keys: {
      headline: 'status.fault.positionReferenceReset.headline',
      description: 'status.fault.positionReferenceReset.description',
      nextAction: 'status.fault.positionReferenceReset.nextAction',
    },
  },
  {
    how: 'prefix', needle: "the car restarted",
    keys: {
      headline: 'status.fault.positionReferenceReset.headline',
      description: 'status.fault.positionReferenceReset.description',
      nextAction: 'status.fault.positionReferenceReset.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'waiting for DISARMED state before first ARM',
    keys: {
      headline: 'status.fault.waitingFirstArm.headline',
      description: 'status.fault.waitingFirstArm.description',
      nextAction: 'status.fault.waitingFirstArm.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'no CELL_OBS after primitive',
    keys: {
      headline: 'status.fault.sensorsNoObservation.headline',
      description: 'status.fault.sensorsNoObservation.description',
      nextAction: 'status.fault.sensorsNoObservation.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'no fresh CELL_OBS',
    keys: {
      headline: 'status.fault.sensorsNoFreshObservation.headline',
      description: 'status.fault.sensorsNoFreshObservation.description',
      nextAction: 'status.fault.sensorsNoFreshObservation.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'no fresh observation after failed primitive',
    keys: {
      headline: 'status.fault.sensorsAfterFailedMove.headline',
      description: 'status.fault.sensorsAfterFailedMove.description',
      nextAction: 'status.fault.sensorsAfterFailedMove.nextAction',
    },
  },
  {
    how: 'prefix', needle: 'FWD_CELL blocked repeatedly',
    keys: {
      headline: 'status.fault.pathBlocked.headline',
      description: 'status.fault.pathBlocked.description',
      nextAction: 'status.fault.pathBlocked.nextAction',
    },
  },
  {
    how: 'contains', needle: 'failed ',
    keys: {
      headline: 'status.fault.moveFailedTwice.headline',
      description: 'status.fault.moveFailedTwice.description',
      nextAction: 'status.fault.moveFailedTwice.nextAction',
    },
  },
  {
    how: 'contains', needle: 'slip',
    keys: {
      headline: 'status.fault.tractionLost.headline',
      description: 'status.fault.tractionLost.description',
      nextAction: 'status.fault.tractionLost.nextAction',
    },
  },
  {
    how: 'contains', needle: 'sonar',
    keys: {
      headline: 'status.fault.sensorAlert.headline',
      description: 'status.fault.sensorAlert.description',
      nextAction: 'status.fault.sensorAlert.nextAction',
    },
  },
];

export function describeFaultReason(reason: string, t: Translator = tEn): FaultWording {
  const r = (reason || '').trim();
  if (r.length === 0) {
    return {
      headline: t('status.robotStopped.headline'),
      description: t('status.robotStopped.description'),
      nextAction: t('status.robotStopped.nextAction'),
    };
  }
  for (const m of FAULT_REASON_MAPPINGS) {
    const hit = m.how === 'prefix' ? r.startsWith(m.needle) : r.includes(m.needle);
    if (hit) {
      return {
        headline: t(m.keys.headline),
        description: t(m.keys.description),
        nextAction: t(m.keys.nextAction),
      };
    }
  }
  // Unknown reason: NEVER invent an interpretation - show the raw technical
  // reason (the details drawer shows it verbatim anyway) with a clear next step.
  return {
    headline: t('status.robotFaulted.headline'),
    description: t('status.robotFaulted.description', { reason: r }),
    nextAction: t('status.robotFaulted.nextAction'),
  };
}

export function describeScanIncompleteReason(reason: string | null | undefined, t: Translator = tEn): string {
  const r = (reason || '').toLowerCase();
  if (/markov|position uncertain|disconnected|demotion|uncertain position/.test(r)) return t('status.scanIncomplete.positionReason');
  if (/turn failed/.test(r)) return t('status.scanIncomplete.turnReason');
  if (/front blanking|no fresh|no cell_obs|sensor/.test(r)) return t('status.scanIncomplete.sensorReason');
  if (/blocked/.test(r)) return t('status.scanIncomplete.blockedReason');
  return t('status.scanIncomplete.defaultReason');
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

export function getFriendlyStatus(input: StatusInput, t: Translator = tEn): FriendlyStatus {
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
    telemetryFreshness = 'live',
    telemetryAgeSeconds = 0,
  } = input;

  const stateUpper = (robotState || 'DISARMED').toUpperCase();
  const stageUpper = (stage || 'IDLE').toUpperCase();
  const modeUpper = (mode || 'MANUAL').toUpperCase();

  // 0. Auto-resume after a link drop (owner decision 2026-12-09): the brain re-arms and continues by itself.
  //    E-STOP always wins over it.
  if (stageUpper === 'RECONNECTING' && stateUpper !== 'FAULT_ESTOP') {
    return {
      severity: 'warning',
      headline: t('status.reconnecting.headline'),
      description: t('status.reconnecting.description'),
      nextAction: t('status.reconnecting.nextAction'),
      requiresRecover: false,
      isEstopLatched: false,
    };
  }

  if (stateUpper === 'FAULT_LINK') {
    return {
      severity: 'danger',
      headline: t('status.linkFaultLatched.headline'),
      description: t('status.linkFaultLatched.description'),
      nextAction: t('status.linkFaultLatched.nextAction'),
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 1. Emergency Stop Latched (Highest Priority)
  if (stateUpper === 'FAULT_ESTOP' || (faultMask & 0x01) !== 0 && stateUpper !== 'ARMED') {
    return {
      severity: 'danger',
      headline: t('status.estopLatched.headline'),
      description: t('status.estopLatched.description'),
      nextAction: t('status.estopLatched.nextAction'),
      requiresRecover: true,
      isEstopLatched: true,
    };
  }

  if (stateUpper === 'FAULT_SENSOR') {
    return {
      severity: 'danger',
      headline: t('status.sensorStateFault.headline'),
      description: t('status.sensorStateFault.description'),
      nextAction: t('status.sensorStateFault.nextAction'),
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 1b. Scan stopped / faulted for lack of position AND nothing within two cells: no maze here.
  if ((stageUpper === 'SCAN_INCOMPLETE' || stageUpper === 'FAULT') && !/link/i.test(faultReason)
      && telemetryFreshness === 'live' && noMazeAroundCar(sonarMm)) {
    return {
      severity: 'warning',
      headline: t('status.noMaze.headline'),
      description: t('status.noMaze.description'),
      nextAction: t('status.noMaze.nextAction'),
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 2. Hardware / Autonomy Faults - one plain sentence per distinct fault_reason
  // (see describeFaultReason); unknown reasons surface the raw technical text
  // instead of a generic guess.
  if (stateUpper === 'FAULT' || stageUpper === 'FAULT' || faultReason.trim().length > 0) {
    const w = describeFaultReason(faultReason, t);
    return {
      severity: 'danger',
      headline: w.headline,
      description: w.description,
      nextAction: w.nextAction,
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 2b. Telemetry honesty (BLOCKER fix): with no frame ever received the
  // robot's real state is UNKNOWN - never claim "place robot" or similar on
  // made-up defaults. With a dead link, say the readings on screen are old.
  if (telemetryFreshness === 'none') {
    return {
      severity: 'warning',
      headline: t('status.noTelemetry.headline'),
      description: t('status.noTelemetry.description'),
      nextAction: t('status.noTelemetry.nextAction'),
      requiresRecover: false,
      isEstopLatched: false,
    };
  }
  if (telemetryFreshness === 'stale') {
    return {
      severity: 'warning',
      headline: t('status.telemetryStale.headline'),
      description: t('status.telemetryStale.description', { age: `${Math.max(1, Math.round(telemetryAgeSeconds))} s` }),
      nextAction: t('status.telemetryStale.nextAction'),
      requiresRecover: false,
      isEstopLatched: false,
    };
  }

  if (!valid) {
    return {
      severity: 'danger',
      headline: t('status.sensorAlert.headline'),
      description: t('status.sensorAlert.description'),
      nextAction: t('status.sensorAlert.nextAction'),
      requiresRecover: true,
      isEstopLatched: false,
    };
  }

  // 3. Disarmed States
  if (stateUpper === 'DISARMED') {
    if (postLinkDisarm) {
      return {
        severity: 'warning',
        headline: t('status.keepStill.headline'),
        description: t('status.keepStill.description'),
        nextAction: t('status.keepStill.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (stageUpper === 'SCAN_COMPLETE') {
      const walls = scan?.wall_edges ?? 0;
      return {
        severity: 'success',
        headline: t('status.scanComplete.headline'),
        description: t('status.scanComplete.description', { walls }),
        nextAction: t('status.scanComplete.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (stageUpper === 'SCAN_INCOMPLETE') {
      return {
        severity: 'warning',
        headline: t('status.scanIncomplete.headline'),
        description: describeScanIncompleteReason(scan?.reason, t),
        nextAction: t('status.scanIncomplete.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    if (!hasPlacedRobot) {
      return {
        severity: 'info',
        headline: t('status.placeRobot.headline'),
        description: t('status.placeRobot.description'),
        nextAction: t('status.placeRobot.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }
    return {
      severity: 'info',
      headline: t('status.armMotors.headline'),
      description: t('status.armMotors.description'),
      nextAction: t('status.armMotors.nextAction'),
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
        headline: t('status.scanComplete.headline'),
        description: t('status.scanComplete.description', { walls }),
        nextAction: t('status.scanComplete.nextActionArmed'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCAN_INCOMPLETE') {
      return {
        severity: 'warning',
        headline: t('status.scanIncomplete.headline'),
        description: describeScanIncompleteReason(scan?.reason, t),
        nextAction: t('status.scanIncomplete.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCAN_STOPPING') {
      return {
        severity: 'warning',
        headline: t('status.stopping.headline'),
        description: t('status.stopping.description'),
        nextAction: t('status.stopping.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCANNING') {
      const cov = scan?.coverage_pct;
      const front = scan?.frontier_count;
      return {
        severity: 'warning',
        headline: t('status.scanning.headline'),
        description:
          cov !== undefined && front !== undefined
            ? t('status.scanning.descriptionWithCounts', { coverage: cov, frontiers: front })
            : t('status.scanning.description'),
        nextAction: t('status.scanning.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SCAN_PAUSED') {
      return {
        severity: 'info',
        headline: t('status.scanPaused.headline'),
        description: t('status.scanPaused.description'),
        nextAction: t('status.scanPaused.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'ESCAPED') {
      return {
        severity: 'success',
        headline: t('status.escaped.headline'),
        description: t('status.escaped.description'),
        nextAction: t('status.escaped.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'ARRIVED') {
      return {
        severity: 'success',
        headline: t('status.arrived.headline'),
        description: t('status.arrived.description'),
        nextAction: t('status.arrived.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'CONFIRMING_EXIT') {
      return {
        severity: 'warning',
        headline: t('status.confirmingExit.headline'),
        description: t('status.confirmingExit.description'),
        nextAction: t('status.confirmingExit.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'EXPLORING') {
      return {
        severity: 'warning',
        headline: t('status.exploring.headline'),
        description: t('status.exploring.description'),
        nextAction: t('status.exploring.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'TRACKING_PATH' || stageUpper === 'NAVIGATING') {
      return {
        severity: 'info',
        headline: t('status.drivingToTarget.headline'),
        description: t('status.drivingToTarget.description'),
        nextAction: t('status.drivingToTarget.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SPEED_RUN') {
      return {
        severity: 'info',
        headline: t('status.speedRun.headline'),
        description: t('status.speedRun.description'),
        nextAction: t('status.speedRun.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (stageUpper === 'SOLVED' || stageUpper === 'COMPLETED') {
      return {
        severity: 'success',
        headline: t('status.mazeSolved.headline'),
        description: t('status.mazeSolved.description'),
        nextAction: t('status.mazeSolved.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (modeUpper === 'MANUAL' && keysActive && manualBlocked) {
      return {
        severity: 'warning',
        headline: t('status.forwardBlocked.headline'),
        description:
          manualBlocked === 'obstacle'
            ? t('status.forwardBlocked.descriptionObstacle')
            : t('status.forwardBlocked.descriptionRefused'),
        nextAction: t('status.forwardBlocked.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    if (modeUpper === 'MANUAL' && keysActive) {
      return {
        severity: 'success',
        headline: t('status.drivingManually.headline'),
        description: t('status.drivingManually.description'),
        nextAction: t('status.drivingManually.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    // Armed and idle
    if (selectedCell) {
      return {
        severity: 'success',
        headline: t('status.targetSelected.headline'),
        description: t('status.targetSelected.description', { row: selectedCell.row, col: selectedCell.col }),
        nextAction: t('status.targetSelected.nextAction'),
        requiresRecover: false,
        isEstopLatched: false,
      };
    }

    return {
      severity: 'success',
      headline: t('status.readyChooseMode.headline'),
      description: t('status.readyChooseMode.description'),
      nextAction: t('status.readyChooseMode.nextAction'),
      requiresRecover: false,
      isEstopLatched: false,
    };
  }

  // Fallback
  return {
    severity: 'info',
    headline: t('status.standby.headline'),
    description: t('status.standby.description'),
    nextAction: t('status.standby.nextAction'),
    requiresRecover: false,
    isEstopLatched: false,
  };
}
