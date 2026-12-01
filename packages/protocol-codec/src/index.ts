import {
  TelemetryData,
  DecodedFaults,
  FAULT_COMMAND_TIMEOUT,
  FAULT_SONAR_STALE,
  FAULT_OBSTACLE_INHIBIT,
  FAULT_CONTROLLER,
} from '@rc-car/shared-types';

export {
  FAULT_COMMAND_TIMEOUT,
  FAULT_SONAR_STALE,
  FAULT_OBSTACLE_INHIBIT,
  FAULT_CONTROLLER,
};

export function decodeFaultBits(fault: number): DecodedFaults {
  return {
    commandTimeout: (fault & FAULT_COMMAND_TIMEOUT) !== 0,
    sonarStale: (fault & FAULT_SONAR_STALE) !== 0,
    obstacleInhibit: (fault & FAULT_OBSTACLE_INHIBIT) !== 0,
    controllerFault: (fault & FAULT_CONTROLLER) !== 0,
    hasFault: fault !== 0,
    raw: fault,
  };
}

export function computeXorChecksum(payload: string): string {
  let xor = 0;
  for (let i = 0; i < payload.length; i++) {
    xor ^= payload.charCodeAt(i);
  }
  return xor.toString(16).toUpperCase().padStart(2, '0');
}

export function formatCommand(cmd: string): string {
  const chk = computeXorChecksum(cmd);
  return `${cmd}*${chk}\n`;
}

export function parseFrame(line: string): { valid: boolean; verb?: string; fields?: string[]; error?: string } {
  const trimmed = line.trim();
  const starIdx = trimmed.lastIndexOf('*');
  if (starIdx === -1) {
    return { valid: false, error: 'NO_CHECKSUM' };
  }
  const payload = trimmed.substring(0, starIdx);
  const receivedChk = trimmed.substring(starIdx + 1).toUpperCase();
  const expectedChk = computeXorChecksum(payload);
  if (receivedChk !== expectedChk) {
    return { valid: false, error: 'CHECKSUM_MISMATCH' };
  }
  const parts = payload.split(' ');
  return {
    valid: true,
    verb: parts[0],
    fields: parts.slice(1)
  };
}

export function parseTelemetry(fields: string[]): TelemetryData | null {
  // Expected fields for T: ms ack state ticksL ticksR rangeMm valid fault pwmL pwmR [leftRangeMm rightRangeMm batteryMv]
  if (fields.length < 10) return null;
  const data: TelemetryData = {
    ms: parseInt(fields[0], 10),
    ack: parseInt(fields[1], 10),
    state: fields[2] as any,
    ticksL: parseInt(fields[3], 10),
    ticksR: parseInt(fields[4], 10),
    rangeMm: parseInt(fields[5], 10),
    valid: fields[6] === '1',
    fault: parseInt(fields[7], 10),
    pwmL: parseInt(fields[8], 10),
    pwmR: parseInt(fields[9], 10),
  };
  if (fields.length > 10 && !isNaN(parseInt(fields[10], 10))) {
    data.leftRangeMm = parseInt(fields[10], 10);
  }
  if (fields.length > 11 && !isNaN(parseInt(fields[11], 10))) {
    data.rightRangeMm = parseInt(fields[11], 10);
  }
  if (fields.length > 12 && !isNaN(parseInt(fields[12], 10))) {
    data.batteryMv = parseInt(fields[12], 10);
  }
  return data;
}
