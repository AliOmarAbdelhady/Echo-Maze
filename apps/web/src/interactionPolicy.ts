export function isScanParkingStage(stage: string): boolean {
  return stage === 'SCANNING' || stage === 'SCAN_STOPPING';
}

export function isFriendlyScanParkingConflict(status: number, detail: string): boolean {
  return status === 409 && /scan stop in progress/i.test(detail);
}

export function modeRequestBusy(pendingMode: string | null): boolean {
  return Boolean(pendingMode);
}

export function needsDisarmBeforePlace(robotState: string): boolean {
  return robotState !== 'DISARMED';
}
