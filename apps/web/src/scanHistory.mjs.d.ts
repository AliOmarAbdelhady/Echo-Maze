export interface ScanSnapshot { map: unknown; pose: unknown; coverage: number }
export interface ScanHistory { reset(): void; push(map: unknown, pose: unknown, coverage: number): number; readonly entries: ScanSnapshot[] }
export function createScanHistory(limit?: number): ScanHistory;
