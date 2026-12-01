import { api } from './api';

export const HEADING_LABELS = ['North', 'East', 'South', 'West'] as const;
export const HEADING_CARDINALS = ['N', 'E', 'S', 'W'] as const;

export interface PlacementValidationResult {
  valid: boolean;
  error?: string;
}

export function validatePlacement(
  row: number,
  col: number,
  heading: number,
  maxRows: number,
  maxCols: number,
): PlacementValidationResult {
  if (isNaN(row) || !Number.isInteger(row) || row < 0 || row >= maxRows) {
    return {
      valid: false,
      error: `Row must be an integer between 0 and ${Math.max(0, maxRows - 1)}`,
    };
  }
  if (isNaN(col) || !Number.isInteger(col) || col < 0 || col >= maxCols) {
    return {
      valid: false,
      error: `Column must be an integer between 0 and ${Math.max(0, maxCols - 1)}`,
    };
  }
  if (isNaN(heading) || heading < 0 || heading > 3) {
    return {
      valid: false,
      error: 'Heading must be 0 (North), 1 (East), 2 (South), or 3 (West)',
    };
  }
  return { valid: true };
}

export async function executePlaceRobot(
  gatewayBase: string,
  row: number,
  col: number,
  heading: number,
  fetchFn: typeof fetch = fetch,
): Promise<{ status: string; message: string }> {
  const res = await api.postRealign(
    gatewayBase,
    { start_row: row, start_col: col, start_heading: heading },
    fetchFn,
  );
  return {
    status: res.status || 'OK',
    message: res.message || `Robot placed at (${row}, ${col}) facing ${HEADING_CARDINALS[heading] ?? heading}`,
  };
}
