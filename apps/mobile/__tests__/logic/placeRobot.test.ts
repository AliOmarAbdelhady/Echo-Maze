import {
  validatePlacement,
  executePlaceRobot,
  HEADING_LABELS,
  HEADING_CARDINALS,
} from '../../src/logic/placeRobot';

describe('placeRobot', () => {
  describe('validatePlacement', () => {
    it('validates correct coordinates within bounds', () => {
      const res = validatePlacement(0, 0, 0, 8, 8);
      expect(res.valid).toBe(true);
      expect(res.error).toBeUndefined();
    });

    it('rejects out of bounds rows or cols', () => {
      expect(validatePlacement(8, 0, 0, 8, 8).valid).toBe(false);
      expect(validatePlacement(-1, 0, 0, 8, 8).valid).toBe(false);
      expect(validatePlacement(0, 8, 0, 8, 8).valid).toBe(false);
      expect(validatePlacement(0, -1, 0, 8, 8).valid).toBe(false);
    });

    it('rejects non-integer values', () => {
      expect(validatePlacement(1.5, 0, 0, 8, 8).valid).toBe(false);
      expect(validatePlacement(0, 2.7, 0, 8, 8).valid).toBe(false);
    });

    it('rejects invalid headings', () => {
      expect(validatePlacement(0, 0, -1, 8, 8).valid).toBe(false);
      expect(validatePlacement(0, 0, 4, 8, 8).valid).toBe(false);
    });
  });

  describe('executePlaceRobot', () => {
    it('dispatches to /api/brain/realign and formats message', async () => {
      const mockFetch = (jest.fn() as any).mockResolvedValue({
        ok: true,
        status: 200,
        json: async () => ({ status: 'OK', message: 'placed at (3, 4)' }),
      } as Response);

      const res = await executePlaceRobot('http://localhost:8080', 3, 4, 1, mockFetch);
      expect(res.status).toBe('OK');
      expect(res.message).toBe('placed at (3, 4)');
      expect(mockFetch).toHaveBeenCalledWith(
        'http://localhost:8080/api/brain/realign',
        expect.objectContaining({
          method: 'POST',
          body: JSON.stringify({ start_row: 3, start_col: 4, start_heading: 1 }),
        }),
      );
    });

    it('has proper heading labels and cardinals', () => {
      expect(HEADING_LABELS).toEqual(['North', 'East', 'South', 'West']);
      expect(HEADING_CARDINALS).toEqual(['N', 'E', 'S', 'W']);
    });
  });
});
