import { HornHold, HORN_REPEAT_MS } from '../../src/logic/horn';
import { api } from '../../src/logic/api';

describe('horn hold-to-sound', () => {
  beforeEach(() => jest.useFakeTimers());
  afterEach(() => jest.useRealTimers());

  it('sends on at press, repeats while held, sends off once at release', () => {
    const sent: boolean[] = [];
    const horn = new HornHold({ send: (on) => sent.push(on) });
    horn.press();
    expect(sent).toEqual([true]);
    jest.advanceTimersByTime(HORN_REPEAT_MS * 3);
    expect(sent).toEqual([true, true, true, true]);
    horn.release();
    expect(sent).toEqual([true, true, true, true, false]);
    jest.advanceTimersByTime(HORN_REPEAT_MS * 3);
    expect(sent).toHaveLength(5);
    expect(horn.held).toBe(false);
  });

  it('ignores a second press and a release without a press', () => {
    const sent: boolean[] = [];
    const horn = new HornHold({ send: (on) => sent.push(on) });
    horn.release();
    horn.press();
    horn.press();
    horn.release();
    expect(sent).toEqual([true, false]);
  });

  it('repeats well inside the 400 ms lease on the car', () => {
    expect(HORN_REPEAT_MS * 2).toBeLessThan(400);
  });

  it('postHorn sends POST /api/horn with {on}', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: true,
      status: 200,
      json: async () => ({ status: 'OK', horn: true }),
    } as Response);
    const res = await api.postHorn('http://h:8080', true, mockFetch);
    expect(res.horn).toBe(true);
    expect(mockFetch).toHaveBeenCalledWith('http://h:8080/api/horn', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ on: true }),
    });
  });

  it('postHorn surfaces the gateway refusal detail', async () => {
    const mockFetch = (jest.fn() as any).mockResolvedValue({
      ok: false,
      status: 409,
      json: async () => ({ detail: 'horn unavailable: firmware has no buzzer' }),
    } as Response);
    await expect(api.postHorn('http://h:8080', true, mockFetch)).rejects.toMatchObject({
      status: 409,
      detail: 'horn unavailable: firmware has no buzzer',
    });
  });
});
