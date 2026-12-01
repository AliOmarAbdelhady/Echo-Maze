import { hapticsEvents } from '../../src/logic/hapticsEvents';

describe('hapticsEvents', () => {
  it('emits scan start and each coverage milestone once', () => {
    let prev = { mode: 'MANUAL', stage: 'IDLE', scan: null as null | { coverage_pct: number } };
    let next = { ...prev, mode: 'SCAN' };
    expect(hapticsEvents(prev, next)).toEqual(['info']); prev = next;
    for (const coverage_pct of [25, 50, 75]) {
      next = { ...prev, scan: { coverage_pct } };
      expect(hapticsEvents(prev, next)).toEqual(['info']);
      expect(hapticsEvents(next, next)).toEqual([]); prev = next;
    }
  });
  it('emits exit and fault transitions once and stays quiet for identical statuses', () => {
    expect(hapticsEvents({ mode: 'ESCAPE', stage: 'ESCAPING' }, { mode: 'ESCAPE', stage: 'ESCAPED' })).toEqual(['info']);
    const fault = { mode: 'MANUAL', stage: 'FAULT', faultReason: 'motor fault' };
    expect(hapticsEvents({ mode: 'MANUAL', stage: 'IDLE' }, fault)).toEqual(['fault']);
    expect(hapticsEvents(fault, fault)).toEqual([]);
  });
});
