import React from 'react';
import { render, fireEvent, act } from '@testing-library/react-native';
import { HornButton } from '../../src/components/HornButton';
import { HORN_REPEAT_MS } from '../../src/logic/horn';

describe('HornButton', () => {
  beforeEach(() => jest.useFakeTimers());
  afterEach(() => jest.useRealTimers());

  it('honks while pressed and stops on release', () => {
    const onHorn = jest.fn();
    const screen = render(<HornButton onHorn={onHorn} />);
    const btn = screen.getByTestId('horn-button');
    fireEvent(btn, 'pressIn');
    expect(onHorn).toHaveBeenLastCalledWith(true);
    expect(screen.getByText('HONKING…')).toBeTruthy();
    act(() => { jest.advanceTimersByTime(HORN_REPEAT_MS * 2); });
    expect(onHorn).toHaveBeenCalledTimes(3);
    fireEvent(btn, 'pressOut');
    expect(onHorn).toHaveBeenLastCalledWith(false);
    expect(screen.getByText('HORN')).toBeTruthy();
    act(() => { jest.advanceTimersByTime(HORN_REPEAT_MS * 2); });
    expect(onHorn).toHaveBeenCalledTimes(4);
  });

  it('going offline while held stops the horn; disabled never honks', () => {
    const onHorn = jest.fn();
    const screen = render(<HornButton onHorn={onHorn} />);
    fireEvent(screen.getByTestId('horn-button'), 'pressIn');
    screen.rerender(<HornButton onHorn={onHorn} disabled />);
    expect(onHorn).toHaveBeenLastCalledWith(false);
    onHorn.mockClear();
    fireEvent(screen.getByTestId('horn-button'), 'pressIn');
    expect(onHorn).not.toHaveBeenCalled();
  });

  it('unmounting while held stops the horn', () => {
    const onHorn = jest.fn();
    const screen = render(<HornButton onHorn={onHorn} />);
    fireEvent(screen.getByTestId('horn-button'), 'pressIn');
    screen.unmount();
    expect(onHorn).toHaveBeenLastCalledWith(false);
  });
});
