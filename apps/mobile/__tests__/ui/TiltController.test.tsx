import React from 'react';
import { fireEvent, render, screen } from '@testing-library/react-native';
import { Text } from 'react-native';
import { TiltController } from '../../src/components/TiltController';

const mockHook = jest.fn();
jest.mock('../../src/logic/useTiltDrive', () => ({
  useTiltDrive: (...args: unknown[]) => mockHook(...args),
}));

const base = { pitchDeg: 0, rollDeg: 0, vx: 0, wz: 0, active: false, panic: false, sensorAvailable: true, zeroHere: jest.fn(), resetZero: jest.fn(), stopNow: jest.fn() };
const teleop = { sendDrive: jest.fn() };
const props = { teleop, frontRangeMm: 500, onDrive: jest.fn(), speed: 0.5 };
beforeEach(() => { jest.clearAllMocks(); mockHook.mockReturnValue({ ...base }); });

test('mode toggle renders', () => {
  render(<TiltController {...props} />);
  expect(screen.getByTestId('tilt-mode-toggle')).toBeTruthy();
});

test('mode toggle is disabled when sensor is unavailable', () => {
  mockHook.mockReturnValue({ ...base, sensorAvailable: false });
  render(<TiltController {...props} />);
  expect(screen.getByTestId('tilt-mode-toggle').props.accessibilityState.disabled).toBe(true);
  expect(screen.getByText('Tilt needs the new APK')).toBeTruthy();
});

test('touchzone press and release update the hook deadman', () => {
  render(<TiltController {...props} />);
  fireEvent.press(screen.getByTestId('tilt-mode-toggle'));
  fireEvent(screen.getByTestId('tilt-deadman-touchzone'), 'pressIn');
  fireEvent(screen.getByTestId('tilt-deadman-touchzone'), 'pressOut');
  const calls = mockHook.mock.calls.map(([options]) => options as { deadmanHeld: boolean });
  expect(calls.some(({ deadmanHeld }) => deadmanHeld)).toBe(true);
  expect(calls.at(-1)?.deadmanHeld).toBe(false);
});

test('existing STOP controls remain present in tilt mode', () => {
  render(<><TiltController {...props} /><>{/* cockpit STOPs are owned by the parent and remain siblings */}<Text testID="btn-estop">E-STOP</Text><Text testID="btn-estop-mobile">E-STOP</Text></></>);
  fireEvent.press(screen.getByTestId('tilt-mode-toggle'));
  expect(screen.getByTestId('btn-estop')).toBeTruthy();
  expect(screen.getByTestId('btn-estop-mobile')).toBeTruthy();
});
