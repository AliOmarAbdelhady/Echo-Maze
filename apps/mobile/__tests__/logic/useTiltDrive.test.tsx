import React from 'react';
import { act, renderHook } from '@testing-library/react-native';
import { AppState } from 'react-native';
import { useTiltDrive, type TiltSensorSource } from '../../src/logic/useTiltDrive';

describe('useTiltDrive safety lifecycle',()=>{
  let sample:(value:{x:number;y:number;z:number})=>void;
  let teleop:{sendDrive:jest.Mock};
  let source:TiltSensorSource;
  beforeEach(()=>{
    // The RN jest preset leaves AppState.currentState unset; on a phone the app mounts 'active'. The hook (correctly) never
    // drives unless active, so without this every motion/stop assertion would be vacuous.
    Object.defineProperty(AppState,'currentState',{value:'active',configurable:true,writable:true});
    jest.useFakeTimers();jest.setSystemTime(1000);teleop={sendDrive:jest.fn()};source={available:true,subscribe:(cb)=>{sample=cb;return jest.fn()}};});
  afterEach(()=>jest.useRealTimers());
  const tilt=()=>act(()=>sample!({x:0,y:-0.7,z:0.7}));
  const tick=()=>act(()=>jest.advanceTimersByTime(100));

  test('deadman release sends one zero command',()=>{
    const hook=renderHook(({held}:{held:boolean})=>useTiltDrive({source,teleop,deadmanHeld:held}),{initialProps:{held:true}});
    tilt();tick();expect(teleop.sendDrive).toHaveBeenCalledWith(expect.any(Number),expect.any(Number));
    teleop.sendDrive.mockClear();hook.rerender({held:false});expect(teleop.sendDrive).toHaveBeenCalledTimes(1);expect(teleop.sendDrive).toHaveBeenCalledWith(0,0);
  });
  test('background sends stop',()=>{
    const listener=jest.fn();jest.spyOn(AppState,'addEventListener').mockImplementation((_event,cb:any)=>{listener.mockImplementation(cb);return {remove:jest.fn()} as any});
    renderHook(()=>useTiltDrive({source,teleop,deadmanHeld:true}));tilt();tick();teleop.sendDrive.mockClear();act(()=>listener('background'));
    expect(teleop.sendDrive).toHaveBeenCalledWith(0,0);
  });
  test('stale sensor sends stop and stops motion updates',()=>{
    renderHook(()=>useTiltDrive({source,teleop,deadmanHeld:true}));tilt();tick();expect(teleop.sendDrive.mock.calls.length).toBe(1);
    act(()=>jest.advanceTimersByTime(301));tick();expect(teleop.sendDrive).toHaveBeenLastCalledWith(0,0);
  });
  test('missing native sensor never sends motion',()=>{
    const absent:TiltSensorSource={available:false,subscribe:()=>()=>{}};
    const hook=renderHook(()=>useTiltDrive({source:absent,teleop,deadmanHeld:true}));act(()=>jest.advanceTimersByTime(1000));
    expect(hook.result.current.sensorAvailable).toBe(false);expect(teleop.sendDrive).not.toHaveBeenCalled();
  });
});
