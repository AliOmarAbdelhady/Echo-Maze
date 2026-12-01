import { anglesFromGravity, gravityFromExpoEvent, computeTiltDrive, DEFAULT_TILT_CONFIG, emaFilter, isPanicShake, panicLatchStep, slewLimit } from '../../src/logic/tiltDrive';
const tilted=(pitchDeg:number,rollDeg=0)=>({pitchDeg,rollDeg});
describe('tiltDrive pure mapping',()=>{
  test('flat is zero while held',()=>expect(computeTiltDrive(tilted(0),tilted(0),true)).toMatchObject({vx:0,wz:0,active:false}));
  test('released deadman is zero at full tilt',()=>expect(computeTiltDrive(tilted(35),tilted(0),false)).toMatchObject({vx:0,wz:0}));
  test('forward sign',()=>expect(computeTiltDrive(tilted(35),tilted(0),true).vx).toBeGreaterThan(0));
  test('reverse sign',()=>expect(computeTiltDrive(tilted(-35),tilted(0),true).vx).toBeLessThan(0));
  test('forward and left signs',()=>{const d=computeTiltDrive(tilted(20,-20),tilted(0),true);expect(d.vx).toBeGreaterThan(0);expect(d.wz).toBeGreaterThan(0)});
  test('forward and right signs',()=>{const d=computeTiltDrive(tilted(20,20),tilted(0),true);expect(d.vx).toBeGreaterThan(0);expect(d.wz).toBeLessThan(0)});
  test('dead zone edge is neutral',()=>expect(computeTiltDrive(tilted(8),tilted(0),true).vx).toBe(0));
  test('tilt clamps above 35 degrees',()=>expect(computeTiltDrive(tilted(90),tilted(0),true).vx).toBe(DEFAULT_TILT_CONFIG.vmax));
  test('reverse cap is slower than forward',()=>expect(Math.abs(computeTiltDrive(tilted(-35),tilted(0),true).vx)).toBe(DEFAULT_TILT_CONFIG.vrev));
  test('pure pivot is capped to half Wmax',()=>expect(Math.abs(computeTiltDrive(tilted(0,35),tilted(0),true).wz)).toBe(DEFAULT_TILT_CONFIG.wmax*.5));
  test('zero offset removes calibrated pitch',()=>expect(computeTiltDrive(tilted(25),tilted(25),true).vx).toBe(0));
  test('zero offset removes calibrated roll',()=>expect(computeTiltDrive(tilted(0,-25),tilted(0,-25),true).wz).toBe(0));
  test('slew limit bounds velocity and turn deltas',()=>expect(slewLimit({vx:0,wz:0,active:false},{vx:1,wz:2,active:true},100,1,4)).toEqual({vx:.1,wz:.4,active:true}));
  test('panic shake detects rapid acceleration delta',()=>expect(isPanicShake({x:0,y:0,z:0},{x:16,y:0,z:0})).toBe(true));
  test('panic latch holds until deadman release',()=>{const latched=panicLatchStep({latched:false,needsRelease:false},true,true);expect(latched).toEqual({latched:true,needsRelease:true});expect(panicLatchStep(latched,false,true)).toEqual(latched);expect(panicLatchStep(latched,false,false)).toEqual({latched:false,needsRelease:false})});
  test('NaN angle gives zero',()=>expect(computeTiltDrive(tilted(NaN),tilted(0),true)).toMatchObject({vx:0,wz:0}));
  test('missing angle gives zero',()=>expect(computeTiltDrive(null,tilted(0),true)).toMatchObject({vx:0,wz:0}));
  test('gravity portrait axes',()=>{const a=anglesFromGravity(0,-1,1);expect(a.pitchDeg).toBeGreaterThan(0);expect(anglesFromGravity(-1,0,1).rollDeg).toBeGreaterThan(0)});
  test('EMA defaults to first value then smooths',()=>expect(emaFilter(0,10)).toBe(2));
});

describe('gravityFromExpoEvent (expo-sensors 14, Android)', () => {
  const g = 9.80665;
  it('DeviceMotion is negated: phone flat on the table reads level, not 180 degrees', () => {
    const grav = gravityFromExpoEvent({ accelerationIncludingGravity: { x: 0, y: 0, z: -g } }, 'deviceMotion')!;
    const a = anglesFromGravity(grav.x, grav.y, grav.z);
    expect(Math.abs(a.pitchDeg)).toBeLessThan(1);
    expect(Math.abs(a.rollDeg)).toBeLessThan(1);
    expect(computeTiltDrive(a, undefined, true).active).toBe(false);
  });
  it('DeviceMotion top edge down drives FORWARD, left edge down turns LEFT', () => {
    const s = Math.sin(20 * Math.PI / 180) * g, c = Math.cos(20 * Math.PI / 180) * g;
    // Android raw for top-edge-down 20 deg is y = -s, z = +c; expo DeviceMotion reports the negation.
    const fwd = gravityFromExpoEvent({ accelerationIncludingGravity: { x: 0, y: s, z: -c } }, 'deviceMotion')!;
    expect(computeTiltDrive(anglesFromGravity(fwd.x, fwd.y, fwd.z), undefined, true).vx).toBeGreaterThan(0);
    // Android raw for left-edge-down 20 deg is x = +s, z = +c.
    const left = gravityFromExpoEvent({ accelerationIncludingGravity: { x: -s, y: 0, z: -c } }, 'deviceMotion')!;
    expect(computeTiltDrive(anglesFromGravity(left.x, left.y, left.z), undefined, true).wz).toBeGreaterThan(0);
  });
  it('Accelerometer is Android convention in g', () => {
    const grav = gravityFromExpoEvent({ x: 0, y: 0, z: 1 }, 'accelerometer')!;
    expect(grav.z).toBeCloseTo(g);
  });
  it('never uses the gravity-free acceleration field', () => {
    expect(gravityFromExpoEvent({ acceleration: { x: 0, y: 0, z: 0 } }, 'deviceMotion')).toBeNull();
    expect(gravityFromExpoEvent({ accelerationIncludingGravity: { x: NaN, y: 0, z: 0 } }, 'deviceMotion')).toBeNull();
  });
});
