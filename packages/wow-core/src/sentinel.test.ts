import test from 'node:test';import assert from 'node:assert/strict';import {detectAnomalies,type TelemetrySample} from './sentinel.js';
const s=(ms:number,extra:Partial<TelemetrySample>={}):TelemetrySample=>({ms,ack:0,state:'ARMED',ticksL:0,ticksR:0,rangeMm:500,valid:true,fault:0,pwmL:0,pwmR:0,...extra});
const cases=[
 ['empty',[],0],['ordinary',[s(0),s(100)],0],['link gap',[s(0),s(501)],1],['low battery',[s(0,{batteryMv:6500})],1],
 ['stall',[s(0,{direction:'FWD',pwmL:100}),s(300,{direction:'FWD',pwmL:100}),s(601,{direction:'FWD',pwmL:100})],1],
 ['sonar invalid streak',[s(0,{valid:false}),s(50,{valid:false}),s(100,{valid:false}),s(150,{valid:false})],1],
 ['sonar spike',[s(0),s(50,{rangeMm:900}),s(100,{rangeMm:510})],1],
];
for(const [name,window,count] of cases as Array<[string,TelemetrySample[],number]>)test(name,()=>assert.equal(detectAnomalies(window).length,count));
test('alerts are deduplicated',()=>assert.equal(detectAnomalies([s(0,{batteryMv:6500}),s(100,{batteryMv:6400})]).filter(a=>a.kind==='battery-sag').length,1));
test('battery sag is reported once under load, independently of link gaps',()=>{const alerts=detectAnomalies([s(0,{batteryMv:8000}),s(1000,{batteryMv:7300,pwmL:100})]);assert.equal(alerts.filter(a=>a.kind==='battery-sag').length,1)});
test('battery drop without load is not a sag alert',()=>{const alerts=detectAnomalies([s(0,{batteryMv:8000}),s(1000,{batteryMv:7000})]);assert.equal(alerts.filter(a=>a.kind==='battery-sag').length,0)});
test('reverse PWM is not a forward stall',()=>{const alerts=detectAnomalies([s(0,{direction:'REV',pwmL:200}),s(350,{direction:'REV',pwmL:200}),s(700,{direction:'REV',pwmL:200})]);assert.equal(alerts.filter(a=>a.kind==='stall').length,0)});
test('stall requires 600ms',()=>{const alerts=detectAnomalies([s(0,{direction:'FWD',pwmL:100}),s(599,{direction:'FWD',pwmL:100})]);assert.equal(alerts.filter(a=>a.kind==='stall').length,0)});
test('alert shape',()=>assert.deepEqual(Object.keys(detectAnomalies([s(0),s(501)])[0]).sort(),['kind','message','severity','since']));
test('configurable pwm threshold',()=>assert.equal(detectAnomalies([s(0,{direction:'FWD',pwmL:50}),s(601,{direction:'FWD',pwmL:50})],{pwmThreshold:40})[0].kind,'stall'));
test('telemetry gap exactly threshold is not gap',()=>assert.equal(detectAnomalies([s(0),s(500)]).length,0));
test('deduplicates link gaps',()=>assert.equal(detectAnomalies([s(0),s(600),s(1200)]).filter(a=>a.kind==='link').length,1));
