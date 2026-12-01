import test from 'node:test'; import assert from 'node:assert/strict'; import { mixVoices, rangeToVoice } from './echoSound.js';
const cases:[number|null,'echo'|'blind',boolean][]=[[40,'echo',true],[1500,'echo',true],[0,'echo',true],[2000,'echo',true],[null,'echo',false],[500,'blind',false],[NaN,'echo',false],[100,'echo',true],[800,'echo',true],[1499,'echo',true]];
for(const [mm,state,expected] of cases)test(`range ${mm} ${state}`,()=>assert.equal(Boolean(rangeToVoice('F',mm,state)),expected));
test('nearer is higher and faster',()=>{const n=rangeToVoice('F',100,'echo')!,f=rangeToVoice('F',1200,'echo')!;assert.ok(n.freqHz>f.freqHz&&n.pingIntervalMs<f.pingIntervalMs)});
test('sensor pan',()=>assert.deepEqual(['L','F','R'].map(s=>rangeToVoice(s as 'L'|'F'|'R',500,'echo')!.pan),[-1,0,1]));
test('mix caps total',()=>assert.ok(mixVoices([{gain:.5,freqHz:1,pan:0,pingIntervalMs:1},{gain:.5,freqHz:1,pan:0,pingIntervalMs:1}]).reduce((a,v)=>a+v.gain,0)<=.6));
test('mix preserves low total',()=>assert.equal(mixVoices([{gain:.2,freqHz:2,pan:0,pingIntervalMs:4}])[0].gain,.2));
