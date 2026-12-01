import test from 'node:test'; import assert from 'node:assert/strict';
import { announceEvents } from './announceEvents.ts';
test('announcements occur on transitions and milestones once', () => {
 let a={mode:'MANUAL',stage:'IDLE',scan:null}; let b={...a,mode:'SCAN'}; assert.deepEqual(announceEvents(a,b),['Scan started']); a=b;
 for(const p of [25,50,75]) { b={...a,scan:{coverage_pct:p}}; assert.deepEqual(announceEvents(a,b),[`${p}% scan coverage`]); assert.deepEqual(announceEvents(b,b),[]); a=b; }
 assert.deepEqual(announceEvents({mode:'ESCAPE',stage:'ESCAPING'},{mode:'ESCAPE',stage:'ESCAPING',escapeExit:{row:1}}),['Maze exit found']);
 assert.deepEqual(announceEvents({mode:'MANUAL',stage:'IDLE'},{mode:'MANUAL',stage:'FAULT',faultReason:'motor fault'}),['Fault: motor fault']);
});
