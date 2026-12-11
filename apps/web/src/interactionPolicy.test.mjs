import test from 'node:test';
import assert from 'node:assert/strict';
import { isFriendlyScanParkingConflict, isScanParkingStage, modeRequestBusy, needsDisarmBeforePlace } from './interactionPolicy.ts';

test('mode handoff policy recognizes only the scan parking stages', () => {
  assert.equal(isScanParkingStage('SCANNING'), true);
  assert.equal(isScanParkingStage('SCAN_STOPPING'), true);
  assert.equal(isScanParkingStage('SCAN_PAUSED'), false);
  assert.equal(isScanParkingStage('SCAN_INCOMPLETE'), false);
});

test('first scan-stop drive 409 is guidance, not an error', () => {
  assert.equal(isFriendlyScanParkingConflict(409, 'Scan stop in progress. Stopping the scan for manual driving.'), true);
  assert.equal(isFriendlyScanParkingConflict(409, 'An active teleop lease is required'), false);
  assert.equal(isFriendlyScanParkingConflict(500, 'Scan stop in progress'), false);
});

test('only an in-flight mode request locks duplicate mode submissions', () => {
  assert.equal(modeRequestBusy(null), false);
  assert.equal(modeRequestBusy('ESCAPE'), true);
});

test('Place robot automatically needs DISARM unless firmware is already disarmed', () => {
  assert.equal(needsDisarmBeforePlace('DISARMED'), false);
  assert.equal(needsDisarmBeforePlace('ARMED'), true);
  assert.equal(needsDisarmBeforePlace('FAULT_LINK'), true);
});
