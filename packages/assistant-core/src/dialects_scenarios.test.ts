/**
 * Comprehensive Scenario Test Suite for Assistant Intents (English & Arabic Dialects)
 * Path: packages/assistant-core/src/dialects_scenarios.test.ts
 */

import test from 'node:test';
import assert from 'node:assert/strict';
import { parseIntent, describeIntent } from './parseIntent.js';

const ctx4x4 = { rows: 4, cols: 4 };
const ctx8x8 = { rows: 8, cols: 8 };

test('Arabic Dialects - Egyptian STOP and WAIT phrases', () => {
  assert.deepEqual(parseIntent('اقف هنا بسرعة', ctx4x4), { kind: 'stop' });
  assert.deepEqual(parseIntent('استنى دقيقة', ctx4x4), { kind: 'stop' });
  assert.deepEqual(parseIntent('وقف العربية', ctx4x4), { kind: 'stop' });
});

test('Arabic Dialects - Levantine WHERE and WHY phrases', () => {
  assert.deepEqual(parseIntent('وينك هلأ', ctx4x4), { kind: 'where' });
  assert.deepEqual(parseIntent('وين انت رايح', ctx4x4), { kind: 'where' });
  assert.deepEqual(parseIntent('ليش عملت هيك', ctx4x4), { kind: 'why' });
  assert.deepEqual(parseIntent('ليش وقفت', ctx4x4), { kind: 'why' });
});

test('Arabic Dialects - Gulf / Saudi phrases', () => {
  assert.deepEqual(parseIntent('وين مكانك الحين', ctx4x4), { kind: 'where' });
  assert.deepEqual(parseIntent('ليه لفيت يمين', ctx4x4), { kind: 'why' });
  assert.deepEqual(parseIntent('تكفى وقف', ctx4x4), { kind: 'stop' });
  assert.deepEqual(parseIntent('رح صف ٢ عمود ٢', ctx4x4), { kind: 'goto', row: 1, col: 1 });
});

test('Arabic Dialects - Egyptian WHERE phrases', () => {
  assert.deepEqual(parseIntent('إنت فين يا روبوت؟', ctx4x4), { kind: 'where' });
  assert.deepEqual(parseIntent('مكانك فين', ctx4x4), { kind: 'where' });
  assert.deepEqual(parseIntent('مكانى الحالى', ctx4x4), { kind: 'where' });
});

test('Arabic Modern Standard - SCAN, ESCAPE, HELP, BATTERY', () => {
  assert.deepEqual(parseIntent('استكشف المتاهة بالكامل', ctx4x4), { kind: 'scan' });
  assert.deepEqual(parseIntent('امسح الخريطة', ctx4x4), { kind: 'scan' });
  assert.deepEqual(parseIntent('اهرب من المتاهة', ctx4x4), { kind: 'escape' });
  assert.deepEqual(parseIntent('ابحث عن مخرج', ctx4x4), { kind: 'escape' });
  assert.deepEqual(parseIntent('محتاج مساعدة', ctx4x4), { kind: 'help' });
  assert.deepEqual(parseIntent('ما هي حالة البطارية', ctx4x4), { kind: 'battery' });
  assert.deepEqual(parseIntent('شحن البطارية', ctx4x4), { kind: 'battery' });
  assert.deepEqual(parseIntent('ما هو مدى التقدم', ctx4x4), { kind: 'progress' });
  assert.deepEqual(parseIntent('الحالة الحالية', ctx4x4), { kind: 'status' }); // split from progress (agent plan, review-approved)
});

test('Arabic Confirmation and Cancellation - Exact and Natural Phrases', () => {
  assert.deepEqual(parseIntent('أكد', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('اكد', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('موافق', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('تأكيد', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('تمام', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('ايوه', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('أيوه', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('نعم أكد', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('تمام كمل', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('أكد الطلب', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('ماشي', ctx4x4), { kind: 'confirm' });

  assert.deepEqual(parseIntent('إلغاء', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('الغاء', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('الغي', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('لا الغي', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('مش موافق', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('الغاء الطلب', ctx4x4), { kind: 'cancel' });
});

test('English Confirmation and Cancellation - Natural Phrases', () => {
  assert.deepEqual(parseIntent('confirm', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('yes', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('yes confirm', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('ok go', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('ok', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('okay', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('sure', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('yep', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('proceed', ctx4x4), { kind: 'confirm' });

  assert.deepEqual(parseIntent('cancel', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('no', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('no cancel', ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent("don't", ctx4x4), { kind: 'cancel' });
  assert.deepEqual(parseIntent('reject', ctx4x4), { kind: 'cancel' });
});

test('Conservative Confirmation - Ambiguous Phrases Do Not Bypass Safety', () => {
  // Phrases with embedded commands must NOT trigger a bare confirm
  assert.deepEqual(parseIntent('yes scan the maze', ctx4x4), { kind: 'scan' });
  assert.deepEqual(parseIntent('stop immediately', ctx4x4), { kind: 'stop' });
  assert.equal(parseIntent('maybe yes maybe no', ctx4x4).kind, 'unknown');
  assert.equal(parseIntent('can you confirm row 2 col 3', ctx4x4).kind, 'goto');
});

test('BUG-1 Fixed: Negative Coordinates Return Clarification and Never Send Goto', () => {
  // English negative coordinates
  const resNegRow = parseIntent('go to row -1 col 2', ctx4x4);
  assert.equal(resNegRow.kind, 'unknown');
  assert.equal(resNegRow.text, 'Row -1 is outside the maze; rows start at 0');

  const resNegCol = parseIntent('go to row 2 column -1', ctx4x4);
  assert.equal(resNegCol.kind, 'unknown');
  assert.equal(resNegCol.text, 'Column -1 is outside the maze; columns start at 0');

  const resNegBoth = parseIntent('go to -2 -3', ctx4x4);
  assert.equal(resNegBoth.kind, 'unknown');
  assert.equal(resNegBoth.text, 'Row -2 is outside the maze; rows start at 0');

  // Spoken clarification description
  assert.equal(describeIntent(resNegRow, 'en'), 'Row -1 is outside the maze; rows start at 0');

  // Arabic negative coordinates
  const resArNeg = parseIntent('صف -١ عمود ٢', ctx4x4);
  assert.equal(resArNeg.kind, 'unknown');
  assert.equal(resArNeg.text, 'الصف -1 خارج المتاهة؛ الصفوف تبدأ من 0');
  assert.equal(describeIntent(resArNeg, 'ar'), 'الصف -1 خارج المتاهة؛ الصفوف تبدأ من 0');

  const resArWordNeg = parseIntent('روح صف سالب واحد عمود اثنين', ctx4x4);
  assert.equal(resArWordNeg.kind, 'unknown');
  assert.equal(resArWordNeg.text, 'الصف -1 خارج المتاهة؛ الصفوف تبدأ من 0');
});

test('Arabic Goto Coordinates Variants', () => {
  // Eastern Arabic numerals
  assert.deepEqual(parseIntent('صف ١ عمود ٤', ctx4x4), { kind: 'goto', row: 0, col: 3 });
  assert.deepEqual(parseIntent('توجه إلى صف ٣ وعمود ٢', ctx4x4), { kind: 'goto', row: 2, col: 1 });
  assert.deepEqual(parseIntent('انتقل ل صف ٤ عمود ١', ctx4x4), { kind: 'goto', row: 3, col: 0 });
  // Word digits
  assert.deepEqual(parseIntent('روح صف واحد وعمود اتنين', ctx4x4), { kind: 'goto', row: 0, col: 1 });
  assert.deepEqual(parseIntent('صف اربعة عمود ثلاثة', ctx4x4), { kind: 'goto', row: 3, col: 2 });
});

test('English Intents - Full Set', () => {
  assert.deepEqual(parseIntent('please stop the car immediately', ctx4x4), { kind: 'stop' });
  assert.deepEqual(parseIntent('emergency freeze now', ctx4x4), { kind: 'estop' }); // latching e-stop, design decision 2026-11-23
  assert.deepEqual(parseIntent('abort mission', ctx4x4), { kind: 'stop' });
  assert.deepEqual(parseIntent('start survey of the maze', ctx4x4), { kind: 'scan' });
  assert.deepEqual(parseIntent('find the exit', ctx4x4), { kind: 'escape' });
  assert.deepEqual(parseIntent('solve this maze', ctx4x4), { kind: 'escape' });
  assert.deepEqual(parseIntent('what is my current location', ctx4x4), { kind: 'where' });
  assert.deepEqual(parseIntent('why did you make that choice', ctx4x4), { kind: 'why' });
  assert.deepEqual(parseIntent('how far have we explored', ctx4x4), { kind: 'progress' });
  assert.deepEqual(parseIntent('check battery level', ctx4x4), { kind: 'battery' });
  assert.deepEqual(parseIntent('show me available commands', ctx4x4), { kind: 'help' });
  assert.deepEqual(parseIntent('confirm', ctx4x4), { kind: 'confirm' });
  assert.deepEqual(parseIntent('cancel', ctx4x4), { kind: 'cancel' });
});

test('Navigation Targets - Center and Corners in 8x8 maze', () => {
  assert.deepEqual(parseIntent('navigate to the center', ctx8x8), { kind: 'goto', row: 3, col: 3 });
  assert.deepEqual(parseIntent('المنتصف', ctx8x8), { kind: 'goto', row: 3, col: 3 });
  assert.deepEqual(parseIntent('وسط', ctx8x8), { kind: 'goto', row: 3, col: 3 });
  assert.deepEqual(parseIntent('top left corner', ctx8x8), { kind: 'goto', row: 0, col: 0 });
  assert.deepEqual(parseIntent('bottom right corner', ctx8x8), { kind: 'goto', row: 7, col: 7 });
  assert.deepEqual(parseIntent('top right corner', ctx8x8), { kind: 'goto', row: 0, col: 7 });
  assert.deepEqual(parseIntent('bottom left corner', ctx8x8), { kind: 'goto', row: 7, col: 0 });
});

test('Garbage, Noise, and Boundary Handling', () => {
  assert.equal(parseIntent('!@#$%^&*()_+', ctx4x4).kind, 'unknown');
  assert.equal(parseIntent('   ', ctx4x4).kind, 'unknown');
  assert.equal(parseIntent('🚗💨🤖🏁', ctx4x4).kind, 'unknown');
  assert.equal(parseIntent('go to row 99 column 99', ctx4x4).kind, 'unknown');
  assert.equal(parseIntent('go to row 0 column 0', ctx4x4).kind, 'unknown'); // row 0 outside maze
  assert.equal(parseIntent('go to row 5 column 1', ctx4x4).kind, 'unknown'); // row out of bounds for 4x4
});

test('Spoken Confirmation Descriptions in EN and AR', () => {
  const gotoIntent = { kind: 'goto' as const, row: 2, col: 3 };
  const descEn = describeIntent(gotoIntent, 'en');
  assert.ok(descEn.includes('row 3, column 4'));
  assert.ok(descEn.includes('confirm'));

  const descAr = describeIntent(gotoIntent, 'ar');
  assert.ok(descAr.includes('الصف 3'));
  assert.ok(descAr.includes('العمود 4'));
  assert.ok(descAr.includes('تأكيد'));
});
