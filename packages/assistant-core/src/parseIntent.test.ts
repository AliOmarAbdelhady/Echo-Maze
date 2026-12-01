import test from 'node:test';
import assert from 'node:assert/strict';
import { describeIntent, parseIntent } from './parseIntent.js';

const cases: Array<[string, string, ReturnType<typeof parseIntent>]> = [
  ['stop word', 'stop', { kind: 'stop' }], ['halt', 'halt now', { kind: 'stop' }],
  ['freeze', 'freeze please', { kind: 'stop' }], ['wait', 'wait', { kind: 'stop' }],
  ['stop precedence', 'scan and stop', { kind: 'stop' }], ['halt precedence', 'go to row 2 column 3 halt', { kind: 'stop' }],
  ['Arabic stop قف', 'قف', { kind: 'stop' }], ['Arabic stop وقف', 'وقف', { kind: 'stop' }], ['Arabic stop استنى', 'استنى', { kind: 'stop' }], ['Arabic stop توقف', 'توقف يا عربية', { kind: 'stop' }], ['abort', 'abort the scan', { kind: 'stop' }], ['stopping', 'stopping now', { kind: 'stop' }],
  ['scan', 'scan', { kind: 'scan' }], ['explore', 'explore maze', { kind: 'scan' }], ['Arabic scan', 'استكشف', { kind: 'scan' }],
  ['escape', 'escape', { kind: 'escape' }], ['solve', 'solve maze', { kind: 'escape' }],
  ['where', 'where am i', { kind: 'where' }], ['why intent', 'why did you turn', { kind: 'why' }], ['Arabic لماذا', 'لماذا', { kind: 'why' }], ['Arabic ليش', 'ليش', { kind: 'why' }], ['progress', 'progress', { kind: 'progress' }],
  ['battery', 'battery', { kind: 'battery' }], ['help', 'help', { kind: 'help' }], ['confirm', 'confirm', { kind: 'confirm' }], ['cancel', 'cancel', { kind: 'cancel' }],
  ['row column digits', 'go to row 2 column 3', { kind: 'goto', row: 1, col: 2 }],
  ['row col words', 'row two col three', { kind: 'goto', row: 1, col: 2 }],
  ['go pair', 'go to 2 3', { kind: 'goto', row: 1, col: 2 }], ['cell comma', 'cell 2,3', { kind: 'goto', row: 1, col: 2 }],
  ['one based', 'go to row 1 column 1', { kind: 'goto', row: 0, col: 0 }],
  ['Arabic numbers', 'go to row اثنان column ثلاثة', { kind: 'goto', row: 1, col: 2 }],
  ['Arabic Indic digits', 'go to row ٢ column ٣', { kind: 'goto', row: 1, col: 2 }],
  ['Arabic واحد', 'go to row واحد column اثنين', { kind: 'goto', row: 0, col: 1 }],
  ['Arabic where are you', 'أين أنت', { kind: 'where' }],
  ['Egyptian where are you', 'انت فين؟', { kind: 'where' }],
  ['Levantine where are you', 'وينك', { kind: 'where' }],
  ['Arabic goto sentence', 'اذهب إلى الصف 2 العمود 3', { kind: 'goto', row: 1, col: 2 }],
  ['Arabic goto words + و', 'روح الصف اثنين والعمود ثلاثة', { kind: 'goto', row: 1, col: 2 }],
  ['Arabic bare row/col', 'صف ٢ عمود ٣', { kind: 'goto', row: 1, col: 2 }],
  ['normalize punctuation', 'GO TO ROW TWO, COLUMN THREE!', { kind: 'goto', row: 1, col: 2 }],
  ['out of range row', 'go to row 5 column 2', { kind: 'unknown', text: 'coordinates out of range: 5, 2' }],
  ['out of range col', 'go to row 2 column 5', { kind: 'unknown', text: 'coordinates out of range: 2, 5' }],
  ['invalid coord', 'go to row banana column three', { kind: 'unknown', text: 'invalid coordinates: banana, three' }],
  ['empty', '', { kind: 'unknown', text: '' }], ['noise', 'blah blah', { kind: 'unknown', text: 'blah blah' }],
  ['noise number', 'maybe turn in a circle', { kind: 'unknown', text: 'maybe turn in a circle' }],
  ['Arabic diacritics stop', 'وَقِفْ', { kind: 'stop' }], ['tatweel stop', 'وـقـف', { kind: 'stop' }],
];
for (const [name, input, expected] of cases) test(name, () => assert.deepEqual(parseIntent(input, { rows: 4, cols: 4 }), expected));

test('corner resolves with map dimensions', () => assert.deepEqual(parseIntent('top left corner', { rows: 5, cols: 7 }), { kind: 'goto', row: 0, col: 0 }));
test('bottom right corner', () => assert.deepEqual(parseIntent('bottom right corner', { rows: 5, cols: 7 }), { kind: 'goto', row: 4, col: 6 }));
test('corner missing dimensions is unknown', () => assert.equal(parseIntent('top left corner').kind, 'unknown'));
test('center uses goal cells', () => assert.deepEqual(parseIntent('the center', { rows: 9, cols: 9, goals: [{ row: 3, col: 4 }] }), { kind: 'goto', row: 3, col: 4 }));
test('center computes middle cells', () => assert.deepEqual(parseIntent('the centre', { rows: 5, cols: 7 }), { kind: 'goto', row: 2, col: 3 }));
test('center without context is unknown', () => assert.equal(parseIntent('center').kind, 'unknown'));
test('spoken confirmation', () => assert.equal(describeIntent({ kind: 'goto', row: 1, col: 2 }), 'Going to row 2, column 3. Say confirm.'));
test('Arabic confirmation', () => assert.match(describeIntent({ kind: 'goto', row: 1, col: 2 }, 'ar'), /الصف 2، العمود 3/));

test('all numbers'+' (20x20 maze)', () => { const [, input, expected] = ['all numbers', 'go to row twenty column ten', { kind: 'goto', row: 19, col: 9 }]; assert.deepEqual(parseIntent(input, { rows: 20, cols: 20 }), expected); });

test('Arabic ten'+' (20x20 maze)', () => { const [, input, expected] = ['Arabic ten', 'go to row عشرة column عشرة', { kind: 'goto', row: 9, col: 9 }]; assert.deepEqual(parseIntent(input, { rows: 20, cols: 20 }), expected); });
test('twenty is out of range in a 4x4 maze', () => assert.equal(parseIntent('go to row twenty column ten', { rows: 4, cols: 4 }).kind, 'unknown'));
