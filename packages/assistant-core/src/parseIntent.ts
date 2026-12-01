export type Intent =
  | { kind: 'stop' }
  | { kind: 'estop' }
  | { kind: 'forward'; cells: number }
  | { kind: 'back' }
  | { kind: 'turn'; angle_deg: number }
  | { kind: 'scan' }
  | { kind: 'pause_scan' }
  | { kind: 'manual' }
  | { kind: 'escape' }
  | { kind: 'goto'; row: number; col: number }
  | { kind: 'compound'; parts: Intent[] }
  | { kind: 'where' }
  | { kind: 'why' }
  | { kind: 'progress' }
  | { kind: 'status' }
  | { kind: 'parts' }
  | { kind: 'battery' }
  | { kind: 'help' }
  | { kind: 'confirm' }
  | { kind: 'cancel' }
  | { kind: 'unknown'; text: string };

/** Latching emergency words - checked before everything (distinct from plain stop). */
export const EMERGENCY_WORDS = ['e-stop', 'estop', 'e stop', 'emergency', 'طوارئ', 'ايقاف طارئ', 'إيقاف طارئ', 'توقف طارئ'];
/** Plain halt words (no latch) - shared with the server fast path. */
export const STOP_WORDS = ['stop', 'stopping', 'stopp', 'halt', 'freeze', 'wait', 'abort', 'قف', 'وقف', 'توقف', 'اقف', 'استوب', 'استنى'];

export interface IntentContext {
  rows?: number;
  cols?: number;
  goals?: Array<{ row: number; col: number }>;
  goalCells?: Array<{ row: number; col: number }>;
}

const numberWords: Record<string, number> = {
  zero: 0, one: 1, two: 2, three: 3, four: 4, five: 5, six: 6, seven: 7,
  eight: 8, nine: 9, ten: 10, eleven: 11, twelve: 12, thirteen: 13,
  fourteen: 14, fifteen: 15, sixteen: 16, seventeen: 17, eighteen: 18,
  nineteen: 19, twenty: 20,
  'واحد': 1, 'واحدة': 1, 'اثنان': 2, 'اثنين': 2, 'اتنين': 2, 'ثلاثة': 3,
  'ثلاث': 3, 'أربعة': 4, 'اربعة': 4, 'أربع': 4, 'اربعه': 4, 'خمسة': 5,
  'خمس': 5, 'ستة': 6, 'سته': 6, 'سبعة': 7, 'سبعه': 7, 'ثمانية': 8,
  'تمانية': 8, 'تسعة': 9, 'تسعه': 9, 'عشرة': 10, 'عشر': 10,
  // Arabic dual forms ("two cells") used as the count noun itself.
  'خليتين': 2, 'مربعين': 2, 'خطوتين': 2,
};

export function normalizeIntentText(text: string): string {
  return text.toLowerCase()
    .replace(/['’]/g, '')
    .replace(/[\u064B-\u065F\u0670\u0640]/g, '')
    .replace(/[٠-٩]/g, (digit) => String('٠١٢٣٤٥٦٧٨٩'.indexOf(digit)))
    .replace(/(?:سالب|ناقص)\s*(\d+)/gu, '-$1')
    .replace(/(?:سالب|ناقص)\s*(واحد|اثنين|اتنين|ثلاثة|اربعة|خمسة|ستة|سبعة|ثمانية|تسعة|عشرة)/gu, '-$1')
    .replace(/-\s*(\d+)/g, ' -$1 ')
    .replace(/[^\p{L}\p{N}\s-]/gu, ' ')
    .replace(/(?<!\S)-(?![\d\p{L}])/gu, ' ')
    .replace(/\s+/g, ' ').trim();
}

function parseNumber(token: string): number | undefined {
  if (/^-?\d+$/.test(token)) return Number(token);
  if (token.startsWith('-')) {
    const pos = parseNumber(token.slice(1));
    if (pos !== undefined) return -pos;
  }
  return numberWords[token];
}

// Compound sequencing connectors (R31 BUG-1): "map the maze then go to the exit"
// must never lose its second half. Every part must parse to a motion/mode
// intent for the whole utterance to become a compound plan (ONE confirm).
const COMPOUND_CONNECTOR_RE = / (?:and then|then|after that|و بعد كذا|بعد كذا|و بعد كده|بعد كده|و بعدين|وبعدين|بعدين|و بعدها|وبعدها|بعدها|و من ثم|من ثم|و عقبها|عقبها|ثم) /u;
const COMPOUND_KINDS = new Set(['forward', 'back', 'turn', 'goto', 'scan', 'pause_scan', 'escape', 'manual']);

export function parseIntent(text: string, ctx: IntentContext = {}): Intent {
  const normalized = normalizeIntentText(text ?? '');
  const words = normalized.split(' ').filter(Boolean);
  const unknown = (reason = normalized): Intent => ({ kind: 'unknown', text: reason });

  // Latching emergency first (distinct from plain stop, design decision 2026-11-23).
  // Word-boundary match: "please stop" must NOT match the "e stop" phrase.
  if (/(?:^| )(?:e-stop|estop|e stop|emergency(?: stop)?)(?: |$)/u.test(normalized)
    || EMERGENCY_WORDS.some((w) => /[\u0600-\u06ff]/.test(w) && normalized.includes(w))) return { kind: 'estop' };
  // The recommended pause phrase must outrank the stop word «وقف» (R31 BUG-5).
  if (/إيقاف مؤقت|ايقاف مؤقت|وقف مؤقت/u.test(normalized)) return { kind: 'pause_scan' };
  if (/(^| )(stop|stopp?ing|halt|freeze|wait|abort|قف|وقف|توقف|اقف|استوب|استنى)( |$)/u.test(normalized)) return { kind: 'stop' };
  if (!normalized) return unknown('');

  // Compounds BEFORE any single-intent grammar: the scan grammar would otherwise
  // swallow "map the maze then ..." and silently drop the rest.
  if (COMPOUND_CONNECTOR_RE.test(normalized)) {
    const parts = normalized.split(COMPOUND_CONNECTOR_RE).map((p) => p.trim()).filter(Boolean);
    if (parts.length >= 2) {
      const intents = parts.map((p) => parseIntent(p, ctx));
      if (intents.every((i) => COMPOUND_KINDS.has(i.kind))) return { kind: 'compound', parts: intents };
      // A connector is present but a part is unknown: be honest, never truncate.
      return unknown(normalized);
    }
  }

  // Natural confirmations (EN & AR) - word-boundary conservative match
  if (/^(?:yes(?: (?:confirm|please|go|ahead))?|confirm(?: yes)?|ok(?: (?:go|please|confirm|ahead))?|okay(?: (?:go|please|confirm|ahead))?|sure|yep|yeah|proceed|go ahead|نعم(?: (?:أكد|اكد|موافق))?|أكد(?: (?:الطلب|تمام))?|اكد(?: (?:الطلب|تمام))?|تأكيد|موافق(?: كمل)?|تمام(?: (?:أكد|اكد|كمل|تمام))?|ايوه(?: تمام)?|أيوه(?: تمام)?|أكيد|اكيد|بالتأكيد|ماشي)$/u.test(normalized)) {
    return { kind: 'confirm' };
  }

  // Natural rejections (EN & AR) - word-boundary conservative match
  if (/^(?:no(?: (?:cancel|don't|dont|thanks))?|cancel(?: (?:no|it))?|don't|dont|nevermind|never mind|reject|abort|لا(?: (?:الغي|إلغي|تلغي|شكرا))?|الغاء(?: الطلب)?|إلغاء(?: الطلب)?|الغي|إلغي|مش موافق|ارفض|إرفض)$/u.test(normalized)) {
    return { kind: 'cancel' };
  }

  if (/\b(help|commands)\b/u.test(normalized) || normalized.includes('مساعدة')) return { kind: 'help' };
  if (/\b(battery|charge)\b/u.test(normalized) || normalized.includes('بطارية')) return { kind: 'battery' };
  if (/\b(progress|how far)\b/u.test(normalized) || /نسبة المسح|كم المسح|وين واصل|وصلت وين|وين وصلنا|كم بقي/.test(normalized)
    || (/تقدم/.test(normalized) && !/تقدم\s*(\d|خلي|مرب|خطو|واحد|اثن|اتن|ثلاث|أرب|ارب|خمس|ست|سب|ثمان|تسع|عشر)/.test(normalized))) return { kind: 'progress' };
  if (/\b(status|state)\b/u.test(normalized) || /الحالة/.test(normalized)) return { kind: 'status' };
  if (/\bwhy\b/u.test(normalized) || /لماذا|ليش|ليه|اماذا/.test(normalized)) return { kind: 'why' };
  if (/\b(where am i|where|location)\b/u.test(normalized) || /مكانى|مكاني|مكانك|أين أنا|اين انا|أين أنت|اين انت|وين انت|وين انا|وين أنا|وينك|انت فين|إنت فين|فين انت|فيني|ويني|انا وين/.test(normalized)) return { kind: 'where' };
  if (/what part|which part|kind of (place|area)|maze part/u.test(normalized) || /اي جزء|أي جزء|وش نوع|شو النوع|اي نوع|منطقة/.test(normalized)) return { kind: 'parts' };
  // Pause BEFORE scan ("pause the scan" contains "scan"; resume is just a new scan).
  // «إيقاف مؤقت» is the phrase our own refusal/help texts recommend - it MUST parse (R31 BUG-5).
  if (/(^| )(pause|hold)( |$)/u.test(normalized) || /وقف المسح|أوقف المسح|اوقف المسح|استراحة|بريك|إيقاف مؤقت|ايقاف مؤقت|وقف مؤقت|وقفة/.test(normalized)) return { kind: 'pause_scan' };
  if (/\b(scan|explore|survey)\b/u.test(normalized) || /امسح|إمسح|استكشف|خريطة المتاهة|ارسم(?: لي)? الخريطة|امسح المتاهه/.test(normalized) || /map the maze|map this place|map it/.test(normalized)) return { kind: 'scan' };
  if (/\b(escape|exit|solve|get out|get us out|take me out)\b/u.test(normalized)
    || /اهرب|هرب|مخرج|الخروج|اطلع برا|اطلع من المتاهة|اخرج من المتاهة|اطلع من المتاهه|اخرج من المتاهه|طلعني من المتاهة|طلعني من المتاهه|اخرجني|طلع برا|روح برا|وديني برا|ودني برا|فرجنا من هنا|النجاة/.test(normalized)) return { kind: 'escape' };
  if (/\bmanual\b/u.test(normalized) || /يدوي|تحكم يدوي|التحكم اليدوي|خذ التحكم|سلمه لي/.test(normalized)) return { kind: 'manual' };

  // Turns: "turn left/right/around", "turn 90/180", "لف يمين/شمال", "دور ١٨٠".
  const turnMatch = normalized.match(
    /(?:^| )(?:turn|rotate|pivot|face|لف|دور|التف)(?: to the| ال)?( ?(?:left|right|around|back|يمين|شمال|يمينا|شمالا|حول))?(?: ?(?:by )?(-?\d+|one hundred eighty|ninety|مئة وثمانين|مية وثمانين|ثمانين|تسعين))?/u,
  );
  if (turnMatch && (turnMatch[1] || turnMatch[2])) {
    const dir = (turnMatch[1] || '').trim();
    const deg = turnMatch[2];
    if (dir === 'left' || dir === 'شمال' || dir === 'شمالا') return { kind: 'turn', angle_deg: -90 };
    if (dir === 'right' || dir === 'يمين' || dir === 'يمينا') return { kind: 'turn', angle_deg: 90 };
    if (dir === 'around' || dir === 'back' || dir === 'حول') return { kind: 'turn', angle_deg: 180 };
    if (deg !== undefined) {
      const n = parseNumber(deg);
      if (n === 90 || n === -90 || n === 180) return { kind: 'turn', angle_deg: n };
      return unknown(`unsupported angle ${deg}`);
    }
  }
  const angleOnly = normalized.match(/(?:^| )(?:turn to |angle )?(\d+) degrees?(?: |$)/u);
  if (angleOnly) {
    const n = Number(angleOnly[1]);
    if (n === 90 || n === 180) return { kind: 'turn', angle_deg: n };
    return unknown(`unsupported angle ${n}`);
  }

  const tokens = words.map((w) => String(parseNumber(w) ?? w));
  const coordinatePatterns = [
    // \p{L}\p{N}- with the u flag: match digits, Arabic words, and negative signs.
    /(?:^| )go to row ([\p{L}\p{N}-]+) (?:column|col) ([\p{L}\p{N}-]+)(?= |$)/u,
    /(?:^| )row ([\p{L}\p{N}-]+) (?:column|col) ([\p{L}\p{N}-]+)(?= |$)/u,
    // Arabic: '[اذهب|روح|رح|امشي|وديني|خدني...] [لل|ل|عال] الصف 2 [و]العمود 3'
    // (verb and ال / و prefixes optional; Gulf/Levantine/Egyptian verbs, clitics
    // attach directly - R31 BUG-6).
    /(?:^| )(?:(?:اذهب|إذهب|روح|رح|روّح|انتقل|توجه|امشي|امش|وديني|ودني|خدني|خذني) ?(?:(?:إلى|الى|الي|لل|ل|عال|على|بال) ?)?)?(?:ال)?صف ([\p{L}\p{N}-]+) (?:و ?)?(?:ال)?عمود ([\p{L}\p{N}-]+)(?= |$)/u,
    /(?:^| )cell ([\p{L}\p{N}-]+) ([\p{L}\p{N}-]+)(?= |$)/u,
    /(?:^| )go to ([\p{L}\p{N}-]+) ([\p{L}\p{N}-]+)(?= |$)/u,
  ];
  let pair: RegExpMatchArray | null = null;
  for (const pattern of coordinatePatterns) {
    pair = normalized.match(pattern);
    if (pair) break;
  }
  if (pair) {
    const row = parseNumber(pair[1]);
    const col = parseNumber(pair[2]);
    if (row === undefined || col === undefined) return unknown(`invalid coordinates: ${pair[1]}, ${pair[2]}`);

    const isAr = /[\u0600-\u06ff]/.test(normalized);
    // Explicit clarification for negative or zero coordinate boundaries
    if (row <= 0) {
      return unknown(isAr ? `الصف ${row} خارج المتاهة؛ الصفوف تبدأ من 0` : `Row ${row} is outside the maze; rows start at 0`);
    }
    if (col <= 0) {
      return unknown(isAr ? `العمود ${col} خارج المتاهة؛ الأعمدة تبدأ من 0` : `Column ${col} is outside the maze; columns start at 0`);
    }

    if (ctx.rows !== undefined && (row < 1 || row > ctx.rows) || ctx.cols !== undefined && (col < 1 || col > ctx.cols)) {
      return unknown(`coordinates out of range: ${row}, ${col}`);
    }
    return { kind: 'goto', row: row - 1, col: col - 1 };
  }

  // Forward N / back (mirror of the server parser; the executor enforces the
  // rear-sonar rules - at most 1 cell back, only with a known-open edge behind).
  const numAlt = '-?\\d+|' + Object.keys(numberWords).join('|');
  const fwdMatch = normalized.match(
    new RegExp(`(?:^| )(?:go |move |drive |walk |روح |امش |مشى |مش )?(?:forward|ahead|forwards|straight|تقدم|امش|قدام|مشي)(?: (${numAlt}))?(?: (?:cells?|cell|خلايا|خلية|خليتين|مربعات?|مربعين|خطوات?|خطوتين))?(?: |$)`, 'u'),
  );
  if (fwdMatch) {
    const n = fwdMatch[1] !== undefined ? parseNumber(fwdMatch[1]) : 1;
    if (n === undefined || n <= 0) return unknown(`invalid cell count ${fwdMatch[1]}`);
    return { kind: 'forward', cells: Math.min(n, 3) };
  }
  const backMatch = normalized.match(
    new RegExp(`(?:^| )(?:go |move |drive |back it)? ?(?:back|backward|backwards|reverse|retreat)(?: up)?(?: (${numAlt}))?(?: (?:cells?|cell|خلايا|خلية))?(?: |$)`, 'u'),
  );
  if (backMatch || /(?:^| )(?:ارجع|تراجع|لورا|للورا|للخلف|ورا)(?: |$)/u.test(normalized)) {
    if (backMatch && backMatch[1] !== undefined) {
      const n = parseNumber(backMatch[1]);
      if (n !== undefined && n > 1) return unknown('reverse is limited to 1 cell');
    }
    return { kind: 'back' };
  }

  const center = /\b(the )?(center|centre|middle)\b/u.test(normalized) || /^(ال)?(وسط|منتصف)$/.test(normalized);
  if (center) {
    const goals = ctx.goals ?? ctx.goalCells;
    if (goals?.length) return { kind: 'goto', row: goals[0].row, col: goals[0].col };
    if (!ctx.rows || !ctx.cols) return unknown('center requires maze dimensions or goal cells');
    return { kind: 'goto', row: Math.floor((ctx.rows - 1) / 2), col: Math.floor((ctx.cols - 1) / 2) };
  }

  const corner = normalized.match(/\b(top|bottom) (left|right) corner\b/);
  if (corner) {
    if (!ctx.rows || !ctx.cols) return unknown('corner requires maze dimensions');
    return { kind: 'goto', row: corner[1] === 'top' ? 0 : ctx.rows - 1, col: corner[2] === 'left' ? 0 : ctx.cols - 1 };
  }

  return unknown(normalized);
}

export function describeIntent(intent: Intent, lang: string = 'en'): string {
  let ar = lang.toLowerCase().startsWith('ar');
  if (!ar && intent.kind === 'unknown' && /[\u0600-\u06ff]/.test(intent.text)) {
    ar = true;
  }
  switch (intent.kind) {
    case 'goto': return ar ? `سأتجه إلى الصف ${intent.row + 1}، العمود ${intent.col + 1}. قل تأكيد.` : `Going to row ${intent.row + 1}, column ${intent.col + 1}. Say confirm.`;
    case 'stop': return ar ? 'إيقاف.' : 'Stopping.';
    case 'estop': return ar ? 'إيقاف طارئ فوري.' : 'Immediate E-STOP.';
    case 'forward': return ar ? `سأتقدم ${intent.cells} خلية/خلايا. قل تأكيد.` : `Moving forward ${intent.cells} cell(s). Say confirm.`;
    case 'back': return ar ? 'سأرجع خلية واحدة. قل تأكيد.' : 'Backing up one cell. Say confirm.';
    case 'turn': return ar ? `سألفت ${intent.angle_deg === 180 ? '١٨٠ درجة' : intent.angle_deg < 0 ? 'يساراً ٩٠' : 'يميناً ٩٠'}. قل تأكيد.` : `Turning ${intent.angle_deg === 180 ? '180' : intent.angle_deg < 0 ? 'left 90' : 'right 90'} degrees. Say confirm.`;
    case 'scan': return ar ? 'سأبدأ المسح. قل تأكيد.' : 'Starting a scan. Say confirm.';
    case 'pause_scan': return ar ? 'سأوقف المسح مؤقتاً بأمان.' : 'Pausing the scan safely.';
    case 'manual': return ar ? 'سأوقف الأنماط وأسلّم التحكم اليدوي.' : 'Stopping autonomy - manual control.';
    case 'escape': return ar ? 'سأبدأ البحث عن المخرج. قل تأكيد.' : 'Starting escape mode. Say confirm.';
    case 'where': return ar ? 'سأتحقق من موقعك.' : 'Checking your location.';
    case 'why': return ar ? 'سأشرح سبب القرار الأخير.' : 'I will explain the last decision.';
    case 'progress': return ar ? 'سأتحقق من التقدم.' : 'Checking progress.';
    case 'status': return ar ? 'سأقرأ الحالة كاملة.' : 'Reading the full status.';
    case 'parts': return ar ? 'سأتحقق من نوع الجزء الذي أنت فيه.' : 'Checking what part of the maze you are in.';
    case 'battery': return ar ? 'سأتحقق من البطارية.' : 'Checking battery.';
    case 'help': return ar ? 'يمكنك طلب المسح أو الهروب أو الذهاب إلى خلية.' : 'You can ask me to scan, escape, or go to a cell.';
    case 'compound':
      return ar
        ? `خطتي: ${intent.parts.map((p, i) => `${i + 1}) ${describeIntent(p, lang).replace(/\.$/, '')}`).join(' ثم ')}. قل تأكيد.`
        : `My plan: ${intent.parts.map((p, i) => `${i + 1}) ${describeIntent(p, lang).replace(/\.$/, '')}`).join(' then ')}. Say confirm.`;
    case 'confirm': return ar ? 'تم التأكيد.' : 'Confirmed.';
    case 'cancel': return ar ? 'تم الإلغاء.' : 'Cancelled.';
    case 'unknown':
      if (intent.text && (intent.text.includes('outside the maze') || intent.text.includes('خارج المتاهة'))) {
        return intent.text;
      }
      return ar ? 'لم أفهم الطلب.' : 'I did not understand that request.';
  }
}
