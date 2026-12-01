/**
 * Minimal i18n runtime: a dotted-path translator over the message tables
 * (`en` source of truth, `ar` typed against it) plus a React context so
 * cockpit components can read `t` / `locale` / `dir` without new props.
 *
 * Interpolation: `t('banner.targetSet', { cell: '(1,2)' })` replaces
 * `{cell}` inside the table string.
 */

import { createContext, useContext } from 'react';
import { en, type MessageKey, type Messages } from './en.ts';
import { ar } from './ar.ts';

export type Locale = 'en' | 'ar';
export type Translator = (key: MessageKey, params?: Record<string, string | number>) => string;

const tables: Record<Locale, Messages> = { en, ar };

function lookup(table: Messages, key: string): string | undefined {
  let node: unknown = table;
  for (const part of key.split('.')) {
    if (node && typeof node === 'object' && part in (node as Record<string, unknown>)) {
      node = (node as Record<string, unknown>)[part];
    } else {
      return undefined;
    }
  }
  return typeof node === 'string' ? node : undefined;
}

export function createTranslator(locale: Locale): Translator {
  const table = tables[locale];
  const fallback = tables.en;
  return (key, params) => {
    let text = lookup(table, key) ?? lookup(fallback, key) ?? key;
    if (params) {
      for (const [name, value] of Object.entries(params)) {
        text = text.replaceAll(`{${name}}`, String(value));
      }
    }
    return text;
  };
}

/** English translator for non-React call sites (tests keep byte-identical output). */
export const tEn = createTranslator('en');

export interface I18n {
  locale: Locale;
  isRtl: boolean;
  t: Translator;
  setLocale: (locale: Locale) => void;
}

export const I18nContext = createContext<I18n>({
  locale: 'en',
  isRtl: false,
  t: tEn,
  setLocale: () => {},
});

export const useI18n = () => useContext(I18nContext);

/** Map UI locale to the BCP-47 tag used by speech synthesis / recognition. */
export const speechLocale = (locale: Locale): 'en-US' | 'ar-EG' => (locale === 'ar' ? 'ar-EG' : 'en-US');

/** Robot state / mode / stage words with an entry in `stateWords` (Rework 2
 *  item 8). English keeps the raw word — the Playwright suites match on
 *  DISARMED / ESCAPE / … byte-for-byte. */
const STATE_WORDS = new Set(Object.keys(en.stateWords));

/** Localize a robot state / mode / stage word for display: known words map
 *  through the message tables in Arabic (MSA); unknown codes (FAULT_*) and
 *  every English render stay verbatim. */
export function localizeStateWord(word: string, locale: Locale, t: Translator): string {
  if (locale !== 'ar' || !STATE_WORDS.has(word)) return word;
  return t(`stateWords.${word}` as MessageKey);
}

const STORAGE_KEY = 'echomaze-locale';

export function loadStoredLocale(): Locale {
  try {
    const value = localStorage.getItem(STORAGE_KEY);
    return value === 'ar' ? 'ar' : 'en';
  } catch {
    return 'en';
  }
}

export function storeLocale(locale: Locale): void {
  try {
    localStorage.setItem(STORAGE_KEY, locale);
  } catch {
    /* storage unavailable */
  }
}
