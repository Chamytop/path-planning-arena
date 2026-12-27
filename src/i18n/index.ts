import { TRANSLATIONS, type Locale, type Translations } from './translations';

const STORAGE_KEY = 'path-planning-arena.locale';

export type { Locale, Translations };

export function loadInitialLocale(): Locale {
  try {
    const saved = window.localStorage.getItem(STORAGE_KEY);
    if (saved === 'pt' || saved === 'en') {
      return saved;
    }
  } catch {
    // Ignore storage access errors (private browsing, sandboxed iframes, etc.)
  }
  return 'pt';
}

export function saveLocale(locale: Locale): void {
  try {
    window.localStorage.setItem(STORAGE_KEY, locale);
  } catch {
    // Ignore storage errors
  }
}

export function getTranslations(locale: Locale): Translations {
  return TRANSLATIONS[locale];
}
