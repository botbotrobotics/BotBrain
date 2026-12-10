import type { enTranslations } from './en';

export type Translations = typeof enTranslations;
export type TranslationKey = keyof Translations;
export type NestedTranslationKey<T extends TranslationKey> = keyof Translations[T];
export type LanguageCode = 'en' | 'pt' | 'es' | 'fr' | 'zh';

/** Structural check: same keys as English, but values can be any string */
export type TranslationStructure = {
  [S in TranslationKey]: { [K in keyof Translations[S]]: string };
};
