import { enTranslations } from './en';
import { ptTranslations } from './pt';
import { esTranslations } from './es';
import { frTranslations } from './fr';
import { zhTranslations } from './zh';
import type { LanguageCode } from './types';

export type { TranslationKey, NestedTranslationKey, LanguageCode } from './types';

export const translations = {
  en: enTranslations,
  pt: ptTranslations,
  es: esTranslations,
  fr: frTranslations,
  zh: zhTranslations,
} as const;

export const languageNames: Record<LanguageCode, string> = {
  en: 'English',
  pt: 'Português',
  es: 'Español',
  fr: 'Français',
  zh: '中文',
};
