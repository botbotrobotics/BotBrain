'use client';

import React, { createContext, useContext, useState, useEffect, ReactNode } from 'react';
import { translations, LanguageCode, TranslationKey, NestedTranslationKey } from '@/utils/translations';

type LanguageContextType = {
  language: LanguageCode;
  setLanguage: (lang: LanguageCode) => void;
  t: <T extends TranslationKey>(section: T, key: NestedTranslationKey<T>) => string;
};

const LanguageContext = createContext<LanguageContextType | undefined>(undefined);

type LanguageProviderProps = {
  children: ReactNode;
};

export function LanguageProvider({ children }: LanguageProviderProps) {
  const [language, setLanguageState] = useState<LanguageCode>('en'); // Default to English

  useEffect(() => {
    // Load saved language preference from localStorage if available
    const savedLanguage = localStorage.getItem('language') as LanguageCode | null;
    if (savedLanguage && ['en', 'pt', 'es', 'fr', 'zh'].includes(savedLanguage)) {
      setLanguageState(savedLanguage);
    } else {
      // Auto-detect from browser language
      const browserLang = navigator.language?.toLowerCase() || '';
      if (browserLang.startsWith('zh')) {
        setLanguageState('zh');
      } else if (browserLang.startsWith('pt')) {
        setLanguageState('pt');
      } else if (browserLang.startsWith('es')) {
        setLanguageState('es');
      } else if (browserLang.startsWith('fr')) {
        setLanguageState('fr');
      }
    }
  }, []);

  const setLanguage = (lang: LanguageCode) => {
    setLanguageState(lang);
    localStorage.setItem('language', lang);
  };

  // Translation function
  const t = <T extends TranslationKey>(section: T, key: NestedTranslationKey<T>): string => {
    const langTranslations = (translations as Record<string, Record<string, Record<string, string>>>)[language] ?? translations['en'];
    const sectionTranslations = langTranslations[section as string];
    return sectionTranslations?.[key as string] || `${String(section)}.${String(key)}`;
  };

  return (
    <LanguageContext.Provider value={{ language, setLanguage, t }}>
      {children}
    </LanguageContext.Provider>
  );
}

export function useLanguage() {
  const context = useContext(LanguageContext);
  if (context === undefined) {
    throw new Error('useLanguage must be used within a LanguageProvider');
  }
  return context;
} 