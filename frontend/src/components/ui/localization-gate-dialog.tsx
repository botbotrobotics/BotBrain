'use client';

import { useState } from 'react';
import { AlertTriangle } from 'lucide-react';
import Popup from '@/components/ui/popup';
import Checkbox from '@/components/ui/checkbox';
import { LocalizationBars } from '@/components/cockpit/LocalizationConfidenceIndicator';
import { useLocalizationGate } from '@/contexts/LocalizationGateContext';
import { useLanguage } from '@/contexts/LanguageContext';

/**
 * "Localization is not good" dialog shown by useConfirmNavigation() before a
 * user-started navigation. Its buttons resolve the caller's pending promise;
 * the checkbox silences the warning until the app is reloaded.
 */
export function LocalizationGateDialog() {
  const { isOpen, level, resolveGate } = useLocalizationGate();
  const { t } = useLanguage();
  const [dontShowAgain, setDontShowAgain] = useState(false);

  if (!level) return null;

  return (
    <Popup
      isOpen={isOpen}
      onClose={() => resolveGate(false, dontShowAgain)}
      title={t('localizationGate', 'title')}
      className="w-full max-w-md"
      // Above the z-[80]-z-[95] layers it can open from: fullscreen waypoints
      // map, mobile control-center sheet
      zIndexClassName="z-[100]"
    >
      <div className="flex flex-col gap-4 p-2">
        <div className="flex items-center gap-3">
          <div className="p-2 rounded-full bg-amber-100 dark:bg-amber-900/30 shrink-0">
            <AlertTriangle className="w-5 h-5 text-amber-600 dark:text-amber-400" />
          </div>
          <div className="flex items-center gap-2 text-sm text-gray-700 dark:text-gray-300">
            <LocalizationBars level={level} />
            <span>
              {t('localizationGate', 'currentLevel')}:{' '}
              <span className="font-medium">{t('localizationGate', level)}</span>
            </span>
          </div>
        </div>

        <p className="text-sm text-gray-700 dark:text-gray-300">
          {t('localizationGate', 'message')}
        </p>

        <p className="text-xs text-gray-600 dark:text-gray-400 bg-gray-100 dark:bg-gray-700/50 rounded-lg px-3 py-2">
          {t('localizationGate', 'tip')}
        </p>

        <Checkbox
          id="localization-gate-dont-show-again"
          checked={dontShowAgain}
          onChange={(e) => setDontShowAgain(e.target.checked)}
          label={t('localizationGate', 'dontShowAgain')}
          txtColor="text-gray-600 dark:text-gray-400"
          labelClassName="text-sm"
        />

        <div className="flex gap-3">
          <button
            onClick={() => resolveGate(false, dontShowAgain)}
            className="flex-1 py-2.5 px-4 rounded-lg border border-gray-300 dark:border-gray-600
                       text-gray-700 dark:text-gray-200 font-medium
                       hover:bg-gray-100 dark:hover:bg-botbot-darker
                       transition-colors focus:outline-none focus:ring-2 focus:ring-gray-300 dark:focus:ring-gray-600"
          >
            {t('localizationGate', 'cancel')}
          </button>
          <button
            onClick={() => resolveGate(true, dontShowAgain)}
            className="flex-1 py-2.5 px-4 rounded-lg
                       bg-amber-500 hover:bg-amber-600
                       text-white font-medium
                       transition-colors focus:outline-none focus:ring-2 focus:ring-amber-400"
          >
            {t('localizationGate', 'continue')}
          </button>
        </div>
      </div>
    </Popup>
  );
}
