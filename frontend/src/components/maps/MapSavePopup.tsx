'use client';

import { useEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { AlertCircle, CheckCircle2, Clock, Loader2 } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
import type { MapSaveStatus } from '@/hooks/useMapSave';

const SAVED_AUTO_CLOSE_MS = 2500;

interface MapSavePopupProps {
  status: MapSaveStatus;
  mapName: string;
  /** Why the save failed, shown when status is 'error'. */
  error: string | null;
  /** When the save started (epoch ms), for the elapsed counter. */
  startedAt: number | null;
  /** Closes a settled popup ('saved' / 'error'). */
  onClose: () => void;
  onRetry: () => void;
}

const formatElapsed = (seconds: number) => {
  const mins = Math.floor(seconds / 60);
  const secs = seconds % 60;
  return mins > 0 ? `${mins}m ${secs}s` : `${secs}s`;
};

/**
 * Blocking popup for "Stop Mapping". While the robot saves, it covers the whole
 * app and can't be dismissed, so the user can neither press Stop again nor
 * navigate away mid-save. On success it closes by itself; on failure it shows
 * the robot's message and offers a retry.
 */
export function MapSavePopup({ status, mapName, error, startedAt, onClose, onRetry }: MapSavePopupProps) {
  const { t } = useLanguage();
  const [now, setNow] = useState(() => Date.now());
  // Callers pass inline handlers; a ref keeps the auto-close timer from
  // restarting on every parent render.
  const onCloseRef = useRef(onClose);
  useEffect(() => {
    onCloseRef.current = onClose;
  });

  const isSaving = status === 'saving';

  useEffect(() => {
    if (!isSaving) return;
    setNow(Date.now());
    const interval = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(interval);
  }, [isSaving]);

  useEffect(() => {
    if (status !== 'saved') return;
    const timer = setTimeout(() => onCloseRef.current(), SAVED_AUTO_CLOSE_MS);
    return () => clearTimeout(timer);
  }, [status]);

  useEffect(() => {
    if (status !== 'saved' && status !== 'error') return;
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.key === 'Escape') onCloseRef.current();
    };
    document.addEventListener('keydown', onKeyDown);
    return () => document.removeEventListener('keydown', onKeyDown);
  }, [status]);

  if (status === 'idle' || typeof document === 'undefined') return null;

  const elapsed = startedAt ? Math.max(0, Math.floor((now - startedAt) / 1000)) : 0;
  const secondaryButton =
    'px-4 py-2 rounded-lg text-sm font-medium text-gray-700 dark:text-gray-200 bg-gray-100 dark:bg-botbot-darkest hover:bg-gray-200 dark:hover:bg-botbot-darker transition-colors';

  return createPortal(
    // Above every other layer, including the z-[9999] joysticks and the
    // z-[10000] mobile overlays: nothing may be clickable while the map saves.
    <div className="fixed inset-0 z-[10001] flex items-center justify-center p-4 bg-black/50 backdrop-blur-[2px] animate-in fade-in duration-200">
      <div
        role="alertdialog"
        aria-modal="true"
        aria-busy={isSaving}
        aria-labelledby="map-save-popup-title"
        aria-describedby="map-save-popup-message"
        className="w-full max-w-sm bg-white dark:bg-botbot-dark rounded-2xl shadow-2xl border border-gray-200 dark:border-gray-700 p-6 text-center animate-in fade-in zoom-in-95 duration-200"
      >
        <div className="flex justify-center mb-4">
          {isSaving ? (
            <div className="w-14 h-14 rounded-full bg-[#9a89ff]/15 flex items-center justify-center">
              <Loader2 className="w-7 h-7 text-[#9a89ff] animate-spin" />
            </div>
          ) : status === 'saved' ? (
            <div className="w-14 h-14 rounded-full bg-[#4ade80]/15 flex items-center justify-center">
              <CheckCircle2 className="w-7 h-7 text-[#4ade80]" />
            </div>
          ) : (
            <div className="w-14 h-14 rounded-full bg-red-500/15 flex items-center justify-center">
              <AlertCircle className="w-7 h-7 text-red-500" />
            </div>
          )}
        </div>

        <h3 id="map-save-popup-title" className="text-base font-semibold text-gray-900 dark:text-white break-words">
          {isSaving
            ? t('mapsPage', 'savingMapTitle').replace('{name}', mapName)
            : status === 'saved'
              ? t('mapsPage', 'mapSavedTitle')
              : t('mapsPage', 'mapSaveFailedTitle')}
        </h3>

        <div id="map-save-popup-message" className="mt-1.5 text-sm text-gray-500 dark:text-gray-400">
          {isSaving ? (
            <>
              {t('mapsPage', 'savingMapHint')}
              <div className="mt-3 inline-flex items-center gap-1.5 font-mono text-gray-600 dark:text-gray-300">
                <Clock className="w-3.5 h-3.5" />
                <span>{formatElapsed(elapsed)}</span>
              </div>
            </>
          ) : status === 'saved' ? (
            t('mapsPage', 'mapSavedMessage').replace('{name}', mapName)
          ) : (
            <>
              {error && (
                <div className="p-2 bg-red-50 dark:bg-red-900/20 rounded-lg text-red-700 dark:text-red-400 text-xs text-left break-words">
                  {error}
                </div>
              )}
              <div className="mt-2">{t('mapsPage', 'mapSaveRetryHint')}</div>
            </>
          )}
        </div>

        {status === 'saved' && (
          <div className="mt-5 flex justify-center">
            <button autoFocus onClick={onClose} className={secondaryButton}>
              {t('mapsPage', 'mapSaveOk')}
            </button>
          </div>
        )}
        {status === 'error' && (
          <div className="mt-5 flex justify-center gap-2">
            <button onClick={onClose} className={secondaryButton}>
              {t('mapsPage', 'mapSaveClose')}
            </button>
            <button
              autoFocus
              onClick={onRetry}
              className="px-4 py-2 rounded-lg text-sm font-medium bg-red-500 hover:bg-red-600 text-white transition-colors"
            >
              {t('mapsPage', 'mapSaveTryAgain')}
            </button>
          </div>
        )}
      </div>
    </div>,
    document.body
  );
}
