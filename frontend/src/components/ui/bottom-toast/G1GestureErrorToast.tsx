'use client';

import React, { useEffect, useRef, useState } from 'react';
import { AlertCircle } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import {
  cancelGesture,
  G1GestureError,
  useG1GestureState,
} from '@/hooks/ros/useG1Gestures';
import { BottomToast } from './BottomToast';

const AUTO_HIDE_MS = 5000;

/**
 * Shows the robot's message when a G1 arm gesture fails (e.g. "Failed to
 * execute arm action" when the G1 isn't walking), wherever the gesture was
 * started from. The failure also goes to the notifications panel.
 */
export function G1GestureErrorToast() {
  const { t } = useLanguage();
  const { dispatch } = useNotifications();
  const { connection } = useRobotConnection();
  const { lastError } = useG1GestureState();
  const [shown, setShown] = useState<G1GestureError | null>(null);
  const [isOpen, setIsOpen] = useState(false);
  // Errors from before this mounted were already handled (or are stale)
  const seenAtRef = useRef(lastError?.at ?? 0);

  // The service never answers once the connection drops, so release the
  // buttons instead of waiting for the timeout
  useEffect(() => {
    if (!connection.online) cancelGesture();
  }, [connection.online]);

  useEffect(() => {
    if (!lastError || lastError.at === seenAtRef.current) return;
    seenAtRef.current = lastError.at;
    setShown(lastError);
    setIsOpen(true);
    dispatch({
      type: 'ADD_NOTIFICATION',
      payload: {
        type: 'error',
        title: `${t('actionButtons', 'gestureFailed')}: ${t('actionButtons', lastError.action)}`,
        message: lastError.message,
      },
    });
    // `t` and `dispatch` are not stable; only a new error should notify
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [lastError]);

  useEffect(() => {
    if (!isOpen) return;
    const timer = setTimeout(() => setIsOpen(false), AUTO_HIDE_MS);
    return () => clearTimeout(timer);
  }, [isOpen, shown]);

  return (
    <BottomToast isOpen={isOpen} onClose={() => setIsOpen(false)} variant="error">
      {shown && (
        <div className="flex items-start gap-3">
          <AlertCircle className="w-5 h-5 text-red-500 flex-shrink-0" />
          <div className="flex-1 min-w-0">
            <div className="font-medium text-gray-900 dark:text-white truncate">
              {t('actionButtons', 'gestureFailed')}: {t('actionButtons', shown.action)}
            </div>
            <div className="text-xs text-gray-600 dark:text-gray-400 mt-0.5">
              {shown.message}
            </div>
          </div>
        </div>
      )}
    </BottomToast>
  );
}
