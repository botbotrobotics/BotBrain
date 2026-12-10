'use client';

import { useState, useEffect } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import {
  Moon,
  Sun,
  Bell,
  Gamepad2,
  Navigation2,
  Maximize,
  Minimize,
  Globe,
  ChevronDown,
  Check,
} from 'lucide-react';
import { useNotifications } from '@/contexts/NotificationsContext';
import { useHeader } from '@/contexts/HeaderContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { languageNames, LanguageCode } from '@/utils/translations';
import toggleFullscreen from '@/utils/toggle-fullscreen';
import { ToggleTile } from '@/components/command-center/ToggleTile';

interface ControlCenterTogglesProps {
  onOpenNotifications: () => void;
}

export default function ControlCenterToggles({
  onOpenNotifications,
}: ControlCenterTogglesProps) {
  const { joystickEnabled, setJoystickEnabled, joystickXZOnly, setJoystickXZOnly } =
    useHeader();
  const { state: notificationsState } = useNotifications();
  const { language, setLanguage, t } = useLanguage();

  const [darkMode, setDarkMode] = useState(false);
  const [isFullscreen, setIsFullscreen] = useState(false);
  const [gamepadConnected, setGamepadConnected] = useState(false);
  const [languageExpanded, setLanguageExpanded] = useState(false);

  useEffect(() => {
    const read = () => setDarkMode(document.documentElement.classList.contains('dark'));
    read();
    const observer = new MutationObserver(read);
    observer.observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['class'],
    });
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const read = () => setIsFullscreen(Boolean(document.fullscreenElement));
    read();
    document.addEventListener('fullscreenchange', read);
    return () => document.removeEventListener('fullscreenchange', read);
  }, []);

  useEffect(() => {
    const check = () => {
      const pads = navigator.getGamepads();
      setGamepadConnected(pads.some((p) => p !== null));
    };
    check();
    const onConnect = () => setGamepadConnected(true);
    const onDisconnect = () => setTimeout(check, 100);
    window.addEventListener('gamepadconnected', onConnect);
    window.addEventListener('gamepaddisconnected', onDisconnect);
    const interval = setInterval(check, 1000);
    return () => {
      window.removeEventListener('gamepadconnected', onConnect);
      window.removeEventListener('gamepaddisconnected', onDisconnect);
      clearInterval(interval);
    };
  }, []);

  const unreadCount = notificationsState.notifications.filter((n) => !n.read).length;

  const toggleDark = () => {
    if (darkMode) document.documentElement.classList.remove('dark');
    else document.documentElement.classList.add('dark');
  };

  return (
    <div className="flex flex-col gap-2">
      <div className="grid grid-cols-2 gap-2">
        <ToggleTile
          onClick={onOpenNotifications}
          icon={<Bell className="w-5 h-5" />}
          label={t('sidebar', 'notifications')}
          sublabel={unreadCount > 0 ? `${unreadCount} unread` : 'All caught up'}
          badge={unreadCount}
        />

        <ToggleTile
          active={joystickEnabled}
          onClick={() => setJoystickEnabled(!joystickEnabled)}
          icon={<Gamepad2 className="w-5 h-5" />}
          label={t('sidebar', 'joystick')}
          sublabel={gamepadConnected ? 'Gamepad connected' : 'On-screen only'}
          dot={gamepadConnected ? 'green' : 'red'}
        />

        <ToggleTile
          active={isFullscreen}
          onClick={toggleFullscreen}
          icon={isFullscreen ? <Minimize className="w-5 h-5" /> : <Maximize className="w-5 h-5" />}
          label={t('sidebar', 'fullScreen')}
          sublabel={isFullscreen ? 'Exit fullscreen' : 'Enter fullscreen'}
        />

        <ToggleTile
          active={joystickXZOnly}
          onClick={() => setJoystickXZOnly(!joystickXZOnly)}
          icon={<Navigation2 className="w-5 h-5" />}
          label={t('sidebar', 'joystickXZOnly')}
          sublabel={joystickXZOnly ? 'Linear X + angular Z' : 'All axes'}
        />

        <ToggleTile
          active={darkMode}
          onClick={toggleDark}
          icon={darkMode ? <Moon className="w-5 h-5" /> : <Sun className="w-5 h-5" />}
          label={darkMode ? t('sidebar', 'darkMode') : t('sidebar', 'lightMode')}
          sublabel={darkMode ? 'Tap for light' : 'Tap for dark'}
        />
      </div>

      <div className="rounded-2xl bg-white/70 dark:bg-white/5 border border-gray-200 dark:border-white/10 overflow-hidden">
        <button
          onClick={() => setLanguageExpanded((v) => !v)}
          className="w-full flex items-center gap-3 px-4 py-3 text-left"
          aria-expanded={languageExpanded}
        >
          <span className="flex items-center justify-center w-10 h-10 rounded-xl bg-purple-50 dark:bg-purple-500/15 text-purple-600 dark:text-purple-300 flex-shrink-0">
            <Globe className="w-5 h-5" />
          </span>
          <span className="flex-1 min-w-0">
            <span className="block text-sm font-semibold text-gray-900 dark:text-white leading-tight">
              {t('sidebar', 'language')}
            </span>
            <span className="block text-[11px] leading-tight mt-0.5 text-gray-500 dark:text-white/55">
              {languageNames[language]}
            </span>
          </span>
          <span className="text-xs font-semibold text-purple-600 dark:text-purple-300 tracking-wide mr-1">
            {language.toUpperCase()}
          </span>
          <ChevronDown
            className={`w-4 h-4 text-gray-400 dark:text-white/60 transition-transform ${
              languageExpanded ? 'rotate-180' : ''
            }`}
          />
        </button>

        <AnimatePresence initial={false}>
          {languageExpanded && (
            <motion.div
              key="langlist"
              initial={{ height: 0, opacity: 0 }}
              animate={{ height: 'auto', opacity: 1 }}
              exit={{ height: 0, opacity: 0 }}
              transition={{ duration: 0.22, ease: 'easeOut' }}
              className="overflow-hidden border-t border-gray-200 dark:border-white/10"
            >
              <div className="divide-y divide-gray-100 dark:divide-white/5">
                {(Object.keys(languageNames) as LanguageCode[]).map((code) => {
                  const isCurrent = language === code;
                  return (
                    <button
                      key={code}
                      onClick={() => {
                        setLanguage(code);
                        setLanguageExpanded(false);
                      }}
                      className={`w-full flex items-center gap-3 px-4 py-2.5 text-left transition-colors ${
                        isCurrent
                          ? 'bg-purple-50 dark:bg-purple-500/10'
                          : 'hover:bg-gray-50 dark:hover:bg-white/5'
                      }`}
                    >
                      <span className="font-mono font-semibold text-xs w-8 text-purple-600 dark:text-purple-300">
                        {code.toUpperCase()}
                      </span>
                      <span className="flex-1 text-sm text-gray-900 dark:text-white">
                        {languageNames[code]}
                      </span>
                      {isCurrent && (
                        <Check className="w-4 h-4 text-purple-600 dark:text-purple-300" />
                      )}
                    </button>
                  );
                })}
              </div>
            </motion.div>
          )}
        </AnimatePresence>
      </div>
    </div>
  );
}
