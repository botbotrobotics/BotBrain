'use client';

import { useEffect, useState } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import {
  Bell,
  Gamepad2,
  Navigation2,
  Maximize,
  Minimize,
  Moon,
  Sun,
  Globe,
  ChevronDown,
  Check,
  X,
} from 'lucide-react';
import { useHeader } from '@/contexts/HeaderContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import { languageNames, LanguageCode } from '@/utils/translations';
import toggleFullscreen from '@/utils/toggle-fullscreen';
import { ToggleTile } from './ToggleTile';

interface ExtrasPanelProps {
  open: boolean;
  onClose: () => void;
  onOpenNotifications: () => void;
}

// Where the panel sits. `left` or `right` (one of them); `caret` says which
// side its pointer goes on, or null when it opens beside the tabs side bar.
interface PanelAnchor {
  top: number;
  left?: number;
  right?: number;
  caret: 'left' | 'right' | null;
}

const DEFAULT_ANCHOR: PanelAnchor = { top: 78, right: 16, caret: 'right' };
// Rough panel height, to keep it on screen when it opens beside the side bar
const PANEL_HEIGHT_ESTIMATE = 440;

export function ExtrasPanel({ open, onClose, onOpenNotifications }: ExtrasPanelProps) {
  const { joystickEnabled, setJoystickEnabled, joystickXZOnly, setJoystickXZOnly, extrasAnchor } =
    useHeader();
  const { state: notificationsState } = useNotifications();
  const { language, setLanguage, t } = useLanguage();

  const [darkMode, setDarkMode] = useState(false);
  const [isFullscreen, setIsFullscreen] = useState(false);
  const [gamepadConnected, setGamepadConnected] = useState(false);
  const [languageExpanded, setLanguageExpanded] = useState(false);
  const [anchor, setAnchor] = useState<PanelAnchor | null>(null);

  // Opens next to whatever opened it: a header tab, the ☰ tabs menu button
  // or the pinned tabs side bar (see ExtrasAnchor)
  useEffect(() => {
    if (!open) return;
    const measure = () => {
      const trigger =
        document.querySelector(`[data-extras-trigger="${extrasAnchor}"]`) ??
        document.querySelector('[data-extras-trigger]');
      if (!(trigger instanceof HTMLElement)) {
        setAnchor(DEFAULT_ANCHOR);
        return;
      }
      const rect = trigger.getBoundingClientRect();
      if (trigger.dataset.extrasTrigger === 'side') {
        const sideBar = trigger.closest('aside')?.getBoundingClientRect() ?? rect;
        setAnchor({
          top: Math.max(8, Math.min(rect.top - 16, window.innerHeight - PANEL_HEIGHT_ESTIMATE)),
          left: sideBar.right + 10,
          caret: null,
        });
        return;
      }
      if (rect.left + rect.width / 2 < window.innerWidth / 2) {
        setAnchor({ top: rect.bottom + 10, left: Math.max(8, rect.left), caret: 'left' });
        return;
      }
      setAnchor({
        top: rect.bottom + 10,
        right: Math.max(8, window.innerWidth - rect.right),
        caret: 'right',
      });
    };
    measure();
    window.addEventListener('resize', measure);
    window.addEventListener('scroll', measure, true);
    return () => {
      window.removeEventListener('resize', measure);
      window.removeEventListener('scroll', measure, true);
    };
  }, [open, extrasAnchor]);

  const placement = anchor ?? DEFAULT_ANCHOR;
  const fromLeft = placement.left !== undefined;

  useEffect(() => {
    const read = () =>
      setDarkMode(document.documentElement.classList.contains('dark'));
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

  useEffect(() => {
    if (!open) return;
    const onEscape = (event: KeyboardEvent) => {
      if (event.key === 'Escape') onClose();
    };
    document.addEventListener('keydown', onEscape);
    return () => document.removeEventListener('keydown', onEscape);
  }, [open, onClose]);

  const unreadCount = notificationsState.notifications.filter(
    (n) => !n.read
  ).length;

  const toggleDark = () => {
    if (darkMode) document.documentElement.classList.remove('dark');
    else document.documentElement.classList.add('dark');
  };

  return (
    <AnimatePresence>
      {open && (
        <>
          <div
            onClick={onClose}
            aria-hidden
            className="fixed inset-0 z-[94]"
          />

          <motion.div
            initial={{ opacity: 0, y: -12, scale: 0.96 }}
            animate={{ opacity: 1, y: 0, scale: 1 }}
            exit={{ opacity: 0, y: -12, scale: 0.96, transition: { duration: 0.15 } }}
            transition={{ type: 'spring', damping: 30, stiffness: 360 }}
            style={{
              top: placement.top,
              ...(fromLeft ? { left: placement.left } : { right: placement.right }),
              transformOrigin: fromLeft ? 'top left' : 'top right',
            }}
            className="fixed z-[95] w-[420px]
              rounded-3xl isolate
              shadow-[0_24px_60px_-12px_rgba(130,29,183,0.35),0_4px_24px_rgba(0,0,0,0.3)]"
          >
            {/* Caret pointing up at the button that opened it */}
            {placement.caret && (
              <div
                aria-hidden
                className={`absolute -top-1.5 ${placement.caret === 'left' ? 'left-4' : 'right-6'} w-3 h-3 rotate-45 z-10
                  bg-white/85 dark:bg-[#2d1a45]
                  border-l border-t border-gray-200 dark:border-white/15
                  backdrop-blur-2xl backdrop-saturate-150`}
              />
            )}
        <div
          aria-hidden
          className="absolute inset-0 -z-20 rounded-3xl
            bg-white/85 dark:bg-[linear-gradient(180deg,rgba(138,43,226,0.22)_0%,rgba(45,26,69,0.88)_35%,rgba(15,9,25,0.96)_100%)]
            backdrop-blur-2xl backdrop-saturate-150"
        />
        <div
          aria-hidden
          className="pointer-events-none absolute -z-10 -top-20 -left-12 w-56 h-56 rounded-full
            bg-[radial-gradient(circle,rgba(186,85,255,0.15)_0%,transparent_70%)]
            dark:bg-[radial-gradient(circle,rgba(186,85,255,0.45)_0%,transparent_70%)]
            blur-2xl"
        />
        <div
          aria-hidden
          className="pointer-events-none absolute inset-x-0 top-0 h-px rounded-t-3xl
            bg-gradient-to-r from-transparent via-black/10 dark:via-white/40 to-transparent"
        />
        <div
          aria-hidden
          className="pointer-events-none absolute inset-0 rounded-3xl border border-gray-200 dark:border-white/15"
        />

        <div className="relative p-4 flex flex-col gap-3 max-h-[calc(100vh-120px)] overflow-y-auto rounded-3xl">
          <div className="flex items-center justify-between px-1">
            <span className="text-[10px] font-semibold uppercase tracking-[0.18em] text-gray-500 dark:text-white/55">
              Extras
            </span>
            <button
              onClick={onClose}
              aria-label="Close extras"
              className="w-7 h-7 flex items-center justify-center rounded-lg text-gray-500 dark:text-white/60 hover:bg-gray-200/60 dark:hover:bg-white/10 transition-colors"
            >
              <X className="w-4 h-4" />
            </button>
          </div>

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
              icon={
                isFullscreen ? (
                  <Minimize className="w-5 h-5" />
                ) : (
                  <Maximize className="w-5 h-5" />
                )
              }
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
              icon={
                darkMode ? (
                  <Moon className="w-5 h-5" />
                ) : (
                  <Sun className="w-5 h-5" />
                )
              }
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
          </motion.div>
        </>
      )}
    </AnimatePresence>
  );
}
