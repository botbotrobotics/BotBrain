'use client';

import { useEffect, useState } from 'react';
import { AnimatePresence, motion } from 'framer-motion';
import { Zap } from 'lucide-react';
import ColorPicker from '@/components/color-picker';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { useSpeedMode } from '@/contexts/SpeedModeContext';
import { useTheme } from '@/contexts/ThemeContext';
import {
  SpeedMode,
  SPEED_MODE_MULTIPLIERS,
  SPEED_MODE_LABELS,
  SPEED_MODE_DESCRIPTIONS,
  DEFAULT_SPEED_MODE,
} from '@/types/speed-mode';

/**
 * Appearance (theme colour, logo visibility) and Speed & Control (movement
 * speed cap) settings.
 *
 * These used to live on the profile page, which this edition does not have —
 * they are per-install preferences rather than per-account ones, so they moved
 * to Settings. Persisted to `user_profiles` for the local user, the same row
 * the header reads its branding preference from.
 *
 * Saving happens on change rather than behind a Save button: there is no form
 * to submit here, and the theme colour applies live.
 */
export default function AppearanceAndControl() {
  const { supabase, user } = useSupabase();
  const { setSpeedMode: setGlobalSpeedMode, reloadSpeedMode } = useSpeedMode();
  const { setThemeColor: setGlobalThemeColor } = useTheme();

  const [themeColor, setThemeColor] = useState<string | null>(null);
  const [hideBranding, setHideBranding] = useState(false);
  const [speedMode, setSpeedMode] = useState<SpeedMode>(DEFAULT_SPEED_MODE);
  const [showInsaneConfirmation, setShowInsaneConfirmation] = useState(false);
  const [loaded, setLoaded] = useState(false);

  // Load the current values.
  useEffect(() => {
    if (!supabase || !user) return;

    (async () => {
      // Cast for the same reason the rest of the app does: the generated
      // Database type makes a column-list select infer as `never`.
      const { data } = (await supabase
        .from('user_profiles')
        .select('theme_color, hide_branding, speed_mode')
        .eq('user_id', user.id)
        .maybeSingle()) as {
        data: {
          theme_color: string | null;
          hide_branding: boolean | null;
          speed_mode: string | null;
        } | null;
      };

      if (data) {
        setThemeColor(data.theme_color);
        setHideBranding(data.hide_branding ?? false);
        setSpeedMode((data.speed_mode as SpeedMode) || DEFAULT_SPEED_MODE);
      }
      setLoaded(true);
    })();
  }, [supabase, user]);

  /**
   * Upserts one field. An upsert rather than an update because a fresh install
   * may have no profile row yet — the schema seeds one, but a database created
   * before that seed existed would not have it, and silently saving nothing is
   * worse than creating the row.
   */
  const persist = async (fields: Record<string, unknown>) => {
    if (!supabase || !user) return;
    await (supabase.from('user_profiles') as any).upsert(
      { user_id: user.id, ...fields },
      { onConflict: 'user_id' },
    );
    // The header keeps its own cached copy of the profile and only fetches on
    // mount — it stays mounted while navigating, so a write alone would not
    // reach it until a full reload. This tells it to refetch.
    window.dispatchEvent(new Event('botbrain:profile-updated'));
  };

  const handleThemeColorChange = (color: string | null) => {
    setThemeColor(color);
    // ThemeContext also only reads the profile on mount, but it exposes a
    // setter, so apply live rather than waiting for a refetch.
    setGlobalThemeColor(color);
    persist({ theme_color: color });
  };

  const handleHideBrandingChange = (hide: boolean) => {
    setHideBranding(hide);
    persist({ hide_branding: hide });
  };

  const applySpeedMode = (mode: SpeedMode) => {
    setSpeedMode(mode);
    persist({ speed_mode: mode }).then(() => {
      setGlobalSpeedMode(mode);
      reloadSpeedMode();
    });
  };

  const handleSpeedModeChange = (mode: SpeedMode) => {
    // Insane removes the speed cap, so make the user confirm it.
    if (mode === 'insane') {
      setShowInsaneConfirmation(true);
    } else {
      applySpeedMode(mode);
    }
  };

  return (
    <>
      {/* Appearance */}
      <div className="bg-white dark:bg-botbot-darker rounded-xl shadow-sm border border-gray-200 dark:border-botbot-dark p-6">
        <h2 className="text-lg font-semibold text-gray-800 dark:text-white mb-6">
          Appearance
        </h2>

        <div className="space-y-6">
          <ColorPicker value={themeColor} onChange={handleThemeColorChange} />

          <div className="space-y-2">
            <label className="block text-sm font-medium text-gray-700 dark:text-gray-300 mb-3">
              Branding Options
            </label>
            <div className="flex items-center justify-between p-4 bg-gray-50 dark:bg-botbot-dark/50 rounded-lg">
              <div className="flex-1 mr-4">
                <p className="text-sm font-medium text-gray-700 dark:text-gray-200">
                  Hide BotBot Logo
                </p>
                <p className="text-xs text-gray-500 dark:text-gray-400 mt-1">
                  Remove the BotBot logo from the navigation bar
                </p>
              </div>
              <button
                type="button"
                disabled={!loaded}
                onClick={() => handleHideBrandingChange(!hideBranding)}
                className={`relative inline-flex h-6 w-11 items-center rounded-full transition-colors focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-accent focus:ring-offset-2 disabled:opacity-50 ${
                  hideBranding
                    ? 'bg-primary dark:bg-botbot-accent'
                    : 'bg-gray-200 dark:bg-botbot-darker'
                }`}
              >
                <span
                  className={`inline-block h-4 w-4 transform rounded-full bg-white transition-transform ${
                    hideBranding ? 'translate-x-6' : 'translate-x-1'
                  }`}
                />
              </button>
            </div>
          </div>
        </div>
      </div>

      {/* Speed & Control */}
      <div className="bg-white dark:bg-botbot-darker rounded-xl shadow-sm border border-gray-200 dark:border-botbot-dark p-6">
        <h2 className="text-lg font-semibold text-gray-800 dark:text-white mb-6">
          Speed &amp; Control
        </h2>

        <div className="space-y-4">
          <label className="block text-sm font-medium text-gray-700 dark:text-gray-300">
            Movement Speed
          </label>
          <div className="grid grid-cols-1 sm:grid-cols-3 gap-3">
            {(Object.keys(SPEED_MODE_LABELS) as SpeedMode[]).map((mode) => {
              const active = speedMode === mode;
              return (
                <button
                  key={mode}
                  type="button"
                  disabled={!loaded}
                  onClick={() => handleSpeedModeChange(mode)}
                  className={`p-4 rounded-lg border-2 text-left transition-all disabled:opacity-50 ${
                    active
                      ? mode === 'insane'
                        ? 'border-red-500 bg-red-50 dark:bg-red-900/20'
                        : 'border-primary dark:border-botbot-accent bg-primary/5 dark:bg-botbot-accent/10'
                      : 'border-gray-200 dark:border-botbot-dark hover:border-gray-300 dark:hover:border-gray-600'
                  }`}
                >
                  <div className="flex items-center justify-between mb-1">
                    <span
                      className={`text-sm font-semibold ${
                        active && mode === 'insane'
                          ? 'text-red-600 dark:text-red-400'
                          : 'text-gray-800 dark:text-white'
                      }`}
                    >
                      {SPEED_MODE_LABELS[mode]}
                    </span>
                    <span className="text-xs font-mono text-gray-500 dark:text-gray-400">
                      {Math.round(SPEED_MODE_MULTIPLIERS[mode] * 100)}%
                    </span>
                  </div>
                  <p className="text-xs text-gray-500 dark:text-gray-400">
                    {SPEED_MODE_DESCRIPTIONS[mode]}
                  </p>
                </button>
              );
            })}
          </div>
          <p className="text-xs text-gray-500 dark:text-gray-400">
            Caps the velocity sent to the robot. Applies to the joysticks,
            keyboard and gamepad.
          </p>
        </div>
      </div>

      {/* Insane mode confirmation */}
      <AnimatePresence>
        {showInsaneConfirmation && (
          <motion.div
            initial={{ opacity: 0 }}
            animate={{ opacity: 1 }}
            exit={{ opacity: 0 }}
            className="fixed inset-0 z-[100] flex items-center justify-center bg-black/50"
            onClick={() => setShowInsaneConfirmation(false)}
          >
            <motion.div
              initial={{ opacity: 0, scale: 0.95 }}
              animate={{ opacity: 1, scale: 1 }}
              exit={{ opacity: 0, scale: 0.95 }}
              transition={{ type: 'spring', damping: 25, stiffness: 300 }}
              className="bg-white dark:bg-botbot-dark shadow-lg rounded-lg p-6 min-w-[300px] max-w-[400px] mx-4"
              onClick={(e) => e.stopPropagation()}
            >
              <div className="flex justify-center mb-4">
                <div className="p-3 rounded-full bg-red-100 dark:bg-red-900/30">
                  <Zap className="w-6 h-6 text-red-600 dark:text-red-400" />
                </div>
              </div>
              <h2 className="text-lg font-semibold text-center text-gray-900 dark:text-white mb-2">
                Enable Insane Mode?
              </h2>
              <p className="text-sm text-center text-gray-600 dark:text-gray-300 mb-6">
                This removes the speed cap and sends full velocity to the robot.
                Make sure you have clear space around it.
              </p>
              <div className="flex gap-3">
                <button
                  type="button"
                  onClick={() => setShowInsaneConfirmation(false)}
                  className="flex-1 px-4 py-2 rounded-md border border-gray-300 dark:border-botbot-darker text-sm font-medium text-gray-700 dark:text-gray-200 hover:bg-gray-50 dark:hover:bg-botbot-darker"
                >
                  Cancel
                </button>
                <button
                  type="button"
                  onClick={() => {
                    setShowInsaneConfirmation(false);
                    applySpeedMode('insane');
                  }}
                  className="flex-1 px-4 py-2 rounded-md bg-red-600 text-sm font-medium text-white hover:bg-red-700"
                >
                  Enable
                </button>
              </div>
            </motion.div>
          </motion.div>
        )}
      </AnimatePresence>
    </>
  );
}
