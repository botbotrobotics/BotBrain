'use client';

import { useEffect } from 'react';
import { motion } from 'framer-motion';
import NavButtonEnhanced from './ui/nav-button-enhanced';
import { useHeader } from '../contexts/HeaderContext';
import useWindowWidth from '@/hooks/useWindowWidth';
import { JoysticksWrapper } from './ui/JoysticksWrapper';
import { useRouter } from 'next/navigation';
import MobileControlCenter from './mobile-control-center/MobileControlCenter';
import useNavEntries, { NAV_PREFETCH_ROUTES, NavEntry } from '@/hooks/useNavEntries';
import { useNavPreferences } from '@/contexts/NavPreferencesContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { TAB_LAYOUT_TRANSITION } from './nav/TabsMenu';
import { cn } from '@/utils/cn';

/**
 * Center of the header. On desktop it shows only the user's favourite tabs;
 * every tab is in the ☰ menu (TabsMenu) at the left of the header. Below xl
 * it is the mobile control center button instead.
 */
export default function NavMenu() {
  const { joystickEnabled, navMenuCollapsed, updateNavMenuCollapsed } = useHeader();
  const { entries, isActive, activate } = useNavEntries();
  const { favorites, editingTabs, draggingTab } = useNavPreferences();
  const { t } = useLanguage();
  const collapsibleBreakpoint = 1280; // Changed to xl breakpoint for tablets to use mobile
  const router = useRouter();

  // Warm the router cache for top-nav targets so a click doesn't fetch the
  // route cold (prefetch is a no-op in dev; production only).
  useEffect(() => {
    NAV_PREFETCH_ROUTES.forEach((path) => router.prefetch(path));
  }, [router]);

  const desktopNavClasses = navMenuCollapsed ? 'hidden' : 'hidden xl:flex items-center gap-3';
  const mobileNavClasses = navMenuCollapsed ? 'relative xl:hidden' : 'hidden';

  // Favourites the build and robot offer, in the order the user arranged them
  // in the ☰ menu
  const favoriteEntries = favorites
    .map((key) => entries.find((entry) => entry.key === key))
    .filter((entry): entry is NavEntry => Boolean(entry));

  const width = useWindowWidth();

  // Atualiza o estado do header conforme a largura da janela do navegador
  useEffect(() => {
    const collapsed = width < collapsibleBreakpoint;
    updateNavMenuCollapsed(collapsed);
  }, [width, updateNavMenuCollapsed, collapsibleBreakpoint]);

  return (
    <nav className="flex flex-row justify-end">
      {/* Desktop Version: visible from xl breakpoint only */}
      <div
        className={cn(
          desktopNavClasses,
          'rounded-xl transition-colors',
          // While the ☰ menu is in edit mode, outlined to show they follow it
          editingTabs &&
            'outline-dashed outline-2 outline-offset-4 outline-purple-300 dark:outline-purple-500/60 bg-purple-50/60 dark:bg-purple-900/10'
        )}
      >
        {favoriteEntries.length > 0 ? (
          favoriteEntries.map((entry) => (
            <motion.div
              key={entry.key}
              // Glide to the new place when the favourites are reordered
              layout="position"
              transition={TAB_LAYOUT_TRANSITION}
              // The Extras panel opens under this tab when opened from it
              data-extras-trigger={entry.kind === 'panel' ? 'header' : undefined}
              className={cn(
                'rounded-lg',
                // The tab being dragged in the ☰ menu
                entry.key === draggingTab && 'bg-purple-100 ring-2 ring-purple-300 dark:bg-purple-800/40 dark:ring-purple-500'
              )}
            >
              <NavButtonEnhanced
                name={entry.action.label}
                icon={entry.icon || entry.action.icon}
                onClick={() => activate(entry, 'header')}
                size={entry.action.iconDefaultSize || 20}
                isActive={isActive(entry)}
              />
            </motion.div>
          ))
        ) : (
          // Same height as a tab, so the header (and the pages sized from it)
          // doesn't shrink
          <div className="h-14 flex items-center px-3 text-xs text-gray-400 dark:text-gray-500">
            {t('nav', 'favoritesEmpty')}
          </div>
        )}
      </div>

      {/* Mobile Version: Control Center sheet */}
      <div className={mobileNavClasses}>
        <MobileControlCenter navButtons={entries} isActive={isActive} />
      </div>

      <JoysticksWrapper enabled={joystickEnabled} />
    </nav>
  );
}
