'use client';

import React, { useState, useEffect } from 'react';
import { Menu, X } from 'lucide-react';
import ControlCenterSheet from './ControlCenterSheet';
import ControlCenterConnection from './ControlCenterConnection';
import ControlCenterNavGrid from './ControlCenterNavGrid';
import ControlCenterToggles from './ControlCenterToggles';
import { NotificationsPanel } from '@/components/ui/notifications';
import type { NavEntry } from '@/hooks/useNavEntries';

interface MobileControlCenterProps {
  navButtons: NavEntry[];
  isActive: (entry: NavEntry) => boolean;
}

export default function MobileControlCenter({
  navButtons,
  isActive,
}: MobileControlCenterProps) {
  const [open, setOpen] = useState(false);
  const [showNotifications, setShowNotifications] = useState(false);

  // Extras has its own toggle in Quick Actions
  const pageEntries = navButtons.filter((e) => e.kind === 'page');
  const iconMap = Object.fromEntries(pageEntries.map((e) => [e.key, e.icon]));
  const activeKeys = new Set(pageEntries.filter(isActive).map((e) => e.key));

  const handleSelectNav = (entry: { key: string; action: NavEntry['action'] }) => {
    setOpen(false);
    entry.action.action();
  };

  const handleOpenNotifications = () => {
    setOpen(false);
    setShowNotifications(true);
  };

  useEffect(() => {
    if (!showNotifications) return;
    const handler = (event: MouseEvent) => {
      const target = event.target as HTMLElement;
      if (!target.closest('[data-notifications-panel]')) {
        setShowNotifications(false);
      }
    };
    const onEscape = (event: KeyboardEvent) => {
      if (event.key === 'Escape') setShowNotifications(false);
    };
    document.addEventListener('mousedown', handler);
    document.addEventListener('keydown', onEscape);
    return () => {
      document.removeEventListener('mousedown', handler);
      document.removeEventListener('keydown', onEscape);
    };
  }, [showNotifications]);

  useEffect(() => {
    if (!showNotifications) return;
    const prev = document.body.style.overflow;
    document.body.style.overflow = 'hidden';
    return () => {
      document.body.style.overflow = prev;
    };
  }, [showNotifications]);

  return (
    <>
      <button
        onClick={() => setOpen((v) => !v)}
        className="p-2 rounded-lg text-gray-700 dark:text-white hover:bg-gray-100 dark:hover:bg-white/10 transition-colors focus:outline-none focus-visible:ring-2 focus-visible:ring-purple-500"
        aria-label="Open menu"
        aria-expanded={open}
        aria-controls="mobile-control-center-sheet"
      >
        {open ? <X size={24} /> : <Menu size={24} />}
      </button>

      <div id="mobile-control-center-sheet">
        <ControlCenterSheet open={open} onClose={() => setOpen(false)}>
          <div className="flex flex-col gap-4">
            <ControlCenterConnection onNavigate={() => setOpen(false)} />

            <section>
              <h3 className="px-1 pb-2 text-[11px] font-semibold uppercase tracking-[0.14em] text-gray-500 dark:text-white/50">
                Navigate
              </h3>
              <ControlCenterNavGrid
                entries={pageEntries}
                iconMap={iconMap}
                activeKeys={activeKeys}
                onSelect={handleSelectNav}
              />
            </section>

            <section>
              <h3 className="px-1 pb-2 text-[11px] font-semibold uppercase tracking-[0.14em] text-gray-500 dark:text-white/50">
                Quick Actions
              </h3>
              <ControlCenterToggles onOpenNotifications={handleOpenNotifications} />
            </section>
          </div>
        </ControlCenterSheet>
      </div>

      {showNotifications && (
        <>
          <div className="fixed inset-0 bg-black/20 dark:bg-black/40 backdrop-blur-sm z-[90]" />
          <div data-notifications-panel>
            <NotificationsPanel />
          </div>
        </>
      )}
    </>
  );
}
