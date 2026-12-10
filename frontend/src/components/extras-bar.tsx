'use client';

import { useEffect, useState } from 'react';
import { useDemoNotifications } from '@/hooks/useDemoNotifications';
import { JoysticksWrapper } from './ui/JoysticksWrapper';
import { NotificationsPanel } from './ui/notifications';
import { useHeader } from '@/contexts/HeaderContext';
import useWindowWidth from '@/hooks/useWindowWidth';
import { ExtrasPanel } from './command-center/ExtrasPanel';
import RobotCommandBar from './robot-command-bar';

const MOBILE_BREAKPOINT = 1280;

export function ExtrasBar() {
  const width = useWindowWidth();
  const isMobile = width > 0 && width < MOBILE_BREAKPOINT;
  return (
    <>
      <RobotCommandBar />
      {!isMobile && <ExtrasBarDesktop />}
    </>
  );
}

function ExtrasBarDesktop() {
  const { joystickEnabled, extrasBarVisible, setExtrasBarVisible } = useHeader();
  const [showNotifications, setShowNotifications] = useState(false);

  useDemoNotifications();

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

  const handleOpenNotifications = () => {
    setExtrasBarVisible(false);
    setShowNotifications(true);
  };

  return (
    <>
      <ExtrasPanel
        open={extrasBarVisible}
        onClose={() => setExtrasBarVisible(false)}
        onOpenNotifications={handleOpenNotifications}
      />

      {showNotifications && (
        <>
          <div className="fixed inset-0 bg-black/20 dark:bg-black/40 backdrop-blur-sm z-[90]" />
          <div data-notifications-panel>
            <NotificationsPanel />
          </div>
        </>
      )}

      <JoysticksWrapper enabled={joystickEnabled} />
    </>
  );
}
