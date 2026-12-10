'use client';

import { ReactNode, useSyncExternalStore } from 'react';

type Breakpoint = 'desktop' | 'tablet' | 'phone';

const DESKTOP_QUERY = '(min-width: 1280px)'; // Tailwind xl
const TABLET_QUERY = '(min-width: 768px)'; // Tailwind md

function subscribe(callback: () => void) {
  const desktop = window.matchMedia(DESKTOP_QUERY);
  const tablet = window.matchMedia(TABLET_QUERY);
  desktop.addEventListener('change', callback);
  tablet.addEventListener('change', callback);
  return () => {
    desktop.removeEventListener('change', callback);
    tablet.removeEventListener('change', callback);
  };
}

function getSnapshot(): Breakpoint {
  if (window.matchMedia(DESKTOP_QUERY).matches) return 'desktop';
  if (window.matchMedia(TABLET_QUERY).matches) return 'tablet';
  return 'phone';
}

// On the server (and first client render, for hydration parity) render all
// three trees CSS-hidden; after hydration only the active tree stays mounted,
// so hidden layouts don't keep ROS camera subscriptions alive or duplicate
// canvas ids.
function getServerSnapshot(): null {
  return null;
}

export default function BreakpointSwitch({
  desktop,
  tablet,
  phone,
}: {
  desktop: ReactNode;
  tablet: ReactNode;
  phone: ReactNode;
}) {
  const active = useSyncExternalStore(subscribe, getSnapshot, getServerSnapshot);

  return (
    <>
      {(active === null || active === 'desktop') && (
        <div className="hidden xl:flex w-full h-[calc(100dvh-70px-12px)] items-stretch justify-between relative px-1 overflow-hidden">
          {desktop}
        </div>
      )}
      {(active === null || active === 'tablet') && (
        <div className="hidden md:flex xl:hidden w-full h-[calc(100dvh-70px)]">
          {tablet}
        </div>
      )}
      {(active === null || active === 'phone') && (
        <div className="flex md:hidden w-full h-[calc(100dvh-70px)]">
          {phone}
        </div>
      )}
    </>
  );
}
