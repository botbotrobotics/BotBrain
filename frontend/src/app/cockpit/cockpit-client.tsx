'use client';

import { useEffect } from 'react';
import { useLanguage } from '@/contexts/LanguageContext';
import { ControlPermissionBanner } from '@/components/ui/control-permission-banner';

// This wrapper exists for potential future client-side providers specific to cockpit
// The ActiveWaypointProvider has been moved to the root layout for app-wide access
export default function CockpitClient({ children }: { children: React.ReactNode }) {
  const { t } = useLanguage();

  useEffect(() => {
    document.title = t('pageTitles', 'cockpit');
  }, [t]);

  return (
    <>
      {children}
      <ControlPermissionBanner />
    </>
  );
}
