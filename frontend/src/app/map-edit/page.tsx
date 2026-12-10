'use client';

import { useEffect } from 'react';
import { useLanguage } from '@/contexts/LanguageContext';
import { MapEditorWrapper } from '@/components/map-editor/MapEditorWrapper';

export default function MapEditPage() {
  const { t } = useLanguage();

  useEffect(() => {
    document.title = t('pageTitles', 'mapEdit');
  }, [t]);

  return (
    <div className="w-full h-[calc(100vh-56px-24px)] flex flex-col md:flex-row items-stretch justify-between relative px-1">
      <div className="w-full h-full flex flex-col justify-center pt-2 px-1">
        <div className="w-full h-full bg-white/5 backdrop-blur-sm rounded-lg p-4">
          <MapEditorWrapper className="w-full h-full" />
        </div>
      </div>
    </div>
  );
}
