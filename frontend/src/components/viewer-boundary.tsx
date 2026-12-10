'use client';

import { Component, type ReactNode } from 'react';
import { useLanguage } from '@/contexts/LanguageContext';
import { isChunkLoadError } from '@/utils/chunk-reload';

function ViewerUnavailable() {
  const { t } = useLanguage();
  return (
    <div className="flex h-full w-full items-center justify-center p-4 text-center text-sm text-gray-500 dark:text-gray-400">
      {t('robotCams', 'viewerUnavailable')}
    </div>
  );
}

/**
 * Keeps a failing three.js panel (e.g. a browser without WebGL) from taking the
 * whole page down: the panel shows a notice and the rest of the page keeps working.
 * Chunk load errors are rethrown so the route boundary can reload the app.
 */
export default class ViewerBoundary extends Component<{ children: ReactNode }, { error: Error | null }> {
  state: { error: Error | null } = { error: null };

  static getDerivedStateFromError(error: Error) {
    return { error };
  }

  componentDidCatch(error: Error) {
    if (!isChunkLoadError(error)) console.error('3D view failed:', error);
  }

  render() {
    const { error } = this.state;
    if (!error) return this.props.children;
    if (isChunkLoadError(error)) throw error;
    return <ViewerUnavailable />;
  }
}
