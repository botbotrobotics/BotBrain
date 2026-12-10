'use client';

import { useEffect, useState, type CSSProperties } from 'react';
import { isChunkLoadError, reloadOnceForChunkError } from '@/utils/chunk-reload';

const RELOAD_DELAY_MS = 1800;

/**
 * Global safety net for production "ChunkLoadError: Loading chunk N failed"
 * crashes (deployment skew, or a transient network failure while lazy-loading a
 * `next/dynamic` component). Mounted once in the root layout.
 *
 * Listens globally for chunk load failures; when one is seen it shows a brief
 * toast and reloads the page (guarded against reload loops) so the browser
 * fetches fresh HTML pointing at the current deployment's chunks. Renders
 * nothing in the common case.
 */
export default function ChunkErrorReloader() {
  const [updating, setUpdating] = useState(false);

  useEffect(() => {
    let timer: ReturnType<typeof setTimeout> | undefined;

    const recover = () => {
      setUpdating(true);
      timer = setTimeout(() => {
        // If the guard suppressed the reload (we just reloaded), don't leave a
        // stuck "Updating…" toast on screen.
        if (!reloadOnceForChunkError()) setUpdating(false);
      }, RELOAD_DELAY_MS);
    };

    const onError = (event: ErrorEvent) => {
      // Runtime throw (e.g. ChunkLoadError surfaced while rendering a lazy boundary).
      if (isChunkLoadError(event.error) || isChunkLoadError(event.message)) {
        recover();
        return;
      }
      // Failed resource load: a <script>/<link> chunk that 404'd. These fire on
      // the element during the capture phase with no `error` object attached.
      const target = event.target as (HTMLScriptElement & HTMLLinkElement) | null;
      if (target && (target.tagName === 'SCRIPT' || target.tagName === 'LINK')) {
        const url = target.src || target.href || '';
        if (url.includes('/_next/static/')) recover();
      }
    };

    const onRejection = (event: PromiseRejectionEvent) => {
      // Rejected dynamic import() promise — the common `next/dynamic` failure path.
      if (isChunkLoadError(event.reason)) recover();
    };

    // Capture phase is required to catch resource (script/link) load errors,
    // which do not bubble.
    window.addEventListener('error', onError, true);
    window.addEventListener('unhandledrejection', onRejection);

    return () => {
      window.removeEventListener('error', onError, true);
      window.removeEventListener('unhandledrejection', onRejection);
      if (timer) clearTimeout(timer);
    };
  }, []);

  if (!updating) return null;

  return (
    <div role="status" aria-live="polite" style={styles.wrap}>
      <span style={styles.spinner} aria-hidden />
      <span>Updating to the latest version…</span>
      <style>{'@keyframes chunkReloaderSpin{to{transform:rotate(360deg)}}'}</style>
    </div>
  );
}

// Self-contained inline styles so the toast renders even if the app's CSS/theme
// chunk is part of what failed to load.
const styles: Record<string, CSSProperties> = {
  wrap: {
    position: 'fixed',
    bottom: 20,
    left: '50%',
    transform: 'translateX(-50%)',
    zIndex: 2147483647,
    display: 'flex',
    alignItems: 'center',
    gap: 10,
    padding: '10px 18px',
    borderRadius: 9999,
    background: '#1A0F29',
    color: '#fff',
    fontSize: 14,
    fontFamily: 'system-ui, -apple-system, "Segoe UI", sans-serif',
    boxShadow: '0 8px 24px rgba(0,0,0,0.35)',
    border: '1px solid rgba(179,136,255,0.35)',
  },
  spinner: {
    width: 14,
    height: 14,
    borderRadius: '50%',
    border: '2px solid rgba(255,255,255,0.25)',
    borderTopColor: '#B388FF',
    animation: 'chunkReloaderSpin 0.7s linear infinite',
  },
};
