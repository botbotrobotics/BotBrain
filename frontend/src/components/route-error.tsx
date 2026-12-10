'use client';

import { useEffect, useState, type CSSProperties } from 'react';
import { isChunkLoadError, reloadOnceForChunkError } from '@/utils/chunk-reload';

/**
 * Shared route-segment error boundary (rendered by app/error.tsx files).
 * Unlike global-error.tsx it renders inside the route layout, so the header
 * and navigation stay alive — a crash in one page no longer blanks the app.
 *
 * Must handle stale-chunk errors itself: once a boundary catches a lazy-chunk
 * throw, the window listeners in chunk-error-reloader.tsx may never fire. The
 * sessionStorage guard in chunk-reload.ts is shared with those paths, so at
 * most one auto-reload happens either way.
 *
 * Styles are inline on purpose: if the failed chunk is the CSS one, Tailwind
 * classes would render unstyled.
 */
export default function RouteError({
  error,
  reset,
}: {
  error: Error & { digest?: string };
  reset: () => void;
}) {
  const isChunk = isChunkLoadError(error);
  // Try to auto-reload chunk errors; only fall back to the manual card if the
  // reload guard suppressed it (prevents an infinite reload loop).
  const [autoReloading, setAutoReloading] = useState(isChunk);

  useEffect(() => {
    console.error('Route error boundary:', error);
  }, [error]);

  useEffect(() => {
    if (!isChunk) return;
    if (!reloadOnceForChunkError()) setAutoReloading(false);
  }, [isChunk]);

  const reload = () => {
    if (typeof window !== 'undefined') window.location.reload();
  };

  return (
    <div style={styles.container}>
      <div style={styles.card}>
        {autoReloading ? (
          <>
            <span style={styles.spinner} aria-hidden />
            <h1 style={styles.title}>Updating to the latest version…</h1>
            <p style={styles.message}>This will only take a moment.</p>
          </>
        ) : (
          <>
            <div style={styles.icon} aria-hidden>
              &#9888;
            </div>
            <h1 style={styles.title}>Something went wrong</h1>
            <p style={styles.message}>
              This page hit an unexpected error. You can try again, or reload
              the app.
            </p>
            <div style={styles.buttonRow}>
              <button type="button" onClick={() => reset()} style={styles.button}>
                Try again
              </button>
              <button type="button" onClick={reload} style={styles.buttonSecondary}>
                Reload
              </button>
            </div>
            {error?.digest ? (
              <p style={styles.digest}>Error ID: {error.digest}</p>
            ) : null}
          </>
        )}
      </div>
      <style>{'@keyframes chunkReloaderSpin{to{transform:rotate(360deg)}}'}</style>
    </div>
  );
}

const styles: Record<string, CSSProperties> = {
  container: {
    minHeight: '100%',
    width: '100%',
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    padding: 24,
    fontFamily: 'system-ui, -apple-system, "Segoe UI", sans-serif',
  },
  card: {
    maxWidth: 420,
    width: '100%',
    textAlign: 'center',
    display: 'flex',
    flexDirection: 'column',
    alignItems: 'center',
    gap: 12,
    padding: '40px 28px',
    borderRadius: 16,
    background: 'rgba(130,29,183,0.06)',
    border: '1px solid rgba(179,136,255,0.25)',
  },
  icon: { fontSize: 40, lineHeight: 1, color: '#B388FF' },
  spinner: {
    width: 28,
    height: 28,
    borderRadius: '50%',
    border: '3px solid rgba(128,128,128,0.25)',
    borderTopColor: '#B388FF',
    animation: 'chunkReloaderSpin 0.7s linear infinite',
  },
  title: { margin: 0, fontSize: 20, fontWeight: 600 },
  message: { margin: 0, fontSize: 14, lineHeight: 1.5, opacity: 0.7 },
  buttonRow: { display: 'flex', gap: 10, marginTop: 8 },
  button: {
    padding: '10px 24px',
    borderRadius: 9999,
    border: 'none',
    background: '#821db7',
    color: '#fff',
    fontSize: 14,
    fontWeight: 600,
    cursor: 'pointer',
  },
  buttonSecondary: {
    padding: '10px 24px',
    borderRadius: 9999,
    border: '1px solid rgba(179,136,255,0.4)',
    background: 'transparent',
    color: 'inherit',
    fontSize: 14,
    fontWeight: 600,
    cursor: 'pointer',
  },
  digest: { margin: '4px 0 0', fontSize: 11, opacity: 0.4 },
};
