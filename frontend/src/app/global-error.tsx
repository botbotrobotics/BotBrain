'use client';

import { useEffect, useState, type CSSProperties } from 'react';
import { isChunkLoadError, reloadOnceForChunkError } from '@/utils/chunk-reload';

/**
 * Root error boundary. Replaces Next.js's raw "Application error: a client-side
 * exception has occurred" white-screen.
 *
 * NOTE: when active, this component replaces the root layout, so `globals.css`
 * / Tailwind and the app fonts are NOT available — every style here is inline.
 *
 * For stale-chunk errors (deployment skew) it auto-reloads to recover; for any
 * other error it shows a friendly card with a Reload button.
 */
export default function GlobalError({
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
    if (!isChunk) return;
    if (!reloadOnceForChunkError()) setAutoReloading(false);
  }, [isChunk]);

  const reload = () => {
    try {
      reset();
    } catch {
      // reset can throw if the boundary can't recover; fall through to a hard reload.
    }
    if (typeof window !== 'undefined') window.location.reload();
  };

  return (
    <html lang="en">
      <body style={styles.body}>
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
                The page hit an unexpected error. Reloading usually fixes it.
              </p>
              <button type="button" onClick={reload} style={styles.button}>
                Reload
              </button>
              {error?.digest ? (
                <p style={styles.digest}>Error ID: {error.digest}</p>
              ) : null}
            </>
          )}
        </div>
        <style>{'@keyframes chunkReloaderSpin{to{transform:rotate(360deg)}}'}</style>
      </body>
    </html>
  );
}

const styles: Record<string, CSSProperties> = {
  body: {
    margin: 0,
    minHeight: '100vh',
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    background: 'linear-gradient(160deg, #0F0919 0%, #1A0F29 100%)',
    color: '#ededed',
    fontFamily: 'system-ui, -apple-system, "Segoe UI", sans-serif',
    padding: 24,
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
    background: 'rgba(255,255,255,0.03)',
    border: '1px solid rgba(179,136,255,0.18)',
  },
  icon: { fontSize: 40, lineHeight: 1, color: '#B388FF' },
  spinner: {
    width: 28,
    height: 28,
    borderRadius: '50%',
    border: '3px solid rgba(255,255,255,0.18)',
    borderTopColor: '#B388FF',
    animation: 'chunkReloaderSpin 0.7s linear infinite',
  },
  title: { margin: 0, fontSize: 20, fontWeight: 600, color: '#fff' },
  message: { margin: 0, fontSize: 14, lineHeight: 1.5, color: 'rgba(237,237,237,0.7)' },
  button: {
    marginTop: 8,
    padding: '10px 24px',
    borderRadius: 9999,
    border: 'none',
    background: '#821db7',
    color: '#fff',
    fontSize: 14,
    fontWeight: 600,
    cursor: 'pointer',
  },
  digest: { margin: '4px 0 0', fontSize: 11, color: 'rgba(237,237,237,0.4)' },
};
