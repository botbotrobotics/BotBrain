// Recovery helpers for production "ChunkLoadError: Loading chunk N failed" crashes.
//
// These occur when a new version is deployed while a client still references the
// previous build's hashed chunk filenames (deployment skew), or on a transient
// network failure while lazy-loading a `next/dynamic` component. The fix is to
// detect the failure and reload so the browser fetches fresh HTML pointing at the
// current deployment's chunks. See `chunk-error-reloader.tsx` and `global-error.tsx`.

const CHUNK_ERROR_PATTERNS = [
  /ChunkLoadError/i,
  /Loading (?:CSS )?chunk \S+ failed/i,
  /Failed to fetch dynamically imported module/i,
  /error loading dynamically imported module/i,
  /importing a module script failed/i,
];

/** True when the given error/message looks like a webpack/Next.js chunk load failure. */
export function isChunkLoadError(err: unknown): boolean {
  if (!err) return false;
  if ((err as { name?: unknown }).name === 'ChunkLoadError') return true;
  const message =
    typeof err === 'string'
      ? err
      : typeof (err as { message?: unknown }).message === 'string'
        ? (err as { message: string }).message
        : '';
  return CHUNK_ERROR_PATTERNS.some((re) => re.test(message));
}

const RELOAD_GUARD_KEY = '__chunkReloadAt';
const RELOAD_GUARD_WINDOW_MS = 10_000;

/**
 * Reload the page once to recover from a stale-chunk error, guarded so we never
 * loop: if a reload was already triggered within the last ~10s (e.g. the new
 * deployment is also unreachable, or the user is offline), this is a no-op.
 *
 * @returns true if a reload was triggered, false if suppressed by the guard.
 */
export function reloadOnceForChunkError(): boolean {
  if (typeof window === 'undefined') return false;
  try {
    const last = Number(window.sessionStorage.getItem(RELOAD_GUARD_KEY) || 0);
    const now = Date.now();
    if (last && now - last < RELOAD_GUARD_WINDOW_MS) {
      return false; // already reloaded very recently — avoid a reload loop
    }
    window.sessionStorage.setItem(RELOAD_GUARD_KEY, String(now));
  } catch {
    // sessionStorage can throw (private mode / disabled). Fall through and reload
    // once anyway — a single reload still beats a white screen.
  }
  window.location.reload();
  return true;
}
