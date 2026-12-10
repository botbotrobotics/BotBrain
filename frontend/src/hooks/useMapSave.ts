import { useCallback, useRef, useState } from 'react';

// Rejects with a labelled error if `promise` doesn't settle within `ms`.
function withTimeout<T>(promise: Promise<T>, ms: number, label: string): Promise<T> {
  return Promise.race([
    promise,
    new Promise<never>((_, reject) =>
      setTimeout(() => reject(new Error(`${label} timed out after ${Math.round(ms / 1000)}s`)), ms)
    ),
  ]);
}

export type MapSaveStatus = 'idle' | 'saving' | 'saved' | 'error';

/**
 * Upper bound for the Stop Mapping save. The robot only answers /save_database
 * once everything is done (switch to localization, .pgm/.yaml, map_server
 * reload), which in the worst case is ~160 s of chained service timeouts.
 * Without a bound a robot that never answers would leave the popup up forever.
 */
export const MAP_SAVE_TIMEOUT_MS = 180_000;

interface MapSaveState {
  status: MapSaveStatus;
  mapName: string;
  error: string | null;
  startedAt: number | null;
}

const IDLE: MapSaveState = { status: 'idle', mapName: '', error: null, startedAt: null };

/**
 * Single-flight guard and UI state for "Stop Mapping".
 *
 * The robot has no guard of its own: every /save_database call reruns the whole
 * save, and concurrent calls can stall rtab_manager. So only one save may be in
 * flight from this screen; further clicks are ignored until it settles.
 */
export function useMapSave() {
  const [state, setState] = useState<MapSaveState>(IDLE);
  // Set synchronously, so a fast double-click is rejected before React has
  // re-rendered the disabled button.
  const inFlightRef = useRef(false);

  /**
   * Runs `save` unless one is already running. `onSaved` runs only when the save
   * completed within the timeout, so a late answer after a timeout can't clear
   * the session behind an error the user is looking at.
   * Resolves to whether the map was saved.
   */
  const run = useCallback(async (
    mapName: string,
    save: () => Promise<void>,
    onSaved: () => void,
  ): Promise<boolean> => {
    if (inFlightRef.current) return false;
    inFlightRef.current = true;
    setState({ status: 'saving', mapName, error: null, startedAt: Date.now() });
    try {
      await withTimeout(save(), MAP_SAVE_TIMEOUT_MS, 'Saving the map');
      onSaved();
      setState((prev) => ({ ...prev, status: 'saved' }));
      return true;
    } catch (error) {
      console.error('Failed to stop mapping:', error);
      const message = error instanceof Error ? error.message : String(error);
      setState((prev) => ({ ...prev, status: 'error', error: message }));
      return false;
    } finally {
      inFlightRef.current = false;
    }
  }, []);

  /** Dismisses a settled popup. Ignored while a save is running. */
  const dismiss = useCallback(() => {
    setState((prev) => (prev.status === 'saving' ? prev : IDLE));
  }, []);

  return { ...state, isSaving: state.status === 'saving', run, dismiss };
}
