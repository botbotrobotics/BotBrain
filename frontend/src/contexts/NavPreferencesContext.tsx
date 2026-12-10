'use client';

import React, {
  createContext,
  useCallback,
  useContext,
  useEffect,
  useRef,
  useState,
  ReactNode,
} from 'react';
import { useSupabase } from './SupabaseProvider';

/**
 * The top navigation choices, saved on the local user's profile
 * (user_profiles.nav_preferences), so every browser pointed at this robot
 * shows the same tabs.
 */
export interface NavPreferences {
  /** Nav entry keys (see useNavEntries) shown as header tabs, in order */
  favorites: string[];
  /** Whether the tabs menu stays open as a side bar */
  pinned: boolean;
}

export const DEFAULT_NAV_PREFERENCES: NavPreferences = {
  favorites: ['dashboard', 'fleet', 'home', 'botbrain', 'settings', 'extras'],
  pinned: false,
};

// Width the pinned side bar takes from the page (Tailwind w-60)
export const NAV_SIDEBAR_WIDTH = '240px';
// CSS variable COMMAND_RAIL_GUTTER_CLASS reads to make room for the side bar
const SIDEBAR_GUTTER_VAR = '--nav-sidebar-gutter';

// Copy in this browser, so the header paints the right tabs before Supabase
// answers, and keeps working if the column isn't there yet
const CACHE_PREFIX = 'robotics_nav_prefs_';
// A drag's quick reorders become one write
const SAVE_DELAY_MS = 500;

function parsePreferences(value: unknown): NavPreferences | null {
  if (!value || typeof value !== 'object' || Array.isArray(value)) return null;
  const raw = value as Record<string, unknown>;
  const favorites = Array.isArray(raw.favorites)
    ? raw.favorites.filter((key): key is string => typeof key === 'string')
    : DEFAULT_NAV_PREFERENCES.favorites;
  return { favorites: Array.from(new Set(favorites)), pinned: raw.pinned === true };
}

function readCache(userId: string): NavPreferences | null {
  try {
    const stored = localStorage.getItem(CACHE_PREFIX + userId);
    return stored ? parsePreferences(JSON.parse(stored)) : null;
  } catch {
    return null;
  }
}

function writeCache(userId: string, prefs: NavPreferences) {
  try {
    localStorage.setItem(CACHE_PREFIX + userId, JSON.stringify(prefs));
  } catch {
    // Private mode or full storage: Supabase still has it
  }
}

interface NavPreferencesContextData {
  favorites: string[];
  pinned: boolean;
  /** Side bar hidden with the ☰ button while pinned. Not saved. */
  sidebarCollapsed: boolean;
  isFavorite: (key: string) => boolean;
  /** Replaces the favourites, in header order */
  setFavorites: (keys: string[]) => void;
  /** Back to DEFAULT_NAV_PREFERENCES' favourites */
  resetFavorites: () => void;
  setPinned: (pinned: boolean) => void;
  setSidebarCollapsed: (collapsed: boolean) => void;
  /** The ☰ menu is in edit mode. Not saved. */
  editingTabs: boolean;
  setEditingTabs: (editing: boolean) => void;
  /** Key of the tab being dragged in the ☰ menu, for the header to highlight. Not saved. */
  draggingTab: string | null;
  setDraggingTab: (key: string | null) => void;
}

const NavPreferencesContext = createContext<NavPreferencesContextData | undefined>(undefined);

export function NavPreferencesProvider({ children }: { children: ReactNode }) {
  const { user, supabase } = useSupabase();
  const userId = user?.id ?? null;
  const userName = (user?.user_metadata?.name as string | undefined) ?? '';

  const [prefs, setPrefsState] = useState<NavPreferences>(DEFAULT_NAV_PREFERENCES);
  const [sidebarCollapsed, setSidebarCollapsed] = useState(false);
  const [editingTabs, setEditingTabs] = useState(false);
  const [draggingTab, setDraggingTab] = useState<string | null>(null);
  // Mirror of prefs, so a change is computed from the latest value outside a
  // state updater (updaters must stay free of side effects)
  const prefsRef = useRef<NavPreferences>(DEFAULT_NAV_PREFERENCES);
  const setPrefs = useCallback((next: NavPreferences) => {
    prefsRef.current = next;
    setPrefsState(next);
  }, []);

  // Set once the user changes something, so a slow load doesn't undo it
  const changedRef = useRef(false);
  const saveTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const pendingRef = useRef<NavPreferences | null>(null);

  const save = useCallback(
    async (next: NavPreferences) => {
      if (!userId || !supabase) return;
      try {
        const { data, error } = await (supabase.from('user_profiles') as any)
          .update({ nav_preferences: next, updated_at: new Date().toISOString() })
          .eq('user_id', userId)
          .select('user_id');
        if (error) throw error;

        // No profile row (migration 005 normally seeds the local user's):
        // create it with the defaults the other settings use
        if (!data || data.length === 0) {
          const { error: insertError } = await (supabase.from('user_profiles') as any).insert({
            user_id: userId,
            name: userName,
            avatar_url: null,
            theme_color: null,
            hide_branding: false,
            connection_timeout: 20000,
            nav_preferences: next,
          });
          if (insertError) throw insertError;
        }
      } catch (error) {
        // Keep the local copy; the next change tries again
        console.warn('Could not save nav preferences:', error);
      }
    },
    [userId, userName, supabase]
  );

  const scheduleSave = useCallback(
    (next: NavPreferences) => {
      pendingRef.current = next;
      if (saveTimerRef.current) clearTimeout(saveTimerRef.current);
      saveTimerRef.current = setTimeout(() => {
        saveTimerRef.current = null;
        pendingRef.current = null;
        void save(next);
      }, SAVE_DELAY_MS);
    },
    [save]
  );

  // Send a change still waiting on the debounce right away (provider
  // unmount) instead of dropping it
  const flushSave = useCallback(() => {
    if (saveTimerRef.current) clearTimeout(saveTimerRef.current);
    saveTimerRef.current = null;
    const pending = pendingRef.current;
    pendingRef.current = null;
    if (pending) void save(pending);
  }, [save]);

  // Load: local copy first for an instant paint, then the database's copy
  useEffect(() => {
    changedRef.current = false;
    if (!userId || !supabase) {
      setPrefs(DEFAULT_NAV_PREFERENCES);
      return;
    }

    const cached = readCache(userId);
    setPrefs(cached ?? DEFAULT_NAV_PREFERENCES);

    let cancelled = false;
    (async () => {
      const { data, error } = await (supabase.from('user_profiles') as any)
        .select('nav_preferences')
        .eq('user_id', userId)
        .maybeSingle();
      if (cancelled || changedRef.current) return;
      if (error) {
        // e.g. the migration adding the column isn't applied yet
        console.warn('Could not load nav preferences, using the local copy:', error.message);
        return;
      }
      const remote = parsePreferences(data?.nav_preferences);
      if (remote) {
        setPrefs(remote);
        writeCache(userId, remote);
      } else if (cached) {
        // Customised in this browser before the database had a copy: keep it
        // and upload it
        scheduleSave(cached);
      }
    })();

    return () => {
      cancelled = true;
      flushSave();
    };
  }, [userId, supabase, setPrefs, scheduleSave, flushSave]);

  const update = useCallback(
    (change: (current: NavPreferences) => NavPreferences) => {
      changedRef.current = true;
      const next = change(prefsRef.current);
      setPrefs(next);
      if (userId) {
        writeCache(userId, next);
        scheduleSave(next);
      }
    },
    [userId, setPrefs, scheduleSave]
  );

  const setFavorites = useCallback(
    (keys: string[]) => update((current) => ({ ...current, favorites: Array.from(new Set(keys)) })),
    [update]
  );

  const resetFavorites = useCallback(
    () => setFavorites(DEFAULT_NAV_PREFERENCES.favorites),
    [setFavorites]
  );

  const setPinned = useCallback(
    (pinned: boolean) => {
      setSidebarCollapsed(false);
      update((current) => ({ ...current, pinned }));
    },
    [update]
  );

  const isFavorite = useCallback((key: string) => prefs.favorites.includes(key), [prefs.favorites]);

  // Make room for the pinned side bar on every page that uses
  // COMMAND_RAIL_GUTTER_CLASS (only from xl, where the side bar shows)
  const sidebarVisible = prefs.pinned && !sidebarCollapsed && Boolean(userId);
  useEffect(() => {
    document.documentElement.style.setProperty(
      SIDEBAR_GUTTER_VAR,
      sidebarVisible ? NAV_SIDEBAR_WIDTH : '0px'
    );
  }, [sidebarVisible]);

  return (
    <NavPreferencesContext.Provider
      value={{
        favorites: prefs.favorites,
        pinned: prefs.pinned,
        sidebarCollapsed,
        isFavorite,
        setFavorites,
        resetFavorites,
        setPinned,
        setSidebarCollapsed,
        editingTabs,
        setEditingTabs,
        draggingTab,
        setDraggingTab,
      }}
    >
      {children}
    </NavPreferencesContext.Provider>
  );
}

export function useNavPreferences(): NavPreferencesContextData {
  const context = useContext(NavPreferencesContext);
  if (!context) {
    throw new Error('useNavPreferences must be used within a NavPreferencesProvider');
  }
  return context;
}
