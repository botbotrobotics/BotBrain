-- =============================================================================
-- Top navigation preferences: favourite header tabs and the pinned tabs bar.
--
-- The header shows the favourite tabs inline and keeps every tab behind a menu
-- button, which can also be pinned open as a side bar
-- (frontend/src/contexts/NavPreferencesContext.tsx). Both choices are stored on
-- the local user's profile row, so every browser pointed at this robot shows
-- the same tabs; localStorage only caches them for the first paint.
--
-- Shape: { "favorites": ["dashboard", "fleet", "home", "botbrain", "extras"], "pinned": false }
--   favorites -- nav entry keys (frontend/src/hooks/useNavEntries.ts), in display order
--   pinned    -- whether the tabs menu stays open as a side bar
-- NULL means "never customised": the frontend falls back to its defaults
-- (DEFAULT_NAV_PREFERENCES).
--
-- Follows the single-user model of 005: the row is the one 005 seeds for the
-- frontend's LOCAL_USER_ID and RLS stays off, so there are no policies to add.
--
-- Idempotent.
-- =============================================================================

ALTER TABLE public.user_profiles
    ADD COLUMN IF NOT EXISTS nav_preferences JSONB;

COMMENT ON COLUMN public.user_profiles.nav_preferences IS
    'Top navigation preferences: {"favorites": string[], "pinned": boolean}. NULL = frontend defaults.';
