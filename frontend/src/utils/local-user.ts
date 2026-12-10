import type { User } from '@supabase/supabase-js';
/**
 * The single implicit user of this local, login-free edition.
 *
 * Every table in this app is keyed by `user_id`, and ~55 call sites read
 * `user.id` to fill it in. Rather than touch all of them, SupabaseProvider
 * hands out this synthetic user, so those reads keep working unchanged and all
 * rows land under one owner.
 *
 * The UUID is fixed on purpose: it is what makes data survive a browser
 * change, a cleared storage, or a reinstall. Changing it orphans every
 * existing row (they stay in the database, addressed to the old id).
 *
 * ## Why this is safe only on a trusted network
 *
 * There is no session and no JWT here, so row-level security cannot
 * distinguish this user from anyone else — the OSS schema therefore leaves RLS
 * off, and the anon key grants full read/write on the database to whoever
 * holds it. That is an acceptable trade for a local install (a Supabase
 * instance on localhost or a LAN), and NOT acceptable for a Supabase project
 * exposed to the internet. Keep the Supabase API and the dashboard off the
 * public internet.
 */
export const LOCAL_USER_ID = '00000000-0000-4000-8000-000000000001';
export const LOCAL_USER_EMAIL = 'local@botbrain.local';
/**
 * A `User` shaped well enough for everything the app reads off it: `id`,
 * `email`, and the metadata bags some components probe for a display name.
 * Not a real session — `supabase.auth.getUser()` still returns nothing.
 */
export const LOCAL_USER: User = {
    id: LOCAL_USER_ID,
    aud: 'authenticated',
    role: 'authenticated',
    email: LOCAL_USER_EMAIL,
    email_confirmed_at: '1970-01-01T00:00:00.000Z',
    phone: '',
    confirmed_at: '1970-01-01T00:00:00.000Z',
    last_sign_in_at: '1970-01-01T00:00:00.000Z',
    app_metadata: { provider: 'local', providers: ['local'] },
    user_metadata: { name: 'Local User' },
    identities: [],
    created_at: '1970-01-01T00:00:00.000Z',
    updated_at: '1970-01-01T00:00:00.000Z',
    is_anonymous: false,
};
