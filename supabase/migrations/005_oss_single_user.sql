-- =============================================================================
-- Align the self-hosted schema with the new single-user frontend.
--
-- Migrations 001-004 were written for the previous dashboard: every table was
-- owned by a real auth.users row and guarded by RLS policies comparing
-- auth.uid() to user_id. The frontend that replaced it has no login at all.
-- It runs as one fixed synthetic user (LOCAL_USER_ID in
-- frontend/src/utils/local-user.ts) that deliberately does NOT exist in
-- auth.users, and it never establishes a session.
--
-- Left as-is, that combination fails closed in two independent ways:
--
--   1. Every insert is rejected by the foreign key to auth.users - the local
--      user has no row there to reference.
--   2. Even if it were not, there is no session, so auth.uid() is null and
--      every RLS policy evaluates false. Reads return nothing and writes are
--      refused.
--
-- So this migration drops the auth coupling, adds the tables and columns the
-- new frontend queries, and reopens storage to the anon role.
--
-- ## The security model this leaves behind
--
-- With RLS off, the anon key is not merely "safe to expose" - it grants full
-- read/write on these tables to anyone who can reach the stack. That is the
-- intended trade for an instance on localhost or a trusted LAN, which is what
-- this stack targets. It is NOT acceptable for a deployment reachable from the
-- internet. If you expose it, restore accounts and an RLS schema instead.
--
-- Idempotent, and safe to run against a database already carrying 001-004 data.
-- =============================================================================

-- Vector similarity search, for the spatial-memory embeddings below.
CREATE EXTENSION IF NOT EXISTS vector WITH SCHEMA extensions;


-- -----------------------------------------------------------------------------
-- 1. Remove the auth coupling
-- -----------------------------------------------------------------------------

-- Nothing signs up any more, so there is no new user to mirror into
-- user_profiles. The seed at the bottom of this file replaces it.
DROP TRIGGER IF EXISTS on_auth_user_created ON auth.users;
DROP FUNCTION IF EXISTS public.handle_new_user();

-- Drop every foreign key from a public table to auth.users. Done by lookup
-- rather than by name so it holds whatever the constraints ended up called.
DO $$
DECLARE r record;
BEGIN
    FOR r IN
        SELECT con.conrelid::regclass AS tbl, con.conname AS name
        FROM pg_constraint con
        JOIN pg_class ref ON ref.oid = con.confrelid
        JOIN pg_namespace refns ON refns.oid = ref.relnamespace
        JOIN pg_namespace tblns ON tblns.oid = con.connamespace
        WHERE con.contype = 'f'
          AND refns.nspname = 'auth'
          AND ref.relname = 'users'
          AND tblns.nspname = 'public'
    LOOP
        EXECUTE format('ALTER TABLE %s DROP CONSTRAINT %I', r.tbl, r.name);
        RAISE NOTICE 'dropped auth.users FK %.%', r.tbl, r.name;
    END LOOP;
END $$;

-- Drop every policy on the public tables and disable RLS. The policies all key
-- off auth.uid(); with no session they can only ever deny, so leaving them
-- behind would be misleading rather than protective.
DO $$
DECLARE r record;
BEGIN
    FOR r IN
        SELECT schemaname, tablename, policyname
        FROM pg_policies
        WHERE schemaname = 'public'
    LOOP
        EXECUTE format('DROP POLICY IF EXISTS %I ON %I.%I',
                       r.policyname, r.schemaname, r.tablename);
    END LOOP;

    FOR r IN
        SELECT tablename FROM pg_tables WHERE schemaname = 'public'
    LOOP
        EXECUTE format('ALTER TABLE public.%I DISABLE ROW LEVEL SECURITY', r.tablename);
    END LOOP;
END $$;


-- -----------------------------------------------------------------------------
-- 2. Columns the new frontend reads that 001-004 never created
-- -----------------------------------------------------------------------------

-- model_slug drives the 3D viewer's URDF lookup. The managed/serial_number/
-- provision_status columns are unused by this stack (rows stay false/null),
-- but they must exist for the generated types to match.
ALTER TABLE public.robots
    ADD COLUMN IF NOT EXISTS model_slug       TEXT,
    ADD COLUMN IF NOT EXISTS managed          BOOLEAN NOT NULL DEFAULT FALSE,
    ADD COLUMN IF NOT EXISTS serial_number    TEXT,
    ADD COLUMN IF NOT EXISTS provision_status TEXT;

-- Free-text steering for the agent chat, edited on the settings page.
ALTER TABLE public.user_profiles
    ADD COLUMN IF NOT EXISTS agent_instructions TEXT;

-- The frontend shows the first 12 characters of a key so a row is
-- recognisable; the plaintext is displayed once at creation and never stored.
-- Added nullable, backfilled, then constrained: existing rows have no
-- recoverable prefix (it is not derivable from the SHA-256 hash), so they get a
-- placeholder rather than blocking the migration.
ALTER TABLE public.robot_api_keys
    ADD COLUMN IF NOT EXISTS key_prefix TEXT;
UPDATE public.robot_api_keys SET key_prefix = 'rb_unknown' WHERE key_prefix IS NULL;
ALTER TABLE public.robot_api_keys ALTER COLUMN key_prefix SET NOT NULL;

-- 004 named this column `name`; the new frontend never reads it. Kept rather
-- than dropped so existing labels survive.

-- Delete a robot and its keys go with it. adopt-robot's stale-row eviction and
-- bridge-remove-robot both delete robots rows, which would otherwise raise
-- 23503 for any robot that ever had a key.
ALTER TABLE public.robot_api_keys
    DROP CONSTRAINT IF EXISTS robot_api_keys_robot_id_fkey;
ALTER TABLE public.robot_api_keys
    ADD CONSTRAINT robot_api_keys_robot_id_fkey
    FOREIGN KEY (robot_id) REFERENCES public.robots(id) ON DELETE CASCADE;

CREATE INDEX IF NOT EXISTS robot_api_keys_active_robot_idx
    ON public.robot_api_keys (robot_id) WHERE revoked_at IS NULL;


-- -----------------------------------------------------------------------------
-- 3. Tables the new frontend queries that did not exist here
-- -----------------------------------------------------------------------------

-- Named poses on a map, used by the navigation UI and the agent's goto tool.
CREATE TABLE IF NOT EXISTS public.places (
    id         UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id    UUID NOT NULL,
    name       TEXT NOT NULL,
    map_name   TEXT NOT NULL,
    x          DOUBLE PRECISION NOT NULL,
    y          DOUBLE PRECISION NOT NULL,
    theta      DOUBLE PRECISION NOT NULL DEFAULT 0,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW()
);
CREATE INDEX IF NOT EXISTS places_user_map_idx ON public.places (user_id, map_name);

-- Map records the robot writes after a mapping run; the maps page lists them.
CREATE TABLE IF NOT EXISTS public.maps_data (
    id         UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id    UUID NOT NULL,
    brain_id   TEXT NOT NULL,
    db_name    TEXT NOT NULL,
    db_path    TEXT NOT NULL,
    img_path   TEXT NOT NULL,
    robot_type TEXT,
    session_id TEXT,
    status     TEXT NOT NULL DEFAULT 'ready',
    created_at TIMESTAMPTZ DEFAULT NOW()
);

-- This edition ships mute and offers no way to record or play these, but the
-- dashboard quick-stats tile and the agent's state block count the rows, so the
-- table has to exist.
CREATE TABLE IF NOT EXISTS public.sound_clips (
    id         UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id    UUID NOT NULL,
    name       TEXT NOT NULL,
    file_path  TEXT NOT NULL,
    file_size  BIGINT,
    duration   DOUBLE PRECISION,
    mime_type  TEXT,
    emoji      TEXT,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW()
);

-- The maps page imports the spatial-memories hook and service, so the queries
-- run and the table must exist. Embeddings are 1536-d
-- (OpenAI text-embedding-3-small).
CREATE TABLE IF NOT EXISTS public.spatial_memories (
    id          UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id     UUID NOT NULL,
    robot_id    UUID NOT NULL,
    session_id  TEXT NOT NULL,
    description TEXT NOT NULL,
    image_path  TEXT NOT NULL,
    objects     JSONB NOT NULL DEFAULT '[]'::jsonb,
    tags        TEXT[] NOT NULL DEFAULT '{}',
    metadata    JSONB NOT NULL DEFAULT '{}'::jsonb,
    zone_label  TEXT,
    pose_x      DOUBLE PRECISION,
    pose_y      DOUBLE PRECISION,
    pose_theta  DOUBLE PRECISION,
    embedding   extensions.vector(1536),
    created_at  TIMESTAMPTZ NOT NULL DEFAULT NOW()
);
CREATE INDEX IF NOT EXISTS spatial_memories_user_idx ON public.spatial_memories (user_id);

-- Newly created tables default to RLS off, which is what this edition wants.


-- -----------------------------------------------------------------------------
-- 4. Similarity search over spatial memories, with an optional radius filter
-- -----------------------------------------------------------------------------

CREATE OR REPLACE FUNCTION public.match_spatial_memories(
    query_embedding extensions.vector(1536),
    match_threshold DOUBLE PRECISION DEFAULT 0.5,
    match_count INTEGER DEFAULT 10,
    p_user_id UUID DEFAULT NULL,
    near_x DOUBLE PRECISION DEFAULT NULL,
    near_y DOUBLE PRECISION DEFAULT NULL,
    near_radius DOUBLE PRECISION DEFAULT NULL
)
RETURNS TABLE (
    id UUID,
    description TEXT,
    image_path TEXT,
    objects JSONB,
    tags TEXT[],
    zone_label TEXT,
    pose_x DOUBLE PRECISION,
    pose_y DOUBLE PRECISION,
    pose_theta DOUBLE PRECISION,
    created_at TIMESTAMPTZ,
    similarity DOUBLE PRECISION,
    distance_m DOUBLE PRECISION
)
LANGUAGE sql
STABLE
SECURITY INVOKER
SET search_path = public, extensions
AS $$
    SELECT
        m.id,
        m.description,
        m.image_path,
        m.objects,
        m.tags,
        m.zone_label,
        m.pose_x,
        m.pose_y,
        m.pose_theta,
        m.created_at,
        1 - (m.embedding <=> query_embedding) AS similarity,
        CASE
            WHEN near_x IS NULL OR near_y IS NULL OR m.pose_x IS NULL OR m.pose_y IS NULL
                THEN NULL
            ELSE sqrt(power(m.pose_x - near_x, 2) + power(m.pose_y - near_y, 2))
        END AS distance_m
    FROM public.spatial_memories m
    WHERE m.embedding IS NOT NULL
      AND (p_user_id IS NULL OR m.user_id = p_user_id)
      AND 1 - (m.embedding <=> query_embedding) >= match_threshold
      AND (
        near_x IS NULL OR near_y IS NULL OR near_radius IS NULL
        OR (
            m.pose_x IS NOT NULL AND m.pose_y IS NOT NULL
            AND sqrt(power(m.pose_x - near_x, 2) + power(m.pose_y - near_y, 2)) <= near_radius
        )
      )
    ORDER BY m.embedding <=> query_embedding
    LIMIT match_count;
$$;


-- -----------------------------------------------------------------------------
-- 5. Storage
--
-- Both buckets stay PRIVATE and both are read through createSignedUrl():
-- avatar-upload.tsx signs profile-pictures, the detections viewer signs
-- yolo_images. Detection frames are camera footage and should not be
-- world-readable, and a signed URL needs no public bucket.
--
-- What must change is who may sign. RLS on storage.objects cannot be disabled
-- the way it can on our own tables, so the auth.uid() policies from 002/003 are
-- replaced with ones granting the anon role - which in this edition *is* the
-- local user - full access to exactly these two buckets. Objects in any other
-- bucket remain unreachable.
-- -----------------------------------------------------------------------------

INSERT INTO storage.buckets (id, name, public)
VALUES ('profile-pictures', 'profile-pictures', FALSE)
ON CONFLICT (id) DO NOTHING;

-- 003 already creates yolo_images; kept here so a fresh database is complete.
INSERT INTO storage.buckets (id, name, public)
VALUES ('yolo_images', 'yolo_images', FALSE)
ON CONFLICT (id) DO NOTHING;

-- The per-user policies from 002/003: every one compares auth.uid() to the
-- first path segment, so with no session none of them can ever match.
DROP POLICY IF EXISTS "Users can upload yolo images"        ON storage.objects;
DROP POLICY IF EXISTS "Users can view their yolo images"    ON storage.objects;
DROP POLICY IF EXISTS "Users can update their yolo images"  ON storage.objects;
DROP POLICY IF EXISTS "Users can delete their yolo images"  ON storage.objects;

DROP POLICY IF EXISTS "Local user has full access to app buckets" ON storage.objects;
CREATE POLICY "Local user has full access to app buckets"
    ON storage.objects FOR ALL
    USING (bucket_id IN ('profile-pictures', 'yolo_images'))
    WITH CHECK (bucket_id IN ('profile-pictures', 'yolo_images'));

-- The 'avatars' bucket and its policies from 002 are left untouched. The new
-- frontend uses profile-pictures instead, so nothing reads it; its policies are
-- inert (auth.uid() is null) and any files already there are preserved.


-- -----------------------------------------------------------------------------
-- 6. Seed the local user's profile
--
-- Must match LOCAL_USER_ID in frontend/src/utils/local-user.ts. Changing one
-- without the other orphans every existing row - they stay in the database,
-- addressed to the old id.
-- -----------------------------------------------------------------------------

INSERT INTO public.user_profiles (user_id, name)
VALUES ('00000000-0000-4000-8000-000000000001', 'Local User')
ON CONFLICT (user_id) DO NOTHING;
