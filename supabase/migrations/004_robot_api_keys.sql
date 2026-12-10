-- =============================================
-- Robot API keys: per-robot credentials for the detection uploader
--
-- Written by utils/link_robot.sh, read by the 'robot-api' Edge Function
-- (volumes/functions/robot-api), which resolves the owning account from the key
-- and stamps user_id server-side. Only the SHA-256 is stored.
-- =============================================

CREATE TABLE IF NOT EXISTS public.robot_api_keys (
    id UUID PRIMARY KEY DEFAULT uuid_generate_v4(),
    robot_id UUID NOT NULL REFERENCES public.robots(id) ON DELETE CASCADE,
    -- denormalised from robots.user_id; the Edge Function cross-checks the two
    user_id UUID NOT NULL REFERENCES auth.users(id) ON DELETE CASCADE,
    key_hash TEXT NOT NULL UNIQUE,
    name TEXT,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    last_used_at TIMESTAMPTZ,
    -- a timestamp, not a delete, so last_used_at survives as an audit trail
    revoked_at TIMESTAMPTZ
);

CREATE INDEX IF NOT EXISTS idx_robot_api_keys_key_hash ON public.robot_api_keys(key_hash);
CREATE INDEX IF NOT EXISTS idx_robot_api_keys_robot_id ON public.robot_api_keys(robot_id);

-- =============================================
-- Row Level Security
--
-- For the dashboard: the Edge Function uses service_role and bypasses these.
-- =============================================
ALTER TABLE public.robot_api_keys ENABLE ROW LEVEL SECURITY;

DROP POLICY IF EXISTS "Users can view own robot API keys" ON public.robot_api_keys;
CREATE POLICY "Users can view own robot API keys"
    ON public.robot_api_keys FOR SELECT
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can create API keys for own robots" ON public.robot_api_keys;
CREATE POLICY "Users can create API keys for own robots"
    ON public.robot_api_keys FOR INSERT
    WITH CHECK (
        auth.uid() = user_id
        AND EXISTS (
            SELECT 1 FROM public.robots
            WHERE robots.id = robot_api_keys.robot_id
              AND robots.user_id = auth.uid()
        )
    );

DROP POLICY IF EXISTS "Users can update own API keys" ON public.robot_api_keys;
CREATE POLICY "Users can update own API keys"
    ON public.robot_api_keys FOR UPDATE
    USING (auth.uid() = user_id)
    WITH CHECK (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can delete own API keys" ON public.robot_api_keys;
CREATE POLICY "Users can delete own API keys"
    ON public.robot_api_keys FOR DELETE
    USING (auth.uid() = user_id);
