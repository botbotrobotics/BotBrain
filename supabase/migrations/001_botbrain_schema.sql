-- =============================================
-- BotBrain Database Schema
--
-- Source: BotBrain docs/SUPABASE_SETUP.md sections 3 (tables, triggers)
-- and 4 (Row Level Security), adapted for self-hosting:
--   * DROP ... IF EXISTS guards so the file can be re-applied safely
--   * explicit grants (the hosted dashboard applies these implicitly)
-- =============================================

-- Enable UUID extension
CREATE EXTENSION IF NOT EXISTS "uuid-ossp";

-- =============================================
-- Table: robots
-- Stores robot connection configurations
-- =============================================
CREATE TABLE IF NOT EXISTS public.robots (
    id UUID PRIMARY KEY DEFAULT uuid_generate_v4(),
    user_id UUID NOT NULL REFERENCES auth.users(id) ON DELETE CASCADE,
    name TEXT NOT NULL,
    address TEXT NOT NULL,
    type TEXT DEFAULT 'go2',
    key TEXT,
    is_favorite BOOLEAN DEFAULT FALSE,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW()
);

-- Index for faster user queries
CREATE INDEX IF NOT EXISTS idx_robots_user_id ON public.robots(user_id);

-- =============================================
-- Table: user_profiles
-- Stores user preferences and settings
-- =============================================
CREATE TABLE IF NOT EXISTS public.user_profiles (
    id UUID PRIMARY KEY DEFAULT uuid_generate_v4(),
    user_id UUID NOT NULL UNIQUE REFERENCES auth.users(id) ON DELETE CASCADE,
    name TEXT,
    avatar_url TEXT,
    theme_color TEXT DEFAULT 'purple',
    speed_mode TEXT DEFAULT 'normal',
    connection_timeout INTEGER DEFAULT 30000,
    audit_logging_enabled BOOLEAN DEFAULT TRUE,
    hide_branding BOOLEAN DEFAULT FALSE,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW()
);

-- Index for faster user queries
CREATE INDEX IF NOT EXISTS idx_user_profiles_user_id ON public.user_profiles(user_id);

-- =============================================
-- Table: audit_logs
-- Stores activity logs for tracking and debugging
-- =============================================
CREATE TABLE IF NOT EXISTS public.audit_logs (
    id UUID PRIMARY KEY DEFAULT uuid_generate_v4(),
    user_id UUID NOT NULL REFERENCES auth.users(id) ON DELETE CASCADE,
    robot_id UUID REFERENCES public.robots(id) ON DELETE SET NULL,
    robot_name TEXT,
    event_type TEXT NOT NULL,
    event_action TEXT NOT NULL,
    event_details JSONB,
    ip_address INET,
    user_agent TEXT,
    created_at TIMESTAMPTZ DEFAULT NOW()
);

-- Indexes for faster queries
CREATE INDEX IF NOT EXISTS idx_audit_logs_user_id ON public.audit_logs(user_id);
CREATE INDEX IF NOT EXISTS idx_audit_logs_created_at ON public.audit_logs(created_at DESC);
CREATE INDEX IF NOT EXISTS idx_audit_logs_event_type ON public.audit_logs(event_type);

-- =============================================
-- Table: missions
-- Stores navigation mission definitions
-- =============================================
CREATE TABLE IF NOT EXISTS public.missions (
    id UUID PRIMARY KEY DEFAULT uuid_generate_v4(),
    user_id UUID NOT NULL REFERENCES auth.users(id) ON DELETE CASCADE,
    robot_id UUID REFERENCES public.robots(id) ON DELETE SET NULL,
    name TEXT NOT NULL,
    description TEXT,
    map_name TEXT,
    is_active BOOLEAN DEFAULT FALSE,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW()
);

-- Index for faster user queries
CREATE INDEX IF NOT EXISTS idx_missions_user_id ON public.missions(user_id);

-- =============================================
-- Table: waypoints
-- Stores navigation waypoints for missions
-- =============================================
CREATE TABLE IF NOT EXISTS public.waypoints (
    id UUID PRIMARY KEY DEFAULT uuid_generate_v4(),
    mission_id UUID NOT NULL REFERENCES public.missions(id) ON DELETE CASCADE,
    order_index INTEGER NOT NULL,
    x DOUBLE PRECISION NOT NULL,
    y DOUBLE PRECISION NOT NULL,
    theta DOUBLE PRECISION NOT NULL DEFAULT 0,
    is_reached BOOLEAN DEFAULT FALSE,
    reached_at TIMESTAMPTZ,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW()
);

-- Index for faster mission queries
CREATE INDEX IF NOT EXISTS idx_waypoints_mission_id ON public.waypoints(mission_id);

-- =============================================
-- Table: dashboard_layouts
-- Stores saved dashboard layout configurations
-- =============================================
CREATE TABLE IF NOT EXISTS public.dashboard_layouts (
    id          UUID        PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id     UUID        REFERENCES auth.users(id) ON DELETE CASCADE,
    name        TEXT        NOT NULL,
    description TEXT,
    layout_data JSONB       NOT NULL,
    is_public   BOOLEAN     DEFAULT FALSE,
    is_favorite BOOLEAN     DEFAULT FALSE,
    created_at  TIMESTAMPTZ DEFAULT timezone('utc', now()),
    updated_at  TIMESTAMPTZ DEFAULT timezone('utc', now())
);

-- Indexes for faster queries
CREATE INDEX IF NOT EXISTS idx_dashboard_layouts_user_id
    ON public.dashboard_layouts(user_id);
CREATE INDEX IF NOT EXISTS idx_dashboard_layouts_created_at
    ON public.dashboard_layouts(created_at DESC);

-- =============================================
-- Trigger: Auto-update updated_at timestamp
-- =============================================
CREATE OR REPLACE FUNCTION update_updated_at_column()
RETURNS TRIGGER AS $$
BEGIN
    NEW.updated_at = NOW();
    RETURN NEW;
END;
$$ language 'plpgsql';

-- =============================================
-- Function: Ensure only one favorite dashboard layout per user
-- =============================================
CREATE OR REPLACE FUNCTION public.ensure_single_favorite_layout()
RETURNS TRIGGER AS $$
BEGIN
    IF NEW.is_favorite IS TRUE THEN
        UPDATE public.dashboard_layouts
           SET is_favorite = FALSE
         WHERE user_id = NEW.user_id
           AND id <> NEW.id
           AND is_favorite = TRUE;
    END IF;
    RETURN NEW;
END;
$$ LANGUAGE plpgsql;

-- Apply trigger to all tables with updated_at column
DROP TRIGGER IF EXISTS update_robots_updated_at ON public.robots;
CREATE TRIGGER update_robots_updated_at
    BEFORE UPDATE ON public.robots
    FOR EACH ROW EXECUTE FUNCTION update_updated_at_column();

DROP TRIGGER IF EXISTS update_user_profiles_updated_at ON public.user_profiles;
CREATE TRIGGER update_user_profiles_updated_at
    BEFORE UPDATE ON public.user_profiles
    FOR EACH ROW EXECUTE FUNCTION update_updated_at_column();

DROP TRIGGER IF EXISTS update_missions_updated_at ON public.missions;
CREATE TRIGGER update_missions_updated_at
    BEFORE UPDATE ON public.missions
    FOR EACH ROW EXECUTE FUNCTION update_updated_at_column();

DROP TRIGGER IF EXISTS update_waypoints_updated_at ON public.waypoints;
CREATE TRIGGER update_waypoints_updated_at
    BEFORE UPDATE ON public.waypoints
    FOR EACH ROW EXECUTE FUNCTION update_updated_at_column();

DROP TRIGGER IF EXISTS update_dashboard_layouts_updated_at ON public.dashboard_layouts;
CREATE TRIGGER update_dashboard_layouts_updated_at
    BEFORE UPDATE ON public.dashboard_layouts
    FOR EACH ROW EXECUTE FUNCTION update_updated_at_column();

-- Enforce single favorite layout per user
DROP TRIGGER IF EXISTS ensure_single_favorite_layout_trigger ON public.dashboard_layouts;
CREATE TRIGGER ensure_single_favorite_layout_trigger
    BEFORE INSERT OR UPDATE OF is_favorite ON public.dashboard_layouts
    FOR EACH ROW EXECUTE FUNCTION public.ensure_single_favorite_layout();

-- =============================================
-- Function: Auto-create user profile on signup
-- =============================================
CREATE OR REPLACE FUNCTION public.handle_new_user()
RETURNS TRIGGER AS $$
BEGIN
    INSERT INTO public.user_profiles (user_id, name)
    VALUES (NEW.id, NEW.raw_user_meta_data->>'name');
    RETURN NEW;
END;
$$ LANGUAGE plpgsql SECURITY DEFINER;

-- Trigger to create profile when user signs up
DROP TRIGGER IF EXISTS on_auth_user_created ON auth.users;
CREATE TRIGGER on_auth_user_created
    AFTER INSERT ON auth.users
    FOR EACH ROW EXECUTE FUNCTION public.handle_new_user();

-- =============================================
-- Grants
-- API roles need table access; Row Level Security below restricts rows.
-- =============================================
GRANT USAGE ON SCHEMA public TO anon, authenticated, service_role;
GRANT ALL ON ALL TABLES IN SCHEMA public TO anon, authenticated, service_role;
GRANT ALL ON ALL SEQUENCES IN SCHEMA public TO anon, authenticated, service_role;
GRANT EXECUTE ON ALL FUNCTIONS IN SCHEMA public TO anon, authenticated, service_role;

-- =============================================
-- Row Level Security (RLS) Policies
-- =============================================

-- Enable RLS on all tables
ALTER TABLE public.robots ENABLE ROW LEVEL SECURITY;
ALTER TABLE public.user_profiles ENABLE ROW LEVEL SECURITY;
ALTER TABLE public.audit_logs ENABLE ROW LEVEL SECURITY;
ALTER TABLE public.missions ENABLE ROW LEVEL SECURITY;
ALTER TABLE public.waypoints ENABLE ROW LEVEL SECURITY;
ALTER TABLE public.dashboard_layouts ENABLE ROW LEVEL SECURITY;

-- =============================================
-- Robots Policies
-- =============================================
DROP POLICY IF EXISTS "Users can view their own robots" ON public.robots;
CREATE POLICY "Users can view their own robots"
    ON public.robots FOR SELECT
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can insert their own robots" ON public.robots;
CREATE POLICY "Users can insert their own robots"
    ON public.robots FOR INSERT
    WITH CHECK (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can update their own robots" ON public.robots;
CREATE POLICY "Users can update their own robots"
    ON public.robots FOR UPDATE
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can delete their own robots" ON public.robots;
CREATE POLICY "Users can delete their own robots"
    ON public.robots FOR DELETE
    USING (auth.uid() = user_id);

-- =============================================
-- User Profiles Policies
-- =============================================
DROP POLICY IF EXISTS "Users can view their own profile" ON public.user_profiles;
CREATE POLICY "Users can view their own profile"
    ON public.user_profiles FOR SELECT
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can insert their own profile" ON public.user_profiles;
CREATE POLICY "Users can insert their own profile"
    ON public.user_profiles FOR INSERT
    WITH CHECK (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can update their own profile" ON public.user_profiles;
CREATE POLICY "Users can update their own profile"
    ON public.user_profiles FOR UPDATE
    USING (auth.uid() = user_id);

-- =============================================
-- Audit Logs Policies
-- =============================================
DROP POLICY IF EXISTS "Users can view their own audit logs" ON public.audit_logs;
CREATE POLICY "Users can view their own audit logs"
    ON public.audit_logs FOR SELECT
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can insert their own audit logs" ON public.audit_logs;
CREATE POLICY "Users can insert their own audit logs"
    ON public.audit_logs FOR INSERT
    WITH CHECK (auth.uid() = user_id);

-- =============================================
-- Missions Policies
-- =============================================
DROP POLICY IF EXISTS "Users can view their own missions" ON public.missions;
CREATE POLICY "Users can view their own missions"
    ON public.missions FOR SELECT
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can insert their own missions" ON public.missions;
CREATE POLICY "Users can insert their own missions"
    ON public.missions FOR INSERT
    WITH CHECK (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can update their own missions" ON public.missions;
CREATE POLICY "Users can update their own missions"
    ON public.missions FOR UPDATE
    USING (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can delete their own missions" ON public.missions;
CREATE POLICY "Users can delete their own missions"
    ON public.missions FOR DELETE
    USING (auth.uid() = user_id);

-- =============================================
-- Waypoints Policies
-- =============================================
DROP POLICY IF EXISTS "Users can view waypoints of their missions" ON public.waypoints;
CREATE POLICY "Users can view waypoints of their missions"
    ON public.waypoints FOR SELECT
    USING (EXISTS (
        SELECT 1 FROM public.missions
        WHERE missions.id = waypoints.mission_id
        AND missions.user_id = auth.uid()
    ));

DROP POLICY IF EXISTS "Users can insert waypoints to their missions" ON public.waypoints;
CREATE POLICY "Users can insert waypoints to their missions"
    ON public.waypoints FOR INSERT
    WITH CHECK (EXISTS (
        SELECT 1 FROM public.missions
        WHERE missions.id = waypoints.mission_id
        AND missions.user_id = auth.uid()
    ));

DROP POLICY IF EXISTS "Users can update waypoints of their missions" ON public.waypoints;
CREATE POLICY "Users can update waypoints of their missions"
    ON public.waypoints FOR UPDATE
    USING (EXISTS (
        SELECT 1 FROM public.missions
        WHERE missions.id = waypoints.mission_id
        AND missions.user_id = auth.uid()
    ));

DROP POLICY IF EXISTS "Users can delete waypoints of their missions" ON public.waypoints;
CREATE POLICY "Users can delete waypoints of their missions"
    ON public.waypoints FOR DELETE
    USING (EXISTS (
        SELECT 1 FROM public.missions
        WHERE missions.id = waypoints.mission_id
        AND missions.user_id = auth.uid()
    ));

-- =============================================
-- Dashboard Layouts Policies
-- =============================================
DROP POLICY IF EXISTS "Users can view their own or public layouts" ON public.dashboard_layouts;
CREATE POLICY "Users can view their own or public layouts"
    ON public.dashboard_layouts FOR SELECT
    USING (auth.uid() = user_id OR is_public = TRUE);

DROP POLICY IF EXISTS "Users can insert their own layouts" ON public.dashboard_layouts;
CREATE POLICY "Users can insert their own layouts"
    ON public.dashboard_layouts FOR INSERT
    WITH CHECK (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can update their own layouts" ON public.dashboard_layouts;
CREATE POLICY "Users can update their own layouts"
    ON public.dashboard_layouts FOR UPDATE
    USING (auth.uid() = user_id)
    WITH CHECK (auth.uid() = user_id);

DROP POLICY IF EXISTS "Users can delete their own layouts" ON public.dashboard_layouts;
CREATE POLICY "Users can delete their own layouts"
    ON public.dashboard_layouts FOR DELETE
    USING (auth.uid() = user_id);
