-- =============================================================================
-- Drawn navigation paths.
--
-- A path is a line the operator draws on the map that the robot follows
-- literally: the frontend hands it to Nav2's /follow_path action, which is
-- served by controller_server, so the global planner never sees it. The
-- operator, not the planner, decides the shape of the route (around a desk,
-- down one side of a corridor).
--
-- The geometry lives in a jsonb array of {x, y} map-frame metres rather than in
-- a child table the way waypoints hang off missions: nothing ever queries an
-- individual point, the whole line is always read and written together, and a
-- drawn path is hundreds of points where a route is a handful. Headings are not
-- stored - they are derived from the direction of travel when the goal is built
-- (frontend/src/utils/pathGeometry.ts).
--
-- map_name mirrors places: a path is only meaningful on the map it was drawn
-- on, and the page filters by the robot's currently loaded map.
--
-- Follows the single-user model of 005: user_id is the frontend's LOCAL_USER_ID
-- (frontend/src/utils/local-user.ts), with no default from auth.uid() (there is
-- no session), no foreign key to auth.users (the local user has no row there)
-- and RLS left off. 005 runs once, so it cannot strip those from a table created
-- after it - this file must simply never add them.
--
-- Idempotent.
-- =============================================================================

CREATE TABLE IF NOT EXISTS public.paths (
    id         UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id    UUID NOT NULL,
    name       TEXT NOT NULL,
    map_name   TEXT NOT NULL,
    points     JSONB NOT NULL,
    created_at TIMESTAMPTZ DEFAULT NOW(),
    updated_at TIMESTAMPTZ DEFAULT NOW(),
    -- A path the controller can follow needs at least a start and an end, and
    -- FollowPath fails obscurely on a malformed one - so reject it here too,
    -- not only in the service that writes it.
    CONSTRAINT paths_points_valid CHECK (
        jsonb_typeof(points) = 'array' AND jsonb_array_length(points) >= 2
    )
);

-- The page's only read is "paths for this user on this map".
CREATE INDEX IF NOT EXISTS paths_user_map_idx ON public.paths (user_id, map_name);
