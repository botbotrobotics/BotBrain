-- Live updates for the dashboard through Supabase Realtime (postgres_changes).
-- Publish only the tables the dashboard listens to: detections, missions,
-- waypoints, paths and places. Changes to every other table (audit_logs is
-- written on each action) are never decoded by Realtime.
do $$
declare
    t text;
begin
    if not exists (select 1 from pg_publication where pubname = 'supabase_realtime') then
        create publication supabase_realtime;
    end if;
    foreach t in array array['yolo_data', 'missions', 'waypoints', 'paths', 'places'] loop
        if to_regclass('public.' || t) is not null and not exists (
            select 1 from pg_publication_tables
            where pubname = 'supabase_realtime' and schemaname = 'public' and tablename = t
        ) then
            execute format('alter publication supabase_realtime add table public.%I', t);
        end if;
    end loop;
end $$;
