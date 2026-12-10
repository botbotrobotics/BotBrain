import { createSupabaseClient } from '@/utils/supabase-client';
import { Database } from '@/types/database.types';
import { auditLogger } from '@/utils/audit-logger';
import { LOCAL_USER_ID } from '@/utils/local-user';

type WaypointRoute = Database['public']['Tables']['missions']['Row'];
type WaypointRouteInsert = Database['public']['Tables']['missions']['Insert'];
type WaypointRouteUpdate = Database['public']['Tables']['missions']['Update'];

type Waypoint = Database['public']['Tables']['waypoints']['Row'];
type WaypointInsert = Database['public']['Tables']['waypoints']['Insert'];
type WaypointUpdate = Database['public']['Tables']['waypoints']['Update'];

export interface WaypointRouteWithWaypoints extends WaypointRoute {
  waypoints: Waypoint[];
}

// Helper to properly serialize Supabase errors
function serializeSupabaseError(error: any): Error {
  if (error instanceof Error) {
    return error;
  }

  // Handle PostgrestError structure
  if (error && typeof error === 'object') {
    const message = error.message || error.error || error.details || 'Database operation failed';
    const err = new Error(message);
    // Preserve additional error properties
    if (error.code) err.name = error.code;
    return err;
  }

  return new Error(String(error));
}

class WaypointsService {
  private supabase = createSupabaseClient();

  async getWaypointRoutes(): Promise<WaypointRouteWithWaypoints[]> {
    const { data, error } = await this.supabase
      .from('missions')
      .select(`
        *,
        waypoints (*)
      `)
      .order('created_at', { ascending: false }) as { data: WaypointRouteWithWaypoints[] | null; error: Error | null };

    if (error) {
      console.error('Error fetching waypoint routes:', error);
      throw error;
    }

    // Sort waypoints by order_index
    const routes = data?.map(route => ({
      ...route,
      waypoints: route.waypoints.sort((a: Waypoint, b: Waypoint) => a.order_index - b.order_index)
    })) || [];

    return routes;
  }

  async getWaypointRoute(id: string): Promise<WaypointRouteWithWaypoints | null> {
    const { data, error } = await this.supabase
      .from('missions')
      .select(`
        *,
        waypoints (*)
      `)
      .eq('id', id)
      .single() as { data: WaypointRouteWithWaypoints | null; error: Error | null };

    if (error) {
      console.error('Error fetching waypoint route:', error);
      throw error;
    }

    if (data) {
      // Sort waypoints by order_index
      data.waypoints = data.waypoints.sort((a: Waypoint, b: Waypoint) => a.order_index - b.order_index);
    }

    return data;
  }

  async createWaypointRoute(route: Omit<WaypointRouteInsert, 'user_id'>): Promise<WaypointRoute> {
    const { data, error } = await (this.supabase
      .from('missions') as any)
      .insert({
        ...route,
        user_id: LOCAL_USER_ID
      })
      .select()
      .single() as { data: WaypointRoute | null; error: Error | null };

    if (error) {
      console.error('Error creating waypoint route:', error);
      throw error;
    }

    // Log waypoint route creation
    await auditLogger.logWaypointRouteCreated(data!.id, data!.name, data!.robot_id || undefined);

    return data!;
  }

  async updateWaypointRoute(id: string, update: WaypointRouteUpdate): Promise<WaypointRoute> {
    const { data, error } = await (this.supabase
      .from('missions') as any)
      .update(update)
      .eq('id', id)
      .select()
      .single() as { data: WaypointRoute | null; error: Error | null };

    if (error) {
      console.error('Error updating waypoint route:', error);
      throw error;
    }

    // Log waypoint route update
    await auditLogger.logWaypointRouteUpdated(data!.id, data!.name, update);

    return data!;
  }

  async deleteWaypointRoute(id: string): Promise<void> {
    // Get route details before deletion for logging
    const { data: route } = await this.supabase
      .from('missions')
      .select('name')
      .eq('id', id)
      .single() as { data: { name: string } | null };

    const { error } = await this.supabase
      .from('missions')
      .delete()
      .eq('id', id);

    if (error) {
      console.error('Error deleting waypoint route:', error);
      throw error;
    }

    // Log waypoint route deletion
    if (route) {
      await auditLogger.logWaypointRouteDeleted(id, route.name);
    }
  }

  async setActiveWaypointRoute(id: string | null): Promise<void> {
    console.log('setActiveWaypointRoute called with id:', id);

    try {
      // If stopping a route (id is null), first get the currently active route for logging
      let stoppingRoute: { id: string; name: string; robot_id: string | null } | null = null;
      if (!id) {
        console.log('Stopping waypoint route - fetching currently active route...');
        const { data: activeRoutes, error: fetchError } = await this.supabase
          .from('missions')
          .select('id, name, robot_id')
          .eq('is_active', true)
          .maybeSingle() as { data: { id: string; name: string; robot_id: string | null } | null; error: { code?: string } | null };

        if (fetchError && fetchError.code !== 'PGRST116') { // PGRST116 = no rows returned
          console.error('Error fetching active waypoint route:', fetchError);
        }

        stoppingRoute = activeRoutes;
        console.log('Currently active waypoint route:', stoppingRoute);
      }

      // First, deactivate all routes
      console.log('Deactivating all waypoint routes...');

      // Get user's routes first to ensure we only update our own
      const { data: userRoutes, error: fetchRoutesError } = await this.supabase
        .from('missions')
        .select('id')
        .eq('is_active', true) as { data: { id: string }[] | null; error: Error | null };

      if (fetchRoutesError) {
        console.error('Error fetching user waypoint routes:', fetchRoutesError);
        throw serializeSupabaseError(fetchRoutesError);
      }

      // If there are active routes to deactivate
      if (userRoutes && userRoutes.length > 0) {
        const routeIds = userRoutes.map(m => m.id);
        console.log('Deactivating waypoint routes:', routeIds);

        // Update only the routes we own
        const { error: deactivateError } = await (this.supabase
          .from('missions') as any)
          .update({ is_active: false })
          .in('id', routeIds);

        if (deactivateError) {
          console.error('Error deactivating waypoint routes:', deactivateError);
          console.error('Deactivate error details:', {
            code: deactivateError.code,
            message: deactivateError.message,
            details: deactivateError.details,
            hint: deactivateError.hint
          });
          throw serializeSupabaseError(deactivateError);
        }

        console.log('Waypoint routes deactivated successfully');
      } else {
        console.log('No active waypoint routes to deactivate');
      }

      // Log route stop if we were stopping an active route
      if (!id && stoppingRoute) {
        console.log('Logging waypoint route stop...');
        try {
          await auditLogger.logWaypointRouteStopped(
            stoppingRoute.id,
            stoppingRoute.name,
            stoppingRoute.robot_id || undefined
          );
        } catch (logError) {
          console.error('Error logging waypoint route stop:', logError);
          // Don't throw here, just log the error
        }
      }

      // Then activate the selected route if id is provided
      if (id) {
        console.log('Activating waypoint route:', id);
        const { data: route, error: activateError } = await (this.supabase
          .from('missions') as any)
          .update({ is_active: true })
          .eq('id', id)
          .select('name, robot_id')
          .single() as { data: { name: string; robot_id: string | null } | null; error: Error | null };

        if (activateError) {
          console.error('Error activating waypoint route:', activateError);
          throw serializeSupabaseError(activateError);
        }

        // Log route start
        if (route) {
          try {
            await auditLogger.logWaypointRouteStarted(id, route.name, route.robot_id || undefined);
          } catch (logError) {
            console.error('Error logging waypoint route start:', logError);
            // Don't throw here, just log the error
          }
        }
      }

      console.log('setActiveWaypointRoute completed successfully');
    } catch (error) {
      console.error('setActiveWaypointRoute error:', error);
      throw serializeSupabaseError(error);
    }
  }

  async updateWaypoints(routeId: string, waypoints: Array<Omit<WaypointInsert, 'mission_id'>>): Promise<Waypoint[]> {
    // Validate inputs
    if (!routeId) {
      throw new Error('Waypoint route ID is required');
    }

    // Delete existing waypoints
    const { error: deleteError } = await this.supabase
      .from('waypoints')
      .delete()
      .eq('mission_id', routeId);

    if (deleteError) {
      console.error('Error deleting waypoints:', deleteError);
      console.error('Delete error details:', { routeId, deleteError });
      throw deleteError;
    }

    // Insert new waypoints
    if (waypoints.length === 0) {
      return [];
    }

    // Validate waypoints have required fields
    const validWaypoints = waypoints.filter(wp =>
      typeof wp.x === 'number' &&
      typeof wp.y === 'number' &&
      typeof wp.theta === 'number'
    );

    if (validWaypoints.length !== waypoints.length) {
      console.warn('Some waypoints were invalid and filtered out:', {
        total: waypoints.length,
        valid: validWaypoints.length
      });
    }

    const waypointsWithRouteId = validWaypoints.map(wp => ({
      ...wp,
      mission_id: routeId
    }));

    const { data, error: insertError } = await (this.supabase
      .from('waypoints') as any)
      .insert(waypointsWithRouteId)
      .select() as { data: Waypoint[] | null; error: Error | null };

    if (insertError) {
      console.error('Error inserting waypoints:', insertError);
      console.error('Insert error details:', { routeId, waypointsWithRouteId, insertError });
      throw insertError;
    }

    // Get route details for logging
    const { data: route } = await this.supabase
      .from('missions')
      .select('name')
      .eq('id', routeId)
      .single() as { data: { name: string } | null };

    if (route) {
      await auditLogger.logWaypointsUpdated(routeId, route.name, validWaypoints.length);
    }

    return data || [];
  }

  async markWaypointReached(waypointId: string, routeId?: string): Promise<void> {
    const { error } = await (this.supabase
      .from('waypoints') as any)
      .update({
        is_reached: true,
        reached_at: new Date().toISOString()
      })
      .eq('id', waypointId);

    if (error) {
      console.error('Error marking waypoint as reached:', error);
      throw error;
    }

    // Check if all waypoints are reached to log route completion
    if (routeId) {
      const { data: waypoints } = await this.supabase
        .from('waypoints')
        .select('is_reached')
        .eq('mission_id', routeId) as { data: { is_reached: boolean }[] | null };

      if (waypoints && waypoints.every(wp => wp.is_reached)) {
        const { data: route } = await this.supabase
          .from('missions')
          .select('name, robot_id')
          .eq('id', routeId)
          .single() as { data: { name: string; robot_id: string | null } | null };

        if (route) {
          await auditLogger.logWaypointRouteCompleted(routeId, route.name, route.robot_id || undefined);
        }
      }
    }
  }

  async resetWaypointsStatus(routeId: string): Promise<void> {
    const { error } = await (this.supabase
      .from('waypoints') as any)
      .update({
        is_reached: false,
        reached_at: null
      })
      .eq('mission_id', routeId);

    if (error) {
      console.error('Error resetting waypoints status:', error);
      throw error;
    }
  }

  subscribeToWaypointRouteChanges(callback: (payload: any) => void) {
    return this.supabase
      .channel('missions_changes')
      .on('postgres_changes',
        { event: '*', schema: 'public', table: 'missions' },
        callback
      )
      .on('postgres_changes',
        { event: '*', schema: 'public', table: 'waypoints' },
        callback
      )
      .subscribe();
  }
}

export const waypointsService = new WaypointsService();
