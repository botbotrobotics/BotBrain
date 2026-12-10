import { createSupabaseClient } from '@/utils/supabase-client';
import { Database } from '@/types/database.types';
import { auditLogger } from '@/utils/audit-logger';
import { LOCAL_USER_ID } from '@/utils/local-user';
import type { PathPoint } from '@/utils/pathGeometry';

type PathRow = Database['public']['Tables']['paths']['Row'];
type PathInsert = Database['public']['Tables']['paths']['Insert'];
type PathUpdate = Database['public']['Tables']['paths']['Update'];

/**
 * A drawn path with its geometry already narrowed from `Json` to points.
 * Everything outside this service works with this shape.
 */
export interface DrawnPath extends Omit<PathRow, 'points'> {
  points: PathPoint[];
}

/**
 * `points` is jsonb, so the database hands it back as `Json`. Anything that
 * isn't a list of finite {x, y} pairs is dropped rather than trusted -- a path
 * with a NaN in it is a goal Nav2 rejects mid-run, which is far harder to read
 * than an empty path in the list.
 */
function parsePoints(value: PathRow['points']): PathPoint[] {
  if (!Array.isArray(value)) return [];

  return value.reduce<PathPoint[]>((points, entry) => {
    if (entry && typeof entry === 'object' && !Array.isArray(entry)) {
      const { x, y } = entry as { x?: unknown; y?: unknown };
      if (typeof x === 'number' && typeof y === 'number' && Number.isFinite(x) && Number.isFinite(y)) {
        points.push({ x, y });
      }
    }
    return points;
  }, []);
}

function toDrawnPath(row: PathRow): DrawnPath {
  return { ...row, points: parsePoints(row.points) };
}

class PathsService {
  private supabase = createSupabaseClient();

  /**
   * Get all paths for the current user
   */
  async getPaths(): Promise<DrawnPath[]> {
    const { data, error } = await this.supabase
      .from('paths')
      .select('*')
      .order('created_at', { ascending: false }) as { data: PathRow[] | null; error: Error | null };

    if (error) {
      console.error('Error fetching paths:', error);
      throw error;
    }

    return (data || []).map(toDrawnPath);
  }

  /**
   * Get paths for a specific map
   */
  async getPathsByMap(mapName: string): Promise<DrawnPath[]> {
    // Normalize the map name (remove .db extension if present)
    const normalizedMapName = mapName.replace(/\.db$/i, '');

    const { data, error } = await this.supabase
      .from('paths')
      .select('*')
      .or(`map_name.eq.${normalizedMapName},map_name.eq.${normalizedMapName}.db`)
      .order('created_at', { ascending: false }) as { data: PathRow[] | null; error: Error | null };

    if (error) {
      console.error('Error fetching paths by map:', error);
      throw error;
    }

    return (data || []).map(toDrawnPath);
  }

  /**
   * Get a single path by ID
   */
  async getPath(id: string): Promise<DrawnPath | null> {
    const { data, error } = await this.supabase
      .from('paths')
      .select('*')
      .eq('id', id)
      .single() as { data: PathRow | null; error: Error | null };

    if (error) {
      console.error('Error fetching path:', error);
      throw error;
    }

    return data ? toDrawnPath(data) : null;
  }

  /**
   * Create a new path
   */
  async createPath(path: Omit<PathInsert, 'user_id' | 'points'> & { points: PathPoint[] }): Promise<DrawnPath> {
    if (path.points.length < 2) {
      throw new Error('A path needs at least two points');
    }

    const { data, error } = await (this.supabase
      .from('paths') as any)
      .insert({
        ...path,
        user_id: LOCAL_USER_ID
      })
      .select()
      .single() as { data: PathRow | null; error: Error | null };

    if (error) {
      console.error('Error creating path:', error);
      throw error;
    }

    const created = toDrawnPath(data!);

    // Log path creation
    await auditLogger.logPathCreated(created.id, created.name, created.map_name, created.points.length);

    return created;
  }

  /**
   * Update an existing path
   */
  async updatePath(id: string, update: Omit<PathUpdate, 'points'> & { points?: PathPoint[] }): Promise<DrawnPath> {
    const { data, error } = await (this.supabase
      .from('paths') as any)
      .update({
        ...update,
        updated_at: new Date().toISOString()
      })
      .eq('id', id)
      .select()
      .single() as { data: PathRow | null; error: Error | null };

    if (error) {
      console.error('Error updating path:', error);
      throw error;
    }

    const updated = toDrawnPath(data!);

    // Log path update
    await auditLogger.logPathUpdated(updated.id, updated.name, update);

    return updated;
  }

  /**
   * Delete a path
   */
  async deletePath(id: string): Promise<void> {
    // Get path details before deletion for logging
    const { data: path } = await this.supabase
      .from('paths')
      .select('name')
      .eq('id', id)
      .single() as { data: { name: string } | null };

    const { error } = await this.supabase
      .from('paths')
      .delete()
      .eq('id', id);

    if (error) {
      console.error('Error deleting path:', error);
      throw error;
    }

    // Log path deletion
    if (path) {
      await auditLogger.logPathDeleted(id, path.name);
    }
  }

  /**
   * Subscribe to real-time changes for paths table
   */
  subscribeToPathChanges(callback: (payload: any) => void) {
    return this.supabase
      .channel('paths_changes')
      .on('postgres_changes',
        { event: '*', schema: 'public', table: 'paths' },
        callback
      )
      .subscribe();
  }
}

export const pathsService = new PathsService();
