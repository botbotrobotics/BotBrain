import { createSupabaseClient } from '@/utils/supabase-client';
import { Database } from '@/types/database.types';
import { auditLogger } from '@/utils/audit-logger';
import { LOCAL_USER_ID } from '@/utils/local-user';

export type Place = Database['public']['Tables']['places']['Row'];
type PlaceInsert = Database['public']['Tables']['places']['Insert'];
type PlaceUpdate = Database['public']['Tables']['places']['Update'];

class PlacesService {
  private supabase = createSupabaseClient();

  /**
   * Get all places for the current user
   */
  async getPlaces(): Promise<Place[]> {
    const { data, error } = await this.supabase
      .from('places')
      .select('*')
      .order('created_at', { ascending: false }) as { data: Place[] | null; error: Error | null };

    if (error) {
      console.error('Error fetching places:', error);
      throw error;
    }

    return data || [];
  }

  /**
   * Get places for a specific map
   */
  async getPlacesByMap(mapName: string): Promise<Place[]> {
    // Normalize the map name (remove .db extension if present)
    const normalizedMapName = mapName.replace(/\.db$/i, '');

    const { data, error } = await this.supabase
      .from('places')
      .select('*')
      .or(`map_name.eq.${normalizedMapName},map_name.eq.${normalizedMapName}.db`)
      .order('created_at', { ascending: false }) as { data: Place[] | null; error: Error | null };

    if (error) {
      console.error('Error fetching places by map:', error);
      throw error;
    }

    return data || [];
  }

  /**
   * Get a single place by ID
   */
  async getPlace(id: string): Promise<Place | null> {
    const { data, error } = await this.supabase
      .from('places')
      .select('*')
      .eq('id', id)
      .single() as { data: Place | null; error: Error | null };

    if (error) {
      console.error('Error fetching place:', error);
      throw error;
    }

    return data;
  }

  /**
   * Create a new place
   */
  async createPlace(place: Omit<PlaceInsert, 'user_id'>): Promise<Place> {
    const { data, error } = await (this.supabase
      .from('places') as any)
      .insert({
        ...place,
        user_id: LOCAL_USER_ID
      })
      .select()
      .single() as { data: Place | null; error: Error | null };

    if (error) {
      console.error('Error creating place:', error);
      throw error;
    }

    // Log place creation
    await auditLogger.logPlaceCreated(data!.id, data!.name, data!.map_name);

    return data!;
  }

  /**
   * Update an existing place
   */
  async updatePlace(id: string, update: PlaceUpdate): Promise<Place> {
    const { data, error } = await (this.supabase
      .from('places') as any)
      .update({
        ...update,
        updated_at: new Date().toISOString()
      })
      .eq('id', id)
      .select()
      .single() as { data: Place | null; error: Error | null };

    if (error) {
      console.error('Error updating place:', error);
      throw error;
    }

    // Log place update
    await auditLogger.logPlaceUpdated(data!.id, data!.name, update);

    return data!;
  }

  /**
   * Delete a place
   */
  async deletePlace(id: string): Promise<void> {
    // Get place details before deletion for logging
    const { data: place } = await this.supabase
      .from('places')
      .select('name')
      .eq('id', id)
      .single() as { data: { name: string } | null };

    const { error } = await this.supabase
      .from('places')
      .delete()
      .eq('id', id);

    if (error) {
      console.error('Error deleting place:', error);
      throw error;
    }

    // Log place deletion
    if (place) {
      await auditLogger.logPlaceDeleted(id, place.name);
    }
  }

  /**
   * Subscribe to real-time changes for places table
   */
  subscribeToPlaceChanges(callback: (payload: any) => void) {
    return this.supabase
      .channel('places_changes')
      .on('postgres_changes',
        { event: '*', schema: 'public', table: 'places' },
        callback
      )
      .subscribe();
  }
}

export const placesService = new PlacesService();
