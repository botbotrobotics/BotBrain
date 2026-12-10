import { createSupabaseClient } from '@/utils/supabase-client';
import { LOCAL_USER_ID } from '@/utils/local-user';

const BUCKET = 'spatial-memory-images';
const MAX_MEMORIES_PER_USER = 500;
const SIGNED_URL_EXPIRY = 31536000; // 1 year in seconds

export interface SpatialMemoryObject {
  name: string;
  color?: string;
  position?: string;
  size?: string;
  material?: string;
  estimated_distance_m?: number;
  // Tight bounding box in Gemini's normalized frame: [ymin, xmin, ymax, xmax], 0-1000.
  box_2d?: [number, number, number, number];
  relations?: string[];
}

export interface SpatialMemoryRow {
  id: string;
  user_id: string;
  robot_id: string;
  created_at: string;
  image_path: string;
  description: string;
  objects: SpatialMemoryObject[];
  pose_x: number | null;
  pose_y: number | null;
  pose_theta: number | null;
  tags: string[];
  zone_label: string | null;
  metadata: Record<string, unknown>;
  session_id: string;
}

export interface SpatialMemoryMatch extends SpatialMemoryRow {
  similarity: number;
  distance_m: number | null;
}

export interface HeatmapEntry {
  pose_x: number;
  pose_y: number;
  zone_label: string | null;
  similarity: number;
  description: string;
}

export interface MemorySummary {
  count: number;
  zones: string[];
  recentSummary: string;
  topObjects: string[];
}

export class SpatialMemoryService {
  private supabase = createSupabaseClient();

  // ─── Embedding ───────────────────────────────────────────────────────────

  async generateEmbedding(text: string, openaiApiKey: string): Promise<number[] | null> {
    try {
      const res = await fetch('/api/agent/embeddings', {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          Authorization: `Bearer ${openaiApiKey}`,
        },
        body: JSON.stringify({ text }),
      });
      if (!res.ok) return null;
      const data = await res.json();
      return data.embedding ?? null;
    } catch {
      console.error('[SpatialMemory] Embedding generation failed');
      return null;
    }
  }

  /** Build a rich text string from memory fields for embedding. */
  buildEmbeddingText(
    description: string,
    tags: string[],
    objects: SpatialMemoryObject[],
    zoneLabel?: string | null
  ): string {
    const parts = [description];
    if (zoneLabel) parts.push(zoneLabel);
    if (tags.length > 0) parts.push(tags.join(' '));
    if (objects.length > 0) {
      parts.push(
        objects
          .map((o) =>
            [o.name, o.color, o.material, ...(o.relations ?? [])]
              .filter(Boolean)
              .join(' ')
          )
          .join('. ')
      );
    }
    return parts.join(' ');
  }

  // ─── Storage ─────────────────────────────────────────────────────────────

  async uploadImage(
    base64: string,
    mimeType: string,
    robotId: string,
    sessionId: string
  ): Promise<string | null> {
    try {
      const byteString = atob(base64);
      const bytes = new Uint8Array(byteString.length);
      for (let i = 0; i < byteString.length; i++) bytes[i] = byteString.charCodeAt(i);
      const blob = new Blob([bytes], { type: mimeType });

      const userId = LOCAL_USER_ID;
      const ts = Date.now();
      const ext = mimeType.includes('png') ? 'png' : 'jpg';
      const filePath = `${userId}/${sessionId}/${robotId}_${ts}.${ext}`;

      const { error } = await this.supabase.storage.from(BUCKET).upload(filePath, blob, {
        cacheControl: '31536000',
        upsert: true,
        contentType: mimeType,
      });
      if (error) {
        console.error('[SpatialMemory] Image upload failed:', error);
        return null;
      }
      return filePath;
    } catch (err) {
      console.error('[SpatialMemory] Image upload error:', err);
      return null;
    }
  }

  async getSignedUrl(imagePath: string): Promise<string | null> {
    const { data } = await this.supabase.storage
      .from(BUCKET)
      .createSignedUrl(imagePath, SIGNED_URL_EXPIRY);
    return data?.signedUrl ?? null;
  }

  // ─── Write ───────────────────────────────────────────────────────────────

  async saveMemory(params: {
    imagePath: string;
    description: string;
    objects: SpatialMemoryObject[];
    pose: { x: number; y: number; theta: number } | null;
    tags: string[];
    zoneLabel?: string | null;
    robotId: string;
    sessionId: string;
    metadata?: Record<string, unknown>;
    embedding?: number[] | null;
  }): Promise<SpatialMemoryRow | null> {
    try {
      // Enforce cap
      await this.enforceMemoryCap(LOCAL_USER_ID);

      const row = {
        user_id: LOCAL_USER_ID,
        robot_id: params.robotId,
        image_path: params.imagePath,
        description: params.description,
        objects: params.objects as unknown as Record<string, unknown>,
        pose_x: params.pose?.x ?? null,
        pose_y: params.pose?.y ?? null,
        pose_theta: params.pose?.theta ?? null,
        tags: params.tags,
        zone_label: params.zoneLabel ?? null,
        metadata: params.metadata ?? {},
        session_id: params.sessionId,
        embedding: params.embedding ? JSON.stringify(params.embedding) : null,
      };

      const { data, error } = await (this.supabase.from('spatial_memories') as any)
        .insert(row)
        .select('id, user_id, robot_id, created_at, image_path, description, objects, pose_x, pose_y, pose_theta, tags, zone_label, metadata, session_id')
        .single();

      if (error) {
        console.error('[SpatialMemory] Save failed:', error);
        return null;
      }
      return data as SpatialMemoryRow;
    } catch (err) {
      console.error('[SpatialMemory] Save error:', err);
      return null;
    }
  }

  private async enforceMemoryCap(userId: string) {
    const { count } = await (this.supabase.from('spatial_memories') as any)
      .select('id', { count: 'exact', head: true })
      .eq('user_id', userId);

    if (count && count >= MAX_MEMORIES_PER_USER) {
      const deleteCount = count - MAX_MEMORIES_PER_USER + 10; // free up 10 slots
      const { data: oldest } = await (this.supabase.from('spatial_memories') as any)
        .select('id, image_path')
        .eq('user_id', userId)
        .order('created_at', { ascending: true })
        .limit(deleteCount);

      if (oldest && oldest.length > 0) {
        // Delete storage objects
        const paths = oldest.map((r: any) => r.image_path).filter(Boolean);
        if (paths.length > 0) {
          await this.supabase.storage.from(BUCKET).remove(paths);
        }
        // Delete rows
        const ids = oldest.map((r: any) => r.id);
        await (this.supabase.from('spatial_memories') as any)
          .delete()
          .in('id', ids);
      }
    }
  }

  // ─── Update ──────────────────────────────────────────────────────────────

  async updateMemory(
    id: string,
    fields: { description?: string; tags?: string[]; zone_label?: string | null },
    openaiApiKey?: string
  ): Promise<boolean> {
    try {
      const updateData: Record<string, unknown> = {};
      if (fields.description !== undefined) updateData.description = fields.description;
      if (fields.tags !== undefined) updateData.tags = fields.tags;
      if (fields.zone_label !== undefined) updateData.zone_label = fields.zone_label;

      // Regenerate embedding if description or tags changed
      if (openaiApiKey && (fields.description !== undefined || fields.tags !== undefined)) {
        // Fetch current row for complete embedding text
        const { data: current } = await (this.supabase.from('spatial_memories') as any)
          .select('description, tags, objects, zone_label')
          .eq('id', id)
          .single();

        if (current) {
          const desc = fields.description ?? current.description;
          const tags = fields.tags ?? current.tags ?? [];
          const zone = fields.zone_label !== undefined ? fields.zone_label : current.zone_label;
          const objects = (current.objects ?? []) as SpatialMemoryObject[];
          const embeddingText = this.buildEmbeddingText(desc, tags, objects, zone);
          const embedding = await this.generateEmbedding(embeddingText, openaiApiKey);
          if (embedding) {
            updateData.embedding = JSON.stringify(embedding);
          }
        }
      }

      const { error } = await (this.supabase.from('spatial_memories') as any)
        .update(updateData)
        .eq('id', id);

      if (error) {
        console.error('[SpatialMemory] Update failed:', error);
        return false;
      }
      return true;
    } catch (err) {
      console.error('[SpatialMemory] Update error:', err);
      return false;
    }
  }

  // ─── Semantic Search (Meta-Memory / CLIP-Fields inspired) ────────────────

  async searchMemories(
    query: string,
    openaiApiKey: string,
    opts?: {
      limit?: number;
      nearPose?: { x: number; y: number } | null;
      nearRadius?: number;
    }
  ): Promise<SpatialMemoryMatch[]> {
    const embedding = await this.generateEmbedding(query, openaiApiKey);
    if (!embedding) {
      // Fallback: full-text search
      return this.searchByText(query, opts?.limit ?? 5);
    }

    const rpcParams: Record<string, unknown> = {
      query_embedding: JSON.stringify(embedding),
      match_threshold: 0.25,
      match_count: opts?.limit ?? 5,
    };
    if (opts?.nearPose) {
      rpcParams.near_x = opts.nearPose.x;
      rpcParams.near_y = opts.nearPose.y;
      rpcParams.near_radius = opts?.nearRadius ?? 10;
    }

    const { data, error } = await this.supabase.rpc(
      'match_spatial_memories' as any,
      rpcParams as any
    );
    if (error) {
      console.error('[SpatialMemory] Search failed:', error);
      return [];
    }
    return (data ?? []) as SpatialMemoryMatch[];
  }

  /** Fallback text search when no embedding available */
  private async searchByText(query: string, limit: number): Promise<SpatialMemoryMatch[]> {
    const { data, error } = await (this.supabase.from('spatial_memories') as any)
      .select('*')
      .textSearch('description', query, { type: 'websearch' })
      .limit(limit);

    if (error || !data) return [];
    return data.map((row: any) => ({ ...row, similarity: 0, distance_m: null }));
  }

  // ─── VLMaps-Inspired Heatmap Query ───────────────────────────────────────

  async queryHeatmap(
    query: string,
    openaiApiKey: string,
    topN?: number
  ): Promise<HeatmapEntry[]> {
    const embedding = await this.generateEmbedding(query, openaiApiKey);
    if (!embedding) return [];

    const { data, error } = await this.supabase.rpc(
      'spatial_memory_heatmap' as any,
      {
        query_embedding: JSON.stringify(embedding),
        min_similarity: 0.2,
      } as any
    );
    if (error) {
      console.error('[SpatialMemory] Heatmap query failed:', error);
      return [];
    }
    const results = (data ?? []) as HeatmapEntry[];
    return topN ? results.slice(0, topN) : results;
  }

  // ─── Spatial-Only Query ──────────────────────────────────────────────────

  async searchByProximity(
    pose: { x: number; y: number },
    radius: number,
    limit: number = 5
  ): Promise<SpatialMemoryRow[]> {
    // Use raw SQL filter via postgrest
    const { data, error } = await (this.supabase.from('spatial_memories') as any)
      .select('*')
      .not('pose_x', 'is', null)
      .not('pose_y', 'is', null)
      .order('created_at', { ascending: false })
      .limit(100); // fetch more then filter client-side for distance

    if (error || !data) return [];

    return (data as SpatialMemoryRow[])
      .filter((m) => {
        if (m.pose_x == null || m.pose_y == null) return false;
        const d = Math.sqrt(
          Math.pow(m.pose_x - pose.x, 2) + Math.pow(m.pose_y - pose.y, 2)
        );
        return d <= radius;
      })
      .sort((a, b) => {
        const dA = Math.sqrt(Math.pow(a.pose_x! - pose.x, 2) + Math.pow(a.pose_y! - pose.y, 2));
        const dB = Math.sqrt(Math.pow(b.pose_x! - pose.x, 2) + Math.pow(b.pose_y! - pose.y, 2));
        return dA - dB;
      })
      .slice(0, limit);
  }

  // ─── List / Delete ───────────────────────────────────────────────────────

  async listMemories(opts?: {
    limit?: number;
    zone?: string;
    offset?: number;
  }): Promise<SpatialMemoryRow[]> {
    let query = (this.supabase.from('spatial_memories') as any)
      .select('*')
      .order('created_at', { ascending: false })
      .limit(opts?.limit ?? 10);

    if (opts?.zone) {
      query = query.eq('zone_label', opts.zone);
    }
    if (opts?.offset) {
      query = query.range(opts.offset, opts.offset + (opts.limit ?? 10) - 1);
    }

    const { data, error } = await query;
    if (error) {
      console.error('[SpatialMemory] List failed:', error);
      return [];
    }
    return (data ?? []) as SpatialMemoryRow[];
  }

  async deleteMemory(id: string): Promise<boolean> {
    // Get the image path first
    const { data: row } = await (this.supabase.from('spatial_memories') as any)
      .select('image_path')
      .eq('id', id)
      .single();

    if (row?.image_path) {
      await this.supabase.storage.from(BUCKET).remove([row.image_path]);
    }

    const { error } = await (this.supabase.from('spatial_memories') as any)
      .delete()
      .eq('id', id);

    if (error) {
      console.error('[SpatialMemory] Delete failed:', error);
      return false;
    }
    return true;
  }

  async deleteAllMemories(): Promise<{ success: boolean; count: number }> {
    const { data: rows, error: listErr } = await (this.supabase.from('spatial_memories') as any)
      .select('image_path')
      .eq('user_id', LOCAL_USER_ID);
    if (listErr) {
      console.error('[SpatialMemory] DeleteAll list failed:', listErr);
      return { success: false, count: 0 };
    }

    const paths = (rows ?? []).map((r: any) => r.image_path).filter(Boolean) as string[];

    for (let i = 0; i < paths.length; i += 100) {
      await this.supabase.storage.from(BUCKET).remove(paths.slice(i, i + 100));
    }

    const { error: delErr } = await (this.supabase.from('spatial_memories') as any)
      .delete()
      .eq('user_id', LOCAL_USER_ID);
    if (delErr) {
      console.error('[SpatialMemory] DeleteAll rows failed:', delErr);
      return { success: false, count: 0 };
    }
    return { success: true, count: paths.length };
  }

  // ─── Summary for State Block ─────────────────────────────────────────────

  async getMemorySummary(): Promise<MemorySummary | null> {
    const { data, error } = await (this.supabase.from('spatial_memories') as any)
      .select('description, objects, zone_label, pose_x, pose_y, tags')
      .order('created_at', { ascending: false })
      .limit(100);

    if (error || !data || data.length === 0) return null;

    const count = data.length;

    // Unique zones
    const zones = [
      ...new Set(
        data
          .map((m: any) => m.zone_label)
          .filter(Boolean) as string[]
      ),
    ];

    // Top objects by frequency
    const objectCounts = new Map<string, number>();
    for (const m of data) {
      const objs = (m.objects ?? []) as SpatialMemoryObject[];
      for (const o of objs) {
        if (o.name) {
          objectCounts.set(o.name, (objectCounts.get(o.name) ?? 0) + 1);
        }
      }
    }
    const topObjects = [...objectCounts.entries()]
      .sort((a, b) => b[1] - a[1])
      .slice(0, 8)
      .map(([name, cnt]) => `${name}(${cnt})`);

    // Recent summaries (last 3 with pose)
    const recent = data
      .filter((m: any) => m.pose_x != null && m.pose_y != null)
      .slice(0, 3)
      .map((m: any) => {
        const shortDesc =
          m.description.length > 40
            ? m.description.slice(0, 40) + '…'
            : m.description;
        return `"${shortDesc}" (${m.pose_x.toFixed(1)},${m.pose_y.toFixed(1)})`;
      })
      .join(', ');

    return { count, zones, recentSummary: recent, topObjects };
  }
}

export const spatialMemoryService = new SpatialMemoryService();

/**
 * Estimate an object's world-frame (x, y) from the memory's robot pose, the
 * object's image-space bounding box, and its estimated depth. Linear pinhole
 * approximation — accurate enough for navigation goals at modest camera FoVs.
 * Returns null if any required field is missing.
 */
export function computeObjectWorldPosition(
  memory: Pick<SpatialMemoryRow, 'pose_x' | 'pose_y' | 'pose_theta'>,
  object: SpatialMemoryObject,
  cameraFovDeg: number = 70
): { x: number; y: number } | null {
  if (memory.pose_x == null || memory.pose_y == null || memory.pose_theta == null) {
    return null;
  }
  const distance = object.estimated_distance_m;
  if (typeof distance !== 'number' || distance <= 0) return null;
  if (!object.box_2d || object.box_2d.length !== 4) return null;

  const [, xmin, , xmax] = object.box_2d;
  const normX = (xmin + xmax) / 2 / 1000 - 0.5; // [-0.5, 0.5]

  const fovRad = (cameraFovDeg * Math.PI) / 180;
  const alpha = normX * fovRad;

  // ROS: +x forward, +y left, theta CCW from +x. Object right of image (normX>0)
  // is to the robot's right (-y), so subtract alpha from heading.
  const worldBearing = memory.pose_theta - alpha;
  return {
    x: memory.pose_x + distance * Math.cos(worldBearing),
    y: memory.pose_y + distance * Math.sin(worldBearing),
  };
}
