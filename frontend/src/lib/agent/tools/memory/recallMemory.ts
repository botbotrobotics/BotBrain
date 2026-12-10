import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { getConfig } from '@/utils/config';

const schema = z.object({
  query: z
    .string()
    .describe(
      'Natural language search query: "orange chair", "the cozy reading corner", "bright open area near kitchen", "desk next to the whiteboard with red markers"'
    ),
  limit: z.number().optional().default(5).describe('Max results (default 5)'),
  near_current_pose: z
    .boolean()
    .optional()
    .default(false)
    .describe('If true, also filter by proximity to the robot current position'),
  near_radius_m: z
    .number()
    .optional()
    .default(10)
    .describe('Radius in meters for proximity filter (default 10m)'),
});

export const recallMemory: AgentToolDefinition<typeof schema> = {
  name: 'recall_memory',
  category: 'memory',
  description:
    'Semantic vector search over spatial memories using embedding similarity. Returns memories with navigable coordinates, facing info, and object distances. Use when the user references something seen before. Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { query, limit, near_current_pose, near_radius_m }) => {
    const service = context.spatialMemoryService;
    if (!service) {
      return encodeResult({
        ok: false,
        code: 'memory_unavailable',
        detail: 'Spatial memory service not initialized.',
      });
    }

    const openaiKey = getConfig('openaiApiKey');
    if (!openaiKey) {
      return encodeResult({
        ok: false,
        code: 'no_openai_key',
        detail: 'OpenAI API key required for semantic search. Configure in Settings.',
        suggestion: 'Use list_memories or nearby_memories instead.',
      });
    }

    const nearPose =
      near_current_pose ? context.getCurrentPose() ?? undefined : undefined;

    const results = await service.searchMemories(query, openaiKey, {
      limit,
      nearPose: nearPose ? { x: nearPose.x, y: nearPose.y } : undefined,
      nearRadius: near_radius_m,
    });

    if (results.length === 0) {
      return encodeResult({
        ok: true,
        message: `No spatial memories found matching "${query}". The robot may not have captured this area yet. Try save_memory to capture the current view, or use a broader query.`,
      });
    }

    const formatted = results.map((m, i) => {
      const age = formatTimeAgo(m.created_at);
      const hasPose = m.pose_x != null && m.pose_y != null;

      // Extract objects and find the best-matched one for distance estimation
      const objects = (m.objects ?? []) as any[];
      const queryWords = query.toLowerCase().split(/\s+/);
      const matchedObj = objects.find((o: any) => {
        const name = (o.name || '').toLowerCase();
        return queryWords.some((w) => name.includes(w) || w.includes(name));
      }) || objects[0];
      const objDist = matchedObj?.estimated_distance_m;
      // Stop closer: 40% of estimated distance (min 0.3m), default 0.5m
      const stopDist = typeof objDist === 'number' && objDist > 0.3
        ? Math.max(objDist * 0.4, 0.3)
        : 0.5;

      const objs = objects
        .map((o: any) => {
          const nameParts = [o.name, o.color].filter(Boolean).join(' ');
          const dist = o.estimated_distance_m ? ` (~${o.estimated_distance_m}m)` : '';
          return nameParts + dist;
        })
        .join(', ');

      // Build unique landmark context for disambiguation
      const relations = objects
        .flatMap((o: any) => o.relations || [])
        .filter(Boolean)
        .slice(0, 5);
      const landmarkStr = relations.length > 0 ? `  landmarks: ${relations.join(', ')}` : null;

      const parts = [
        `#${i + 1} [sim=${m.similarity.toFixed(2)}]`,
        m.description,
      ];

      if (hasPose) {
        // Compute the point the robot should FACE after arriving.
        // The object was in front of the robot at capture time, along pose_theta.
        // face_point = capture_pose + heading_vector * 2m (a point in the look direction)
        const theta = m.pose_theta ?? 0;
        const faceX = m.pose_x! + Math.cos(theta) * 2;
        const faceY = m.pose_y! + Math.sin(theta) * 2;

        const navCall = `go_to_coordinates({x: ${m.pose_x!.toFixed(2)}, y: ${m.pose_y!.toFixed(2)}, face_x: ${faceX.toFixed(2)}, face_y: ${faceY.toFixed(2)}, stop_distance_m: ${stopDist.toFixed(1)}})`;
        parts.push(`  >>> NAVIGATE: ${navCall}`);
        parts.push(`  capture_pose: (${m.pose_x!.toFixed(2)}, ${m.pose_y!.toFixed(2)}) heading: ${(theta * 180 / Math.PI).toFixed(0)}°`);
      } else {
        parts.push(`  pose: unknown`);
      }

      if (m.zone_label) parts.push(`  zone: ${m.zone_label}`);
      if (objs) parts.push(`  objects: ${objs}`);
      if (landmarkStr) parts.push(landmarkStr);
      if (m.distance_m != null) parts.push(`  distance_from_robot: ${m.distance_m.toFixed(1)}m`);
      parts.push(`  captured: ${age}`);
      parts.push(`  id: ${m.id}`);

      return parts.join('\n');
    });

    // Build a ready-to-use navigation call for the best match
    const best = results[0];
    let navHint = '';
    if (best.pose_x != null && best.pose_y != null) {
      const bestObjects = (best.objects ?? []) as any[];
      const bestQueryWords = query.toLowerCase().split(/\s+/);
      const bestMatchedObj = bestObjects.find((o: any) => {
        const name = (o.name || '').toLowerCase();
        return bestQueryWords.some((w) => name.includes(w) || w.includes(name));
      }) || bestObjects[0];
      const bestObjDist = bestMatchedObj?.estimated_distance_m;
      const bestStopDist = typeof bestObjDist === 'number' && bestObjDist > 0.3
        ? Math.max(bestObjDist * 0.4, 0.3)
        : 0.5;

      const bestTheta = best.pose_theta ?? 0;
      const bestFaceX = best.pose_x + Math.cos(bestTheta) * 2;
      const bestFaceY = best.pose_y + Math.sin(bestTheta) * 2;

      navHint = `\n\n>>> BEST ACTION: go_to_coordinates({x: ${best.pose_x.toFixed(2)}, y: ${best.pose_y.toFixed(2)}, face_x: ${bestFaceX.toFixed(2)}, face_y: ${bestFaceY.toFixed(2)}, stop_distance_m: ${bestStopDist.toFixed(1)}})`;
    }

    return encodeResult({
      ok: true,
      message: `Found ${results.length} matching memories:\n\n${formatted.join('\n\n')}${navHint}`,
    });
  },
};

function formatTimeAgo(isoDate: string): string {
  const ms = Date.now() - new Date(isoDate).getTime();
  const mins = Math.floor(ms / 60000);
  if (mins < 1) return 'just now';
  if (mins < 60) return `${mins}m ago`;
  const hrs = Math.floor(mins / 60);
  if (hrs < 24) return `${hrs}h ago`;
  const days = Math.floor(hrs / 24);
  return `${days}d ago`;
}
