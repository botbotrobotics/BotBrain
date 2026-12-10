import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  radius_m: z
    .number()
    .optional()
    .default(5)
    .describe('Search radius in meters (default 5m)'),
  limit: z
    .number()
    .optional()
    .default(5)
    .describe('Max results (default 5)'),
});

export const nearbyMemories: AgentToolDefinition<typeof schema> = {
  name: 'nearby_memories',
  category: 'memory',
  description:
    'Find spatial memories near the robot current position. Pure spatial query — no semantic filtering. Use for "what have you seen around here?" Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { radius_m, limit }) => {
    const service = context.spatialMemoryService;
    if (!service) {
      return encodeResult({
        ok: false,
        code: 'memory_unavailable',
        detail: 'Spatial memory service not initialized.',
      });
    }

    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'no_pose',
        detail: 'Robot pose unknown — cannot perform spatial search.',
        suggestion: 'Ensure the robot is localized on the map.',
      });
    }

    const results = await service.searchByProximity(
      { x: pose.x, y: pose.y },
      radius_m,
      limit
    );

    if (results.length === 0) {
      return encodeResult({
        ok: true,
        message: `No memories found within ${radius_m}m of current position (${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}). The robot may not have captured this area yet.`,
      });
    }

    const lines = results.map((m, i) => {
      const dist = Math.sqrt(
        Math.pow(m.pose_x! - pose.x, 2) + Math.pow(m.pose_y! - pose.y, 2)
      );
      const zone = m.zone_label ? ` [${m.zone_label}]` : '';
      const desc =
        m.description.length > 50
          ? m.description.slice(0, 50) + '…'
          : m.description;
      return `${i + 1}. ${dist.toFixed(1)}m away at (${m.pose_x!.toFixed(2)}, ${m.pose_y!.toFixed(2)})${zone} — ${desc}`;
    });

    return encodeResult({
      ok: true,
      message: `${results.length} memories within ${radius_m}m:\n\n${lines.join('\n')}`,
    });
  },
};
