import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  limit: z
    .number()
    .optional()
    .default(10)
    .describe('Max results (default 10)'),
  zone: z
    .string()
    .optional()
    .describe('Filter by zone label: "kitchen", "hallway", etc.'),
});

export const listMemories: AgentToolDefinition<typeof schema> = {
  name: 'list_memories',
  category: 'memory',
  description:
    'List spatial memories, optionally filtered by zone. Returns most recent first. Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { limit, zone }) => {
    const service = context.spatialMemoryService;
    if (!service) {
      return encodeResult({
        ok: false,
        code: 'memory_unavailable',
        detail: 'Spatial memory service not initialized.',
      });
    }

    const results = await service.listMemories({ limit, zone });

    if (results.length === 0) {
      return encodeResult({
        ok: true,
        message: zone
          ? `No memories found in zone "${zone}".`
          : 'No spatial memories stored yet. Use save_memory or enable capture to start building spatial memory.',
      });
    }

    const lines = results.map((m, i) => {
      const pose =
        m.pose_x != null && m.pose_y != null
          ? `(${m.pose_x.toFixed(2)}, ${m.pose_y.toFixed(2)})`
          : 'no pose';
      const zone = m.zone_label ? ` [${m.zone_label}]` : '';
      const desc =
        m.description.length > 50
          ? m.description.slice(0, 50) + '…'
          : m.description;
      const ts = new Date(m.created_at).toLocaleString();
      return `${i + 1}. ${pose}${zone} — ${desc} (${ts}) id:${m.id}`;
    });

    return encodeResult({
      ok: true,
      message: `${results.length} memories${zone ? ` in "${zone}"` : ''}:\n\n${lines.join('\n')}`,
    });
  },
};
