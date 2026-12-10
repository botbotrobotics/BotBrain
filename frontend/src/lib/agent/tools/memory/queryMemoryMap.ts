import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { getConfig } from '@/utils/config';

const schema = z.object({
  query: z
    .string()
    .describe(
      'What to search for across the spatial map: "chairs", "plants", "bright areas", "doorways"'
    ),
  top_n: z
    .number()
    .optional()
    .default(10)
    .describe('Max locations to return (default 10)'),
});

export const queryMemoryMap: AgentToolDefinition<typeof schema> = {
  name: 'query_memory_map',
  category: 'memory',
  description:
    'VLMaps-inspired spatial heatmap query. Returns ALL locations matching the query ranked by similarity — use for spatial reasoning like "where are most of the chairs?" or to find the best match across the entire mapped area. Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { query, top_n }) => {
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
        detail: 'OpenAI API key required for semantic search.',
      });
    }

    const results = await service.queryHeatmap(query, openaiKey, top_n);

    if (results.length === 0) {
      return encodeResult({
        ok: true,
        message: `No spatial memory matches for "${query}". The environment may not have been captured in that area yet.`,
      });
    }

    const lines = results.map((r, i) => {
      const zone = r.zone_label ? ` [${r.zone_label}]` : '';
      const desc =
        r.description.length > 60
          ? r.description.slice(0, 60) + '…'
          : r.description;
      return `${i + 1}. (${r.pose_x.toFixed(2)}, ${r.pose_y.toFixed(2)}) sim=${r.similarity.toFixed(2)}${zone} — ${desc}`;
    });

    const best = results[0];
    const summary = `Best match for "${query}": (${best.pose_x.toFixed(2)}, ${best.pose_y.toFixed(2)}) with similarity ${best.similarity.toFixed(2)}${best.zone_label ? ` in ${best.zone_label}` : ''}`;

    return encodeResult({
      ok: true,
      message: `Spatial heatmap for "${query}" — ${results.length} locations:\n\n${lines.join('\n')}\n\n${summary}`,
    });
  },
};
