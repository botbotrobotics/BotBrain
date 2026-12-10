import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  id: z.string().describe('UUID of the memory to delete'),
});

export const forgetMemory: AgentToolDefinition<typeof schema> = {
  name: 'forget_memory',
  category: 'memory',
  description:
    'Delete a specific spatial memory by ID. Removes both the database record and the stored image.',
  schema,
  readOnly: false,
  handler: async (context, { id }) => {
    const service = context.spatialMemoryService;
    if (!service) {
      return encodeResult({
        ok: false,
        code: 'memory_unavailable',
        detail: 'Spatial memory service not initialized.',
      });
    }

    const ok = await service.deleteMemory(id);
    if (!ok) {
      return encodeResult({
        ok: false,
        code: 'delete_failed',
        detail: `Failed to delete memory ${id}. It may not exist or belong to another user.`,
      });
    }

    return encodeResult({
      ok: true,
      message: `Memory ${id} deleted.`,
    });
  },
};
