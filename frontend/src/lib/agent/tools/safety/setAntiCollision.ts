import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { wrapStructuredAction } from '../shared/wrap-action';
import type { StructuredToolResult } from '../shared/result';

const schema = z.object({
  enabled: z
    .boolean()
    .describe('true = enable obstacle avoidance. false = disable it.'),
});

export const setAntiCollision: AgentToolDefinition<typeof schema> = {
  name: 'set_anti_collision',
  category: 'safety',
  description:
    'Enable or disable obstacle avoidance. Check [state].anti_collision first — do NOT call with the value it already has. Anti-collision should stay ON by default; only disable it on explicit user request (e.g. squeezing through a tight spot).',
  schema,
  handler: async (ctx, { enabled }): Promise<StructuredToolResult> => {
    const result = await wrapStructuredAction(
      ctx,
      enabled ? 'antiCollisionOn' : 'antiCollisionOff',
      {
        successMessage: enabled
          ? 'Anti-collision enabled.'
          : 'Anti-collision disabled.',
        failureCode: 'anti_collision_toggle_failed',
      }
    );
    if (result.ok) ctx.markState?.({ antiCollision: enabled });
    return result;
  },
};
