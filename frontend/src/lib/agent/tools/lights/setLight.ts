import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { wrapStructuredAction } from '../shared/wrap-action';
import type { StructuredToolResult } from '../shared/result';

const schema = z.object({
  on: z.boolean().describe('true = turn light on, false = turn light off.'),
});

export const setLight: AgentToolDefinition<typeof schema> = {
  name: 'set_light',
  category: 'lights',
  description:
    "Turn the robot LED light on or off. Check [state].light first — don't call with the value it already has.",
  schema,
  handler: async (ctx, { on }): Promise<StructuredToolResult> => {
    const result = await wrapStructuredAction(
      ctx,
      on ? 'lightOn' : 'lightOff',
      {
        successMessage: on ? 'Light turned on.' : 'Light turned off.',
        failureCode: 'light_toggle_failed',
      }
    );
    if (result.ok) ctx.markState?.({ light: on });
    return result;
  },
};
