import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { wrapStructuredAction } from '../shared/wrap-action';
import type { StructuredToolResult } from '../shared/result';

const schema = z.object({
  enabled: z
    .boolean()
    .describe(
      'true = activate emergency stop (locks the robot and halts all motion). false = release emergency stop (allow movement again).'
    ),
});

export const setEmergencyStop: AgentToolDefinition<typeof schema> = {
  name: 'set_emergency_stop',
  category: 'safety',
  description:
    'Activate or release the emergency stop. Check [state].estop first — do NOT toggle it to the value it already has. Use `true` for urgent "stop now" requests that need a hard lock (regular "stop" should use the stop tool). Use `false` only when the user explicitly wants to resume after an e-stop.',
  schema,
  handler: async (ctx, { enabled }): Promise<StructuredToolResult> => {
    const result = await wrapStructuredAction(
      ctx,
      enabled ? 'emergencyOn' : 'emergencyOff',
      {
        successMessage: enabled
          ? 'Emergency stop activated — robot is locked.'
          : 'Emergency stop released — robot can move again.',
        failureCode: 'estop_toggle_failed',
      }
    );
    if (result.ok) ctx.markState?.({ estop: enabled });
    return result;
  },
};
