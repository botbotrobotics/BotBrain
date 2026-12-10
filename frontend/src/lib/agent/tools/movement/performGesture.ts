import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { wrapStructuredAction } from '../shared/wrap-action';
import type { StructuredToolResult } from '../shared/result';

const schema = z.object({
  gesture: z
    .enum(['wave', 'dance', 'stretch'])
    .describe(
      '"wave" = wave hello, "dance" = short dance routine, "stretch" = stretch body.'
    ),
});

export const performGesture: AgentToolDefinition<typeof schema> = {
  name: 'perform_gesture',
  category: 'movement',
  description:
    'Have the robot perform an expressive gesture. Use for "say hi / wave", "dance for us", "stretch". On Go2 these require the robot to be in balance_stand first — check [state].posture and call set_posture("balance") first if needed.',
  schema,
  requiresBatterySafe: true,
  handler: async (ctx, { gesture }): Promise<StructuredToolResult> => {
    const actionName = gesture === 'wave' ? 'hello' : gesture;
    return wrapStructuredAction(ctx, actionName, {
      successMessage: `Performed ${gesture}.`,
      failureCode: 'gesture_failed',
      failureSuggestion:
        'Ensure [state].posture is balance_stand before retrying; on Go2 gestures require balance mode.',
    });
  },
};
