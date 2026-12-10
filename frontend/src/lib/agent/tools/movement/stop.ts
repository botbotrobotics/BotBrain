import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { wrapStructuredAction } from '../shared/wrap-action';
import type { StructuredToolResult } from '../shared/result';

export const stop: AgentToolDefinition = {
  name: 'stop',
  category: 'movement',
  description:
    'Immediately stop whatever the robot is doing: cancels any in-progress navigation AND halts active motion. Use when the user says "stop", "halt", "cancel", "wait", or when an ongoing action needs to be aborted. Idempotent — safe to call even if nothing is running.',
  schema: z.object({}),
  handler: async (ctx): Promise<StructuredToolResult> => {
    // Always try to cancel navigation first — cheap and always safe.
    try {
      ctx.cancelNavigation();
    } catch {
      // ignore
    }
    return wrapStructuredAction(ctx, 'stopMove', {
      successMessage: 'All motion stopped and navigation cancelled.',
      failureCode: 'stop_failed',
      failureSuggestion:
        'Try set_emergency_stop({enabled: true}) as a harder stop, then inform the user.',
    });
  },
};
