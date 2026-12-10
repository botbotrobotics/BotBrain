import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  seconds: z
    .number()
    .min(1)
    .max(7200)
    .optional()
    .describe('Maximum seconds to wait. Default 600 (10 min), max 7200 (2 h).'),
  battery_at_least_percent: z
    .number()
    .min(5)
    .max(100)
    .optional()
    .describe('Also stop waiting once battery reaches this level — use while the robot is charging, before resuming a mission.'),
});

/**
 * Local, zero-LLM-cost waiting. Resolves on the FIRST of: an agent event
 * (watch trigger or user message), the battery threshold, the timeout, or
 * abort. This is how missions idle for minutes/hours without burning
 * iterations or quota.
 */
export const wait: AgentToolDefinition<typeof schema> = {
  name: 'wait',
  category: 'planning',
  description:
    'Wait in place without consuming mission iterations or model quota. Ends early the moment a watch fires or the user sends a message — so "wait until someone speaks" = arm_watch(speech) then wait. With battery_at_least_percent, use while the robot is on its charger to wait for it to recharge before resuming. Returns why the wait ended.',
  schema,
  handler: async (context, { seconds, battery_at_least_percent }) => {
    const maxMs = (seconds ?? 600) * 1000;
    const start = Date.now();
    const signal = context.abortRef.current?.signal;
    const POLL_MS = 1000;

    while (Date.now() - start < maxMs) {
      if (signal?.aborted) {
        return encodeResult({
          ok: false,
          code: 'aborted',
          detail: `Wait aborted after ${Math.round((Date.now() - start) / 1000)}s.`,
        });
      }
      if (context.hasPendingAgentEvents?.()) {
        return encodeResult({
          ok: true,
          message: `Wait ended after ${Math.round((Date.now() - start) / 1000)}s — an event or user message arrived. Read it and react.`,
          post_state: { reason: 'event' },
        });
      }
      if (battery_at_least_percent !== undefined) {
        const battery = context.getBatteryState();
        if (battery && battery.percentage >= battery_at_least_percent) {
          return encodeResult({
            ok: true,
            message: `Battery reached ${Math.round(battery.percentage)}% (target ${battery_at_least_percent}%) after ${Math.round((Date.now() - start) / 1000)}s.`,
            post_state: { reason: 'battery', percentage: battery.percentage },
          });
        }
      }
      await new Promise((resolve) => setTimeout(resolve, POLL_MS));
    }

    return encodeResult({
      ok: true,
      message: `Waited the full ${Math.round(maxMs / 1000)}s — no events fired${battery_at_least_percent !== undefined ? `, battery did not reach ${battery_at_least_percent}%` : ''}.`,
      post_state: { reason: 'timeout' },
    });
  },
};
