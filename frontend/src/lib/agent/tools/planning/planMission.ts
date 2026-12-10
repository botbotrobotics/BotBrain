import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  goal: z.string().describe("The user's high-level goal in natural language."),
  constraints: z
    .array(z.string())
    .optional()
    .describe('Optional constraints (battery budget, time budget, rooms to avoid, etc.)'),
});

export const planMission: AgentToolDefinition<typeof schema> = {
  name: 'plan_mission',
  category: 'planning',
  description:
    'Decompose a complex, long-horizon, or open-ended goal into a short numbered plan and write it to the scratchpad under section "plan". Call this FIRST for any goal requiring more than ~5 steps or spanning multiple capabilities (e.g. "patrol the 3 rooms and tell me what changed"). Skip for simple one-shot requests. Returns the plan text.',
  schema,
  handler: async (context, { goal, constraints }) => {
    if (!context.planMission) {
      return encodeResult({
        ok: false,
        code: 'planner_unavailable',
        detail: 'Planner not available in this environment.',
      });
    }
    try {
      const plan = await context.planMission(goal, constraints);
      context.scratchpad?.write('plan', plan);
      context.scratchpad?.write('progress', 'Plan drafted. Starting execution.');
      return encodeResult({
        ok: true,
        message: `Plan drafted and saved to scratchpad:\n${plan}`,
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'planner_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
