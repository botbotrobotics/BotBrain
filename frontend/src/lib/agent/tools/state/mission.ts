import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const planSchema = z.object({
  subtasks: z
    .array(z.string())
    .min(1)
    .max(20)
    .describe('Ordered list of short subtask labels (one line each).'),
});

export const setMissionPlan: AgentToolDefinition<typeof planSchema> = {
  name: 'set_mission_plan',
  category: 'state',
  description:
    'Declare the subtask plan for a multi-step mission so the user sees live progress. Call this FIRST when a request needs more than ~2 physical steps, then keep it updated with update_subtask as you work. Calling it again replaces the plan.',
  schema: planSchema,
  readOnly: true,
  handler: async (context, { subtasks }) => {
    context.onMissionEvent?.({ type: 'plan', subtasks });
    return encodeResult({
      ok: true,
      message: `Mission plan set (${subtasks.length} subtasks). Remember to call update_subtask as you progress.`,
    });
  },
};

const updateSchema = z.object({
  index: z
    .number()
    .int()
    .min(0)
    .describe('Zero-based index of the subtask in the plan.'),
  status: z
    .enum(['pending', 'running', 'passed', 'failed', 'skipped'])
    .describe('New status.'),
  note: z.string().optional().describe('Short note (e.g. why it failed/was skipped).'),
});

export const updateSubtask: AgentToolDefinition<typeof updateSchema> = {
  name: 'update_subtask',
  category: 'state',
  description:
    'Update the status of one subtask in the mission plan (set via set_mission_plan). Mark it "running" when you start it, "passed" only after verification, "failed"/"skipped" with a note otherwise.',
  schema: updateSchema,
  readOnly: true,
  handler: async (context, { index, status, note }) => {
    context.onMissionEvent?.({ type: 'subtask_status', index, status, note });
    return encodeResult({
      ok: true,
      message: `Subtask ${index + 1} → ${status}${note ? ` (${note})` : ''}.`,
    });
  },
};
