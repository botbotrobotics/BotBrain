import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  section: z
    .string()
    .describe(
      'Section name (e.g. "plan", "progress", "notes"). Overwrites existing content.'
    ),
  content: z
    .string()
    .describe('The full content of the section. Pass empty string to delete.'),
});

export const scratchpadWrite: AgentToolDefinition<typeof schema> = {
  name: 'scratchpad_write',
  category: 'state',
  description:
    'Write or update a section of the mission scratchpad. Use for persistent mission state: the plan, progress, observations, decisions. The scratchpad is replayed to you under [state] every turn, so it survives long missions better than in-turn memory. Pass an empty content string to delete a section.',
  schema,
  handler: async (context, { section, content }) => {
    if (!context.scratchpad) {
      return encodeResult({
        ok: false,
        code: 'scratchpad_unavailable',
        detail: 'Scratchpad not available in this environment.',
      });
    }
    context.scratchpad.write(section, content);
    return encodeResult({
      ok: true,
      message: `Scratchpad section "${section}" updated.`,
    });
  },
};
