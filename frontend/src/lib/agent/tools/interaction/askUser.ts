import { z } from 'zod';
import type { AgentToolDefinition } from '../types';

const schema = z.object({
  question: z.string().describe('The question to ask.'),
  suggestions: z
    .array(z.string())
    .optional()
    .describe('Up to 5 quick-reply options shown as chips.'),
});

export const askUser: AgentToolDefinition<typeof schema> = {
  name: 'ask_user',
  category: 'interaction',
  description:
    'Ask the user a clarifying question and wait for their answer. Use sparingly — only when a concrete parameter is missing and guessing would be wrong (e.g. which of several matching sounds). Do NOT use for confirmation of obvious, reversible actions — just do them.',
  schema,
  handler: async (context, { question, suggestions }) => {
    if (!context.askUser)
      return 'Error: ask_user is not available in this environment.';
    try {
      const answer = await context.askUser({ question, suggestions });
      return `User answered: ${answer}`;
    } catch (err: any) {
      return `Error: question cancelled — ${err?.message || 'unknown error'}.`;
    }
  },
};
