import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const armSchema = z.object({
  type: z
    .enum(['vision', 'speech'])
    .describe(
      'vision = check a visual condition on the live camera every interval_s; speech = fire when the robot hears speech.'
    ),
  condition: z
    .string()
    .optional()
    .describe(
      'For vision: the condition in plain language, phrased to be visually checkable ("a person is visible", "the door ahead is open"). Required for vision.'
    ),
  interval_s: z
    .number()
    .min(10)
    .max(600)
    .optional()
    .describe('Vision check interval in seconds. Default 20. Each check costs one Gemini call — use the longest interval the mission tolerates.'),
  keyword: z
    .string()
    .optional()
    .describe('For speech: only fire when the transcript contains this word/phrase. Omit to fire on any speech.'),
  once: z
    .boolean()
    .optional()
    .describe('Auto-disarm after the first fire. Default true. Set false for "every time Y happens" missions.'),
});

export const armWatch: AgentToolDefinition<typeof armSchema> = {
  name: 'arm_watch',
  category: 'state',
  description:
    'Arm a standing watch that fires an event to you when a condition becomes true — the core of "do X until Y" and "whenever Y happens do Z" missions. While armed, you do NOT need to check the condition yourself: continue the mission (patrol_coverage, explore, wait, …) and you will receive a "[watch triggered]" message the moment it fires, including during long-running tools. Vision watches check the live front camera with a dedicated model call every interval_s. Watches persist across turns until fired (once=true) or disarmed.',
  schema: armSchema,
  readOnly: true,
  handler: async (context, { type, condition, interval_s, keyword, once }) => {
    if (!context.watchers) {
      return encodeResult({
        ok: false,
        code: 'watch_unavailable',
        detail: 'Watch system not initialized (non-Gemini provider or old session).',
      });
    }
    if (type === 'vision') {
      if (!condition) {
        return encodeResult({
          ok: false,
          code: 'missing_condition',
          detail: 'Vision watches require a condition.',
        });
      }
      if (!context.geminiApiKey) {
        return encodeResult({
          ok: false,
          code: 'requires_gemini',
          detail: 'Vision watches need a Gemini API key.',
        });
      }
      const info = context.watchers.arm({
        type: 'vision',
        condition,
        intervalS: interval_s,
        once,
      });
      return encodeResult({
        ok: true,
        message: `Watch ${info.id} armed — ${info.description}. Continue the mission; you will be notified when it fires.`,
        post_state: { watch_id: info.id },
      });
    }
    const info = context.watchers.arm({ type: 'speech', keyword, once });
    return encodeResult({
      ok: true,
      message: `Watch ${info.id} armed — ${info.description}. Continue the mission; you will be notified when the robot hears it.`,
      post_state: { watch_id: info.id },
    });
  },
};

const disarmSchema = z.object({
  watch_id: z
    .string()
    .optional()
    .describe('Watch id from arm_watch. Omit to disarm ALL watches.'),
});

export const disarmWatch: AgentToolDefinition<typeof disarmSchema> = {
  name: 'disarm_watch',
  category: 'state',
  description:
    'Disarm a standing watch (or all watches). Call when the mission ends or the condition no longer matters.',
  schema: disarmSchema,
  readOnly: true,
  handler: async (context, { watch_id }) => {
    if (!context.watchers) {
      return encodeResult({
        ok: false,
        code: 'watch_unavailable',
        detail: 'Watch system not initialized.',
      });
    }
    if (!watch_id) {
      context.watchers.disarmAll();
      return encodeResult({ ok: true, message: 'All watches disarmed.' });
    }
    const removed = context.watchers.disarm(watch_id);
    return encodeResult(
      removed
        ? { ok: true, message: `Watch ${watch_id} disarmed.` }
        : {
            ok: false,
            code: 'not_found',
            detail: `No armed watch with id ${watch_id}.`,
          }
    );
  },
};
