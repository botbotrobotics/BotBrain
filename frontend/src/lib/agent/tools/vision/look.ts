import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  question: z
    .string()
    .optional()
    .describe(
      'Optional question to answer about the current camera view (VQA). Omit for a general description of what the robot sees.'
    ),
  wait_for: z
    .string()
    .optional()
    .describe(
      'Optional object description to watch for — polls the camera until it appears (e.g. "person", "red ball", "dog"). Requires `question` to be omitted.'
    ),
  timeout_s: z
    .number()
    .int()
    .min(1)
    .max(300)
    .optional()
    .describe(
      'Only used with `wait_for`. Seconds to wait before giving up. Default 60, max 300.'
    ),
  poll_interval_s: z
    .number()
    .min(0.5)
    .max(10)
    .optional()
    .describe(
      'Only used with `wait_for`. Seconds between frames. Default 2, min 0.5, max 10.'
    ),
});

export const look: AgentToolDefinition<typeof schema> = {
  name: 'look',
  category: 'vision',
  description:
    'Single tool for anything camera-based. (1) No args → general caption of the current view. (2) With `question` → ask a specific question about the view. (3) With `wait_for` → poll the camera until the described object appears or timeout. Do NOT use run_script for "wait until X appears" — use look with wait_for. Replaces the old take_photo / ask_vision / detect_objects / watch_for tools.',
  schema,
  readOnly: true,
  handler: async (context, args) => {
    if (!context.isOnline) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'Robot is not connected.',
      });
    }

    const { question, wait_for, timeout_s, poll_interval_s } = args;

    // Mode 3: wait_for — polling detect loop
    if (wait_for) {
      if (question) {
        return encodeResult({
          ok: false,
          code: 'bad_args',
          detail: 'Pass either `question` OR `wait_for`, not both.',
          suggestion:
            'For "wait until X and then tell me what it looks like", call look with wait_for first, then look with question.',
        });
      }
      const timeoutMs = (timeout_s ?? 60) * 1000;
      const intervalMs = (poll_interval_s ?? 2) * 1000;
      const start = Date.now();
      const signal = context.abortRef.current?.signal;
      let frames = 0;

      while (Date.now() - start < timeoutMs) {
        if (signal?.aborted) {
          return encodeResult({
            ok: false,
            code: 'aborted',
            detail: 'look was aborted by user.',
          });
        }
        frames++;
        try {
          const result = await context.callDetect(wait_for);
          if (result?.success && (result.objects?.length || 0) > 0) {
            return encodeResult({
              ok: true,
              message: `Detected "${wait_for}" after ${frames} frame(s) / ${(
                (Date.now() - start) /
                1000
              ).toFixed(1)}s.`,
              post_state: { frames, count: result.objects?.length || 0 },
            });
          }
        } catch {
          // ignore per-frame errors and keep polling
        }
        const elapsed = Date.now() - start;
        const remaining = timeoutMs - elapsed;
        if (remaining <= 0) break;
        await new Promise<void>((resolve, reject) => {
          const t = setTimeout(() => {
            signal?.removeEventListener('abort', onAbort);
            resolve();
          }, Math.min(intervalMs, remaining));
          const onAbort = () => {
            clearTimeout(t);
            reject(new Error('Aborted by user'));
          };
          signal?.addEventListener('abort', onAbort, { once: true });
        }).catch(() => {});
      }

      return encodeResult({
        ok: false,
        code: 'look_timeout',
        detail: `No "${wait_for}" detected after ${frames} frame(s) / ${(timeoutMs / 1000).toFixed(0)}s.`,
        suggestion:
          'Tell the user nothing was seen, or ask if they want to keep watching.',
      });
    }

    // Mode 2: VQA
    if (question) {
      try {
        const result = await context.callQuery(question, false);
        if (result?.success && result.answer) {
          return encodeResult({ ok: true, message: result.answer });
        }
        return encodeResult({
          ok: false,
          code: 'vqa_failed',
          detail: result?.error || 'Vision query returned no answer.',
          suggestion: 'Retry once, or switch to a plain look (no question).',
        });
      } catch (err: any) {
        return encodeResult({
          ok: false,
          code: 'vqa_failed',
          detail: err?.message || 'unknown error',
        });
      }
    }

    // Mode 1: caption
    try {
      const result = await context.callCaption();
      if (result?.success && result.caption) {
        return encodeResult({ ok: true, message: result.caption });
      }
      return encodeResult({
        ok: false,
        code: 'caption_failed',
        detail: result?.error || 'Could not capture image.',
        suggestion:
          'Check camera is online; retry once, then tell the user if it still fails.',
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'caption_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
