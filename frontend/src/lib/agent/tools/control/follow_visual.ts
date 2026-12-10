import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { groundPointFromER } from '../../perception/ground-point';

const schema = z.object({
  description: z.string().describe('What to follow (e.g. "the person", "the orange ball").'),
  max_steps: z.number().int().min(1).max(20).optional().describe('Default 5.'),
  step_distance_m: z.number().min(0.1).max(2).optional().describe('Default 0.5m.'),
});

export const followVisual: AgentToolDefinition<typeof schema> = {
  name: 'follow_visual',
  category: 'control',
  description:
    'Track-and-follow loop: each step uses Gemini ER 1.6 to point at the target, rotates to face it, then steps forward. Stops on lost target, abort, low battery, or obstacle. Read-only at the LLM level — the loop runs inside the tool.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { description, max_steps, step_distance_m }) => {
    if (!context.isOnline) {
      return encodeResult({ ok: false, code: 'offline', detail: 'Robot is not connected.' });
    }
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'follow_visual needs a Gemini API key.',
      });
    }
    const steps = max_steps ?? 5;
    const stepDist = step_distance_m ?? 0.5;
    const signal = context.abortRef.current?.signal;
    let completed = 0;
    let lastLabel = description;

    for (let i = 0; i < steps; i++) {
      if (signal?.aborted) {
        return encodeResult({
          ok: false,
          code: 'aborted',
          detail: `Aborted after ${completed} step(s).`,
        });
      }
      const pose = context.getCurrentPose();
      if (!pose) {
        return encodeResult({
          ok: false,
          code: 'not_localized',
          detail: 'Lost localization mid-follow.',
        });
      }
      let point;
      try {
        point = await groundPointFromER(context, description);
      } catch (err: any) {
        return encodeResult({
          ok: false,
          code: 'point_failed',
          detail: err?.message || 'unknown',
        });
      }
      if (!point) {
        return encodeResult({
          ok: completed > 0,
          code: 'lost_target',
          detail: `Lost "${description}" after ${completed} step(s).`,
        } as any);
      }
      lastLabel = point.label;

      // With a measured distance, stop once we are close instead of blindly
      // stepping into the target.
      const STANDOFF_M = 1.0;
      if (point.method === 'depth' && point.distanceM <= STANDOFF_M + 0.2) {
        return encodeResult({
          ok: true,
          message: `Caught up with "${point.label}" — now ${point.distanceM.toFixed(1)}m away after ${completed} step(s).`,
          post_state: { stepsCompleted: completed, distanceM: point.distanceM },
        });
      }
      const stepThisRound =
        point.method === 'depth'
          ? Math.min(stepDist, Math.max(0.1, point.distanceM - STANDOFF_M))
          : stepDist;

      const bearing = point.bearingRad;
      const theta = pose.theta + bearing;
      const tx = pose.x + stepThisRound * Math.cos(theta);
      const ty = pose.y + stepThisRound * Math.sin(theta);

      const onAbort = () => context.cancelNavigation();
      signal?.addEventListener('abort', onAbort, { once: true });
      let result;
      try {
        result = await context.navigateToPoint(tx, ty, theta);
      } catch (err: any) {
        return encodeResult({
          ok: false,
          code: 'nav_failed',
          detail: err?.message || 'unknown',
        });
      } finally {
        signal?.removeEventListener('abort', onAbort);
      }
      if (!result.success) {
        return encodeResult({
          ok: false,
          code: 'obstacle_or_path_failed',
          detail: result.error?.message || 'navigation step failed',
          suggestion: 'Tell the user the path is blocked.',
        });
      }
      completed++;
    }
    return encodeResult({
      ok: true,
      message: `Followed "${lastLabel}" for ${completed} step(s) of ${stepDist}m.`,
      post_state: { stepsCompleted: completed },
    });
  },
};
