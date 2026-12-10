import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  degrees: z
    .number()
    .describe(
      'Degrees to rotate. Positive = left (counter-clockwise), negative = right (clockwise). E.g. 90 for left 90°, -90 for right 90°, 180 for turn around.'
    ),
});

export const turn: AgentToolDefinition<typeof schema> = {
  name: 'turn',
  category: 'navigation',
  description:
    'Rotate the robot in place by a given number of degrees. Use for "turn left 90", "turn right", "turn around", "rotate 180 degrees". Positive = left, negative = right.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { degrees }) => {
    if (!context.isOnline) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'Robot is not connected.',
      });
    }

    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot is not localized on the map.',
        suggestion: 'Ask the user to localize the robot before turning.',
      });
    }

    const radians = (degrees * Math.PI) / 180;
    const targetTheta = pose.theta + radians;

    const onAbort = () => context.cancelNavigation();
    const signal = context.abortRef.current?.signal;
    signal?.addEventListener('abort', onAbort, { once: true });

    try {
      const result = await context.navigateToPoint(pose.x, pose.y, targetTheta);
      if (result.success) {
        const dir = degrees > 0 ? 'left' : 'right';
        return encodeResult({
          ok: true,
          message: `Turned ${Math.abs(degrees)}° ${dir}.`,
        });
      }
      const errorMsg = result.error?.message || 'unknown error';
      const low = errorMsg.toLowerCase();
      if (low.includes('cancel') || low.includes('timed out')) {
        return encodeResult({
          ok: false,
          code: 'turn_cancelled_or_timeout',
          detail: 'Turn was cancelled or timed out.',
          suggestion: 'Retry with a smaller angle.',
        });
      }
      return encodeResult({
        ok: false,
        code: 'turn_failed',
        detail: errorMsg,
        suggestion: 'Try a smaller turn, or check for obstacles.',
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'turn_failed',
        detail: err?.message || 'unknown error',
      });
    } finally {
      signal?.removeEventListener('abort', onAbort);
    }
  },
};
