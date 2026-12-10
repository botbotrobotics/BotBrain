import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  place_name: z
    .string()
    .describe('The exact name of the saved location to navigate to.'),
});

export const goToPlace: AgentToolDefinition<typeof schema> = {
  name: 'go_to_place',
  category: 'navigation',
  description:
    'Navigate the robot to a named saved location. Use the exact place name from the available locations list.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { place_name }) => {
    if (!context.isOnline) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'Robot is not connected.',
      });
    }

    const place = context.places.find(
      (p) => p.name.toLowerCase() === place_name.toLowerCase()
    );
    if (!place) {
      const available = context.places.map((p) => p.name).join(', ');
      return encodeResult({
        ok: false,
        code: 'place_not_found',
        detail: `Place "${place_name}" not found. Available: ${available || 'none'}.`,
        suggestion:
          'Ask the user which place they meant, or use one from the list above.',
      });
    }

    const onAbort = () => context.cancelNavigation();
    const signal = context.abortRef.current?.signal;
    signal?.addEventListener('abort', onAbort, { once: true });

    try {
      const result = await context.navigateToPoint(place.x, place.y, place.theta);
      if (result.success) {
        const pose = context.getCurrentPose();
        return encodeResult({
          ok: true,
          message: `Arrived at "${place.name}".`,
          post_state: pose ? { pose } : undefined,
        });
      }
      const errorMsg = result.error?.message || 'unknown error';
      const low = errorMsg.toLowerCase();
      if (low.includes('cancel') || low.includes('timed out')) {
        return encodeResult({
          ok: false,
          code: 'nav_cancelled_or_timeout',
          detail: `Navigation to "${place.name}" was cancelled or timed out.`,
          suggestion:
            'Retry once; if it fails again, check for obstacles or ask the user.',
        });
      }
      return encodeResult({
        ok: false,
        code: 'nav_failed',
        detail: errorMsg,
        suggestion:
          'Try turn 20° then a short move_relative forward, or pick a different place.',
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'nav_failed',
        detail: err?.message || 'unknown error',
      });
    } finally {
      signal?.removeEventListener('abort', onAbort);
    }
  },
};
