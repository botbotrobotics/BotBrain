import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { SAFETY_LIMITS } from '../shared/safety';

const schema = z.object({
  distance: z.number().describe('Distance in meters to move.'),
  direction: z
    .enum(['forward', 'backward', 'left', 'right'])
    .describe("Direction relative to the robot's current facing."),
});

export const moveRelative: AgentToolDefinition<typeof schema> = {
  name: 'move_relative',
  category: 'navigation',
  description:
    'Move the robot a specific distance in a direction relative to its current facing. Use for commands like "move 1m forward", "go back 2 meters", "move 0.5m left".',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { distance, direction }) => {
    if (!context.isOnline) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'Robot is not connected.',
      });
    }

    if (Math.abs(distance) > SAFETY_LIMITS.MAX_RELATIVE_MOVE_METERS) {
      return encodeResult({
        ok: false,
        code: 'distance_exceeds_limit',
        detail: `Requested ${distance}m exceeds per-call max of ${SAFETY_LIMITS.MAX_RELATIVE_MOVE_METERS}m.`,
        suggestion: `Break the move into chunks of ${SAFETY_LIMITS.MAX_RELATIVE_MOVE_METERS}m or less and chain them.`,
      });
    }

    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Cannot determine current robot position.',
        suggestion: 'Ask the user to localize the robot on the map before moving.',
      });
    }

    let angleOffset = 0;
    switch (direction) {
      case 'forward':
        angleOffset = 0;
        break;
      case 'backward':
        angleOffset = Math.PI;
        break;
      case 'left':
        angleOffset = Math.PI / 2;
        break;
      case 'right':
        angleOffset = -Math.PI / 2;
        break;
    }

    const moveAngle = pose.theta + angleOffset;
    const targetX = pose.x + distance * Math.cos(moveAngle);
    const targetY = pose.y + distance * Math.sin(moveAngle);

    const onAbort = () => context.cancelNavigation();
    const signal = context.abortRef.current?.signal;
    signal?.addEventListener('abort', onAbort, { once: true });

    try {
      const result = await context.navigateToPoint(targetX, targetY, pose.theta);
      if (result.success) {
        const newPose = context.getCurrentPose();
        return encodeResult({
          ok: true,
          message: `Moved ${distance}m ${direction}.`,
          post_state: newPose ? { pose: newPose } : undefined,
        });
      }
      const errorMsg = result.error?.message || 'unknown error';
      const low = errorMsg.toLowerCase();
      if (low.includes('cancel') || low.includes('timed out')) {
        return encodeResult({
          ok: false,
          code: 'nav_cancelled_or_timeout',
          detail: 'Movement was cancelled or timed out.',
          suggestion:
            'Try a shorter move_relative distance; an obstacle may be blocking the path.',
        });
      }
      return encodeResult({
        ok: false,
        code: 'obstacle_or_path_failed',
        detail: errorMsg,
        suggestion:
          'Try turn 30° then move_relative with a smaller distance (e.g. 0.5m).',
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
