import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  x: z.number().describe('Target X coordinate in meters (map frame)'),
  y: z.number().describe('Target Y coordinate in meters (map frame)'),
  face_x: z
    .number()
    .optional()
    .describe(
      'X coordinate of the point the robot should FACE after arriving. Set this to the memory pose_x so the robot looks AT the object.'
    ),
  face_y: z
    .number()
    .optional()
    .describe(
      'Y coordinate of the point the robot should FACE after arriving. Set this to the memory pose_y so the robot looks AT the object.'
    ),
  stop_distance_m: z
    .number()
    .optional()
    .default(0)
    .describe(
      'Stop this many meters before the target, along the approach vector. Use the estimated object distance from recall_memory to avoid driving on top of the object. 0 = go to exact coordinates.'
    ),
});

export const goToCoordinates: AgentToolDefinition<typeof schema> = {
  name: 'go_to_coordinates',
  category: 'memory',
  description:
    'Navigate to exact (x, y) map coordinates using nav2, then orient to face a target point. Use with recall_memory results: set (x, y) to memory pose, face_x/face_y to where the object is, and stop_distance_m to stay at a comfortable viewing distance.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { x, y, face_x, face_y, stop_distance_m }) => {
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
        detail: 'Robot pose unknown — cannot navigate to coordinates.',
        suggestion: 'Ask the user to localize the robot on the map first.',
      });
    }

    // If stop_distance_m > 0, compute an offset position along the approach vector
    let navX = x;
    let navY = y;
    if (stop_distance_m > 0) {
      const dx = x - pose.x;
      const dy = y - pose.y;
      const totalDist = Math.sqrt(dx * dx + dy * dy);
      if (totalDist > stop_distance_m) {
        const ratio = (totalDist - stop_distance_m) / totalDist;
        navX = pose.x + dx * ratio;
        navY = pose.y + dy * ratio;
      }
      // If we're already closer than stop_distance_m, don't move forward
    }

    // Compute the final heading: face toward face_x/face_y if provided,
    // otherwise face toward the original target (x, y)
    const lookAtX = face_x ?? x;
    const lookAtY = face_y ?? y;
    const facingTheta = Math.atan2(lookAtY - navY, lookAtX - navX);

    const dist = Math.sqrt(Math.pow(navX - pose.x, 2) + Math.pow(navY - pose.y, 2));

    const onAbort = () => context.cancelNavigation();
    const signal = context.abortRef.current?.signal;
    signal?.addEventListener('abort', onAbort, { once: true });

    try {
      const result = await context.navigateToPoint(navX, navY, facingTheta);
      if (result.success) {
        const newPose = context.getCurrentPose();
        const facingDesc =
          face_x != null && face_y != null
            ? ` Facing toward (${lookAtX.toFixed(2)}, ${lookAtY.toFixed(2)}).`
            : '';
        const stopDesc =
          stop_distance_m > 0 ? ` Stopped ${stop_distance_m.toFixed(1)}m before target.` : '';
        return encodeResult({
          ok: true,
          message: `Arrived at (${navX.toFixed(2)}, ${navY.toFixed(2)}).${stopDesc}${facingDesc} Distance traveled: ~${dist.toFixed(1)}m.`,
          post_state: newPose ? { pose: newPose } : undefined,
        });
      }
      const errorMsg = result.error?.message || 'unknown error';
      const low = errorMsg.toLowerCase();
      if (low.includes('cancel') || low.includes('timed out')) {
        return encodeResult({
          ok: false,
          code: 'nav_cancelled_or_timeout',
          detail: `Navigation to (${navX.toFixed(2)}, ${navY.toFixed(2)}) was cancelled or timed out.`,
          suggestion:
            'Retry once; if it fails again, check for obstacles or try a nearby position.',
        });
      }
      return encodeResult({
        ok: false,
        code: 'nav_failed',
        detail: errorMsg,
        suggestion: 'Try turn 20° then retry, or move_relative to clear obstacles.',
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
