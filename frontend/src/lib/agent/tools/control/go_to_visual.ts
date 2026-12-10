import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { groundPointFromER, describeMethod } from '../../perception/ground-point';
import { checkGoalReachable } from '../../perception/path-check';

const schema = z.object({
  description: z
    .string()
    .describe(
      'What to drive toward (e.g. "the chair", "the person in the red shirt", "the open doorway").'
    ),
  stop_distance_m: z
    .number()
    .min(0.2)
    .max(5)
    .optional()
    .describe('How far in front of the target to stop. Default 1.2m.'),
});

export const goToVisual: AgentToolDefinition<typeof schema> = {
  name: 'go_to_visual',
  category: 'control',
  description:
    'Drive the robot toward something it can see in the front camera. Points at the target with Gemini ER, measures its 3D position with the depth camera when available (falls back to estimates), verifies the goal is reachable, and drives there via Nav2. Use instead of go_to_place when there is no saved place, and instead of move_relative when there is a visible target. If the result reports a rough-guess distance, drive once, look again, and call it a second time from closer.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { description, stop_distance_m }) => {
    if (!context.isOnline) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'Robot is not connected.',
      });
    }
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'go_to_visual needs a Gemini API key for spatial grounding.',
        suggestion:
          'Configure a Google AI Studio key in Settings, or use go_to_place / move_relative.',
      });
    }
    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot is not localized on the map.',
        suggestion: 'Ask the user to localize the robot before driving.',
      });
    }

    let grounded;
    try {
      grounded = await groundPointFromER(context, description);
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'point_failed',
        detail: err?.message || 'Gemini ER pointing call failed.',
      });
    }
    if (!grounded) {
      return encodeResult({
        ok: false,
        code: 'no_match',
        detail: `Could not see "${description}" in the front camera.`,
        suggestion:
          'Try turn 30° and call go_to_visual again, use a broader description, or use search_for_object.',
      });
    }

    const stopDist = stop_distance_m ?? 1.2;

    // Goal: pull back from the object's position along the robot→object ray.
    let tx: number;
    let ty: number;
    let theta: number;
    if (grounded.map && grounded.method === 'depth') {
      const dx = grounded.map.x - pose.x;
      const dy = grounded.map.y - pose.y;
      const dist = Math.hypot(dx, dy);
      theta = Math.atan2(dy, dx);
      const driveDist = Math.max(0.2, dist - stopDist);
      tx = pose.x + driveDist * Math.cos(theta);
      ty = pose.y + driveDist * Math.sin(theta);
    } else {
      theta = pose.theta + grounded.bearingRad;
      const driveDist = Math.max(0.2, grounded.distanceM - stopDist);
      tx = pose.x + driveDist * Math.cos(theta);
      ty = pose.y + driveDist * Math.sin(theta);
    }

    // Reachability gate: pull the goal out of obstacles/inflation if needed.
    let goalNote: string | undefined;
    if (context.ros && context.perceptionTopics?.isPathValidService) {
      const check = await checkGoalReachable(
        context.ros,
        context.perceptionTopics.isPathValidService,
        pose,
        { x: tx, y: ty, theta }
      );
      if (!check.ok) {
        return encodeResult({
          ok: false,
          code: 'goal_unreachable',
          detail: `The spot in front of "${grounded.label}" is inside an obstacle on the costmap.`,
          suggestion:
            'Increase stop_distance_m, approach from a different side (turn first), or pick a different target.',
        });
      }
      tx = check.goal.x;
      ty = check.goal.y;
      goalNote = check.note;
    }

    const onAbort = () => context.cancelNavigation();
    const signal = context.abortRef.current?.signal;
    signal?.addEventListener('abort', onAbort, { once: true });
    try {
      const result = await context.navigateToPoint(tx, ty, theta);
      if (result.success) {
        const newPose = context.getCurrentPose();
        return encodeResult({
          ok: true,
          message: `Drove toward "${grounded.label}" — target at ${grounded.distanceM.toFixed(2)}m (${describeMethod(grounded.method)}), stopped ~${stopDist.toFixed(1)}m short.${goalNote ? ` Note: ${goalNote}.` : ''}`,
          post_state: {
            target: { x: tx, y: ty, theta },
            objectMapPosition: grounded.map,
            label: grounded.label,
            sourcePoint: [grounded.yNorm, grounded.xNorm],
            distanceM: grounded.distanceM,
            groundingMethod: grounded.method,
            pose: newPose,
          },
        });
      }
      return encodeResult({
        ok: false,
        code: 'nav_failed',
        detail: result.error?.message || 'navigation did not reach the target',
        suggestion: 'Try face_object first, then go_to_visual again with a closer view.',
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
