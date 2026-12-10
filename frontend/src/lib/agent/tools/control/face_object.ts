import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { groundPointFromER } from '../../perception/ground-point';

const schema = z.object({
  description: z.string().describe('Object to face (e.g. "the door", "the red ball").'),
});

export const faceObject: AgentToolDefinition<typeof schema> = {
  name: 'face_object',
  category: 'control',
  description:
    'Rotate in place to face an object visible in the front camera, using Gemini ER 1.6 to locate it. No translation. Use for "look at X" / "face the X".',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { description }) => {
    if (!context.isOnline) {
      return encodeResult({ ok: false, code: 'offline', detail: 'Robot is not connected.' });
    }
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'face_object needs a Gemini API key.',
      });
    }
    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot is not localized on the map.',
      });
    }

    let point;
    try {
      point = await groundPointFromER(context, description);
    } catch (err: any) {
      return encodeResult({ ok: false, code: 'point_failed', detail: err?.message || 'unknown' });
    }
    if (!point) {
      return encodeResult({
        ok: false,
        code: 'no_match',
        detail: `Cannot see "${description}" in the front camera.`,
        suggestion: 'Try a 90° turn first to scan, then call face_object again.',
      });
    }

    const bearing = point.bearingRad;
    // Prefer facing the measured map position — exact even if the robot
    // drifted since the frame was captured.
    const targetTheta =
      point.map && point.method === 'depth'
        ? Math.atan2(point.map.y - pose.y, point.map.x - pose.x)
        : pose.theta + bearing;

    const onAbort = () => context.cancelNavigation();
    const signal = context.abortRef.current?.signal;
    signal?.addEventListener('abort', onAbort, { once: true });
    try {
      const result = await context.navigateToPoint(pose.x, pose.y, targetTheta);
      if (result.success) {
        return encodeResult({
          ok: true,
          message: `Now facing "${point.label}" (rotated ${((bearing * 180) / Math.PI).toFixed(0)}°, ${point.distanceM.toFixed(1)}m away).`,
          post_state: {
            label: point.label,
            bearingRad: bearing,
            distanceM: point.distanceM,
            groundingMethod: point.method,
            map: point.map,
          },
        });
      }
      return encodeResult({
        ok: false,
        code: 'turn_failed',
        detail: result.error?.message || 'rotation did not complete',
      });
    } catch (err: any) {
      return encodeResult({ ok: false, code: 'turn_failed', detail: err?.message || 'unknown' });
    } finally {
      signal?.removeEventListener('abort', onAbort);
    }
  },
};
