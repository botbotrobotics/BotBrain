import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import {
  groundPointFromER,
  describeMethod,
} from '../../perception/ground-point';

const schema = z.object({
  description: z
    .string()
    .describe('The object to locate (e.g. "the fire extinguisher", "the red chair").'),
  camera: z
    .enum(['front', 'back'])
    .optional()
    .describe('Which camera to use. Default front.'),
});

export const locateObject: AgentToolDefinition<typeof schema> = {
  name: 'locate_object',
  category: 'vision',
  description:
    'Measure the precise 3D map position and distance of a visible object using the depth camera. Returns map coordinates (x, y, z), straight-line distance in meters, and bearing. Use before go_to_visual when you need to reason about distances, to disambiguate between multiple similar objects, or to save an exact location to memory. If the result reports method "y_heuristic" the depth camera had no reading — treat the distance as a rough guess (±50%) and prefer moving closer before acting on it. If the object is not found, turn 45° and retry, or use search_for_object.',
  schema,
  readOnly: true,
  handler: async (context, { description, camera }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'locate_object needs a Gemini API key.',
        suggestion: 'Configure a Google AI Studio key in Settings.',
      });
    }
    let grounded;
    try {
      grounded = await groundPointFromER(context, description, {
        side: camera ?? 'front',
      });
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
        detail: `Could not see "${description}" in the ${camera ?? 'front'} camera.`,
        suggestion:
          'Turn 45° and retry, try the other camera, or use search_for_object for a systematic sweep.',
      });
    }
    const bearingDeg = (grounded.bearingRad * 180) / Math.PI;
    const mapStr = grounded.map
      ? `map position (${grounded.map.x.toFixed(2)}, ${grounded.map.y.toFixed(2)}, z=${grounded.map.z.toFixed(2)})`
      : 'map position unknown (robot not localized)';
    return encodeResult({
      ok: true,
      message: `"${grounded.label}" (${grounded.cameraSide} camera): ${grounded.distanceM.toFixed(2)}m away, bearing ${bearingDeg.toFixed(0)}°, ${mapStr}. Distance is ${describeMethod(grounded.method)}.`,
      post_state: {
        label: grounded.label,
        map: grounded.map,
        distanceM: grounded.distanceM,
        bearingRad: grounded.bearingRad,
        groundingMethod: grounded.method,
        camera: grounded.cameraSide,
        points: [
          {
            xNorm: grounded.xNorm,
            yNorm: grounded.yNorm,
            label: grounded.label,
          },
        ],
      },
    });
  },
};
