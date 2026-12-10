import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { callER, parseJsonish } from './gemini-er-call';

const schema = z.object({
  description: z
    .string()
    .describe('Object or feature to point to (e.g. "the red chair", "the door handle").'),
  max_points: z
    .number()
    .int()
    .min(1)
    .max(10)
    .optional()
    .describe('Max number of matching points to return. Default 5.'),
  camera: z
    .enum(['front', 'back'])
    .optional()
    .describe('Which camera frame to point in. Default front.'),
});

interface ERPoint {
  point: [number, number]; // [y, x] normalized 0-1000 per the model card, or 0-1
  label?: string;
}

function normalize(coord: number): number {
  // ER 1.6 returns 0-1000 normalized. Accept 0-1 too.
  if (coord > 1) return Math.max(0, Math.min(1, coord / 1000));
  return Math.max(0, Math.min(1, coord));
}

export const pointAt: AgentToolDefinition<typeof schema> = {
  name: 'point_at',
  category: 'vision',
  description:
    'Gemini ER 1.6 spatial pointing. Returns normalized [y,x] coordinates and pixel coordinates for objects matching `description` in the live camera frame (front or back). Read-only. For a real 3D position and distance, use locate_object instead.',
  schema,
  readOnly: true,
  handler: async (context, { description, max_points, camera }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'point_at uses Gemini ER 1.6. Configure a Google AI Studio key in Settings.',
      });
    }
    const frame =
      camera === 'back'
        ? (context.getBackCameraFrame?.() ?? null)
        : context.getFrontCameraFrame();
    if (!frame) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: `No ${camera === 'back' ? 'back' : 'front'}-camera frame available yet.`,
      });
    }
    const limit = max_points ?? 5;
    const prompt = `Point to up to ${limit} instances of: "${description}".
Respond ONLY with a JSON array of objects in this exact shape:
[{"point": [y, x], "label": "<short label>"}]
Coordinates must be normalized 0-1000 with y=0 at the top. No prose, no code fence.`;

    try {
      const { text } = await callER(context, prompt, frame, {
        signal: context.abortRef.current?.signal,
        thinkingLevel: 'minimal',
      });
      const parsed = parseJsonish<ERPoint[]>(text);
      if (!Array.isArray(parsed) || parsed.length === 0) {
        return encodeResult({
          ok: false,
          code: 'no_match',
          detail: `Gemini ER did not find "${description}" in the current frame.`,
          suggestion: 'Try a broader description, or move the robot to get a better view.',
        });
      }
      const points = parsed
        .filter((p) => Array.isArray(p.point) && p.point.length === 2)
        .slice(0, limit)
        .map((p) => {
          const yNorm = normalize(p.point[0]);
          const xNorm = normalize(p.point[1]);
          return {
            label: p.label || description,
            yNorm,
            xNorm,
            xPx: frame.width ? Math.round(xNorm * frame.width) : null,
            yPx: frame.height ? Math.round(yNorm * frame.height) : null,
          };
        });
      return encodeResult({
        ok: true,
        message: `Found ${points.length} match(es): ${points
          .map((p) => `${p.label} @ (y=${p.yNorm.toFixed(2)}, x=${p.xNorm.toFixed(2)})`)
          .join('; ')}`,
        post_state: {
          points,
          camera: camera ?? 'front',
          frame: { width: frame.width, height: frame.height },
        },
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'point_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
