import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { callER, parseJsonish } from './gemini-er-call';

const schema = z.object({
  description: z
    .string()
    .describe('Object class or description to box (e.g. "person", "chair", "red ball").'),
  max_boxes: z.number().int().min(1).max(20).optional().describe('Default 10.'),
  camera: z
    .enum(['front', 'back'])
    .optional()
    .describe('Which camera frame to detect in. Default front.'),
});

interface ERBox {
  box_2d: [number, number, number, number]; // [ymin, xmin, ymax, xmax]
  label?: string;
}

function n(coord: number): number {
  if (coord > 1) return Math.max(0, Math.min(1, coord / 1000));
  return Math.max(0, Math.min(1, coord));
}

export const boxObjects: AgentToolDefinition<typeof schema> = {
  name: 'box_objects',
  category: 'vision',
  description:
    'Gemini ER 1.6 2D object detection. Returns normalized [ymin,xmin,ymax,xmax] bounding boxes for the requested objects in the live camera frame (front or back). Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { description, max_boxes, camera }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'box_objects uses Gemini ER 1.6. Configure a Google AI Studio key in Settings.',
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
    const limit = max_boxes ?? 10;
    const prompt = `Detect up to ${limit} instances of: "${description}" in this image.
Respond ONLY with a JSON array in this exact shape:
[{"box_2d": [ymin, xmin, ymax, xmax], "label": "<short label>"}]
Coordinates normalized 0-1000, y=0 top, x=0 left. The values in box_2d must only be integers. No prose, no code fence.`;
    try {
      const { text } = await callER(context, prompt, frame, {
        signal: context.abortRef.current?.signal,
        thinkingLevel: 'minimal',
      });
      const parsed = parseJsonish<ERBox[]>(text);
      if (!Array.isArray(parsed) || parsed.length === 0) {
        return encodeResult({
          ok: false,
          code: 'no_match',
          detail: `No "${description}" found in current frame.`,
        });
      }
      const boxes = parsed
        .filter((b) => Array.isArray(b.box_2d) && b.box_2d.length === 4)
        .slice(0, limit)
        .map((b) => {
          const [ymin, xmin, ymax, xmax] = b.box_2d.map(n) as [number, number, number, number];
          return {
            label: b.label || description,
            ymin,
            xmin,
            ymax,
            xmax,
            cx: (xmin + xmax) / 2,
            cy: (ymin + ymax) / 2,
            area: Math.max(0, ymax - ymin) * Math.max(0, xmax - xmin),
          };
        });
      return encodeResult({
        ok: true,
        message: `Found ${boxes.length} box(es) for "${description}".`,
        post_state: { boxes, frame: { width: frame.width, height: frame.height } },
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'box_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
