import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { callERAgentic } from './gemini-er-call';

const schema = z.object({
  target: z
    .string()
    .describe(
      'The instrument or detail to read (e.g. "the pressure gauge", "the label on the box", "the number on the meter", "the screen of the thermostat").'
    ),
  question: z
    .string()
    .optional()
    .describe('Specific question about it (e.g. "what value is the needle pointing at?"). Omit to just read it.'),
  camera: z
    .enum(['front', 'back'])
    .optional()
    .describe('Which camera to use. Default front.'),
});

export const readInstrument: AgentToolDefinition<typeof schema> = {
  name: 'read_instrument',
  category: 'vision',
  description:
    'Read small details the normal see tool cannot: gauges, meter values, labels, serial numbers, screens, signs, small text. Uses Gemini agentic vision (code execution) to zoom, crop, rotate, and enhance the image internally — slower (~20-60s) but far more accurate on fine detail. Get within 1-2m and roughly facing the instrument first (go_to_visual then face_object); if the result says the target is too small or blurry, move 0.5m closer and retry once.',
  schema,
  readOnly: true,
  handler: async (context, { target, question, camera }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'read_instrument uses Gemini ER 1.6. Configure a Google AI Studio key.',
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
        detail: `No ${camera === 'back' ? 'back' : 'front'}-camera frame available.`,
      });
    }

    const prompt = `You are reading an instrument/detail for a robot inspection: "${target}".
${question ? `Question: ${question}` : 'Read its value/text precisely.'}
Use code execution to zoom into, crop, rotate, and enhance the relevant region of the image as needed to read it accurately.
Then report:
1. The reading/value/text (with units if applicable).
2. Your confidence (high/medium/low).
3. If you could not read it, say exactly why (too small, blurry, glare, occluded, not visible) so the robot can reposition.`;

    try {
      const result = await callERAgentic(context, prompt, frame, {
        signal: context.abortRef.current?.signal,
        thinkingLevel: 'medium',
      });
      if (!result.text) {
        return encodeResult({
          ok: false,
          code: 'read_failed',
          detail: 'Gemini returned no reading.',
          suggestion: 'Move 0.5m closer, face the instrument squarely, and retry once.',
        });
      }
      // Show the model's zoomed/annotated crop in the mission card. Never put
      // image base64 in the tool result — it would flood the model's context.
      const lastImage = result.images[result.images.length - 1];
      if (lastImage) {
        context.onMissionEvent?.({
          type: 'frame',
          thumbDataUrl: `data:${lastImage.mimeType};base64,${lastImage.base64}`,
        });
      }
      return encodeResult({
        ok: true,
        message: result.text,
        post_state: {
          zoom_steps: result.steps.length,
          annotated_image_shown: Boolean(lastImage),
        },
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'read_failed',
        detail: err?.message || 'agentic vision call failed',
        suggestion: 'Retry once; if it fails again, use see with a specific question instead.',
      });
    }
  },
};
