import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { callER, type LabeledFrame } from './gemini-er-call';

const schema = z.object({
  question: z
    .string()
    .optional()
    .describe(
      'Optional question about the live camera frame. Omit for a general caption.'
    ),
  camera: z
    .enum(['front', 'back', 'both'])
    .optional()
    .describe(
      'Which camera to look through. "back" checks behind the robot WITHOUT turning; "both" sends both labeled views in one call. Default front.'
    ),
});

export const see: AgentToolDefinition<typeof schema> = {
  name: 'see',
  category: 'vision',
  description:
    'Gemini Robotics ER 1.6 native vision over the live camera frames. No question = caption; with question = VQA. Use camera="back" to check behind the robot without turning, or "both" for a full surround view. Prefer this over `look` when running on Gemini ER. Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { question, camera }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'see uses Gemini ER 1.6. Configure a Google AI Studio key in Settings.',
        suggestion: 'Use the look tool instead, which goes through the on-robot vision service.',
      });
    }
    const which = camera ?? 'front';
    const front = context.getFrontCameraFrame();
    const back = context.getBackCameraFrame?.() ?? null;
    let frame: LabeledFrame | LabeledFrame[] | null = null;
    if (which === 'front') frame = front;
    else if (which === 'back') {
      if (!back) {
        return encodeResult({
          ok: false,
          code: 'no_back_camera',
          detail: 'No back-camera frame available (robot may not have a rear camera).',
          suggestion: 'Use camera="front", or turn the robot around.',
        });
      }
      frame = back;
    } else {
      const frames: LabeledFrame[] = [];
      if (front) frames.push({ ...front, label: 'Front camera:' });
      if (back) frames.push({ ...back, label: 'Back camera (facing the opposite direction):' });
      frame = frames.length > 0 ? frames : null;
    }
    if (!frame || (Array.isArray(frame) && frame.length === 0)) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'No camera frame available yet.',
        suggestion: 'Make sure the robot is connected and the camera topic is publishing.',
      });
    }
    const viewNote =
      which === 'both'
        ? 'You are given two views from a robot: the front camera and the back camera (facing opposite directions). '
        : which === 'back'
          ? 'This is the robot BACK-camera view (behind the robot). '
          : '';
    const prompt = question
      ? `${viewNote}Answer briefly and concretely: ${question}`
      : `${viewNote}Describe what you see in this robot camera frame in 1-2 sentences. Be concrete about objects, layout, distances and direction.`;
    try {
      const { text } = await callER(context, prompt, frame, {
        signal: context.abortRef.current?.signal,
        thinkingLevel: question ? 'low' : 'minimal',
      });
      if (!text) {
        return encodeResult({
          ok: false,
          code: 'see_failed',
          detail: 'Gemini ER returned no text.',
          suggestion: 'Retry once.',
        });
      }
      return encodeResult({ ok: true, message: text });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'see_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
