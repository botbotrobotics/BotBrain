import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import {
  detectSubtaskSuccess,
  collectVerificationFrames,
} from '../../er/success';

const schema = z.object({
  criteria: z
    .string()
    .describe(
      'What success looks like, stated concretely and visually (e.g. "the robot is within 1m of the red chair and facing it", "the door ahead is open").'
    ),
});

export const verifySuccess: AgentToolDefinition<typeof schema> = {
  name: 'verify_success',
  category: 'vision',
  description:
    'Visually verify that a subtask succeeded by inspecting the CURRENT camera frames with a dedicated success-detector model call (guided reasoning, not a bare yes/no). Call this after every movement or physical subtask before marking it done — trust what the camera shows over what tool results claim. If verification fails, retry the subtask once with an adjusted approach; if it fails again, decompose it into smaller steps or skip it and report.',
  schema,
  readOnly: true,
  handler: async (context, { criteria }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'verify_success needs a Gemini API key.',
      });
    }
    const frames = collectVerificationFrames(context);
    if (frames.length === 0) {
      return encodeResult({
        ok: false,
        code: 'no_camera',
        detail: 'No camera frames available to verify against.',
        suggestion: 'Make sure the camera is publishing, or verify via robot state instead.',
      });
    }
    let verdict;
    try {
      verdict = await detectSubtaskSuccess(context, criteria, frames, {
        signal: context.abortRef.current?.signal,
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'verify_failed',
        detail: err?.message || 'Success-detector call failed.',
      });
    }
    if (verdict.success) {
      return encodeResult({
        ok: true,
        message: `PASS — verified: ${criteria}`,
        post_state: { rationale: verdict.rationale },
      });
    }
    return encodeResult({
      ok: false,
      code: 'verification_failed',
      detail: `The camera does not show success for: "${criteria}". Detector reasoning:\n${verdict.rationale}`,
      suggestion:
        'Retry the subtask once with an adjusted approach (move closer, different angle). If it fails again, decompose into smaller steps or skip and report to the user.',
    });
  },
};
