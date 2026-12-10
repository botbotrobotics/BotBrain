/**
 * Vision success detection — the safari_sdk pattern: a SEPARATE, cheap Gemini
 * call that inspects fresh camera frames and answers whether a subtask
 * visually succeeded, using a guided-thinking rubric instead of a bare
 * yes/no (which hallucinates far more).
 */

import type { AgentToolContext } from '../tools/shared/context';
import { callER, type LabeledFrame } from '../tools/vision/gemini-er-call';
import type { ThinkingLevel } from './types';

export interface SuccessVerdict {
  success: boolean;
  /** 'yes' | 'no' | 'unparseable' */
  answer: string;
  /** The model's rubric walk-through — useful for retry decisions. */
  rationale: string;
}

const RUBRIC = `Answer these questions briefly, one line each:
Q1: What is the current state of the task-relevant objects in the image(s)?
Q2: What are the spatial relationships between them (and the robot's position)?
Q3: If the subtask had succeeded, what exactly would the scene look like?
Q4: Is the current scene consistent with that success state?
Then, on the FINAL line, output exactly "FINAL ANSWER: yes" or "FINAL ANSWER: no".
Be lenient about incidental details: if the subtask specifies a quantity or threshold, answer yes as soon as the minimum requirement is met. If you cannot see enough to judge, answer no.`;

export async function detectSubtaskSuccess(
  context: AgentToolContext,
  subtaskDescription: string,
  frames: LabeledFrame[],
  opts: { thinkingLevel?: ThinkingLevel; signal?: AbortSignal } = {}
): Promise<SuccessVerdict> {
  const prompt = `You are a strict but fair success detector for a ground robot.
Subtask that was just attempted: "${subtaskDescription}"

${RUBRIC}`;

  const { text } = await callER(context, prompt, frames, {
    signal: opts.signal,
    thinkingLevel: opts.thinkingLevel ?? 'low',
  });

  const match = text.match(/FINAL ANSWER:\s*(yes|no)/i);
  if (!match) {
    return { success: false, answer: 'unparseable', rationale: text };
  }
  const answer = match[1].toLowerCase();
  return { success: answer === 'yes', answer, rationale: text };
}

/** Collect the current frames (front + back when available), labeled. */
export function collectVerificationFrames(
  context: AgentToolContext
): LabeledFrame[] {
  const frames: LabeledFrame[] = [];
  const front = context.getFrontCameraFrame();
  if (front) frames.push({ ...front, label: 'Front camera (current):' });
  const back = context.getBackCameraFrame?.();
  if (back) frames.push({ ...back, label: 'Back camera (current):' });
  return frames;
}
