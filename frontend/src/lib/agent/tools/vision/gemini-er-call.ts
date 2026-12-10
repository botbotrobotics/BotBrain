import type { AgentToolContext } from '../shared/context';
import {
  createInteraction,
  extractOutputText,
  type CreateInteractionOptions,
} from '../../er/client';
import type {
  InteractionInputItem,
  InteractionResponse,
  ThinkingLevel,
} from '../../er/types';

const ER_MODEL = 'gemini-robotics-er-2-preview';

export interface CallERFrame {
  base64: string;
  mimeType: string;
  width?: number;
  height?: number;
}

/** Frame with an optional text label rendered before it ("front camera:"). */
export interface LabeledFrame extends CallERFrame {
  label?: string;
}

export interface CallEROptions {
  /** Override for the model id; defaults to ER 2 preview. */
  model?: string;
  /**
   * Thinking level. Spatial calls (point/box) are best at 'minimal' (low
   * latency); raise to 'low'/'medium' for harder grounding questions.
   */
  thinkingLevel?: ThinkingLevel;
  signal?: AbortSignal;
}

export interface CallERResult {
  /** Concatenated text of all model_output steps. */
  text: string;
  /** Raw upstream JSON for callers that need status / safety info. */
  raw: any;
}

/** Build input items from one frame or a list of labeled frames + prompt.
 * Media is always inline base64 — the gemini-proxy reads bodies as text. */
function buildInputItems(
  frame: CallERFrame | LabeledFrame[],
  prompt: string
): InteractionInputItem[] {
  const items: InteractionInputItem[] = [];
  const frames = Array.isArray(frame) ? frame : [frame];
  for (const f of frames) {
    const label = (f as LabeledFrame).label;
    if (label) items.push({ type: 'text', text: label });
    items.push({ type: 'image', data: f.base64, mime_type: f.mimeType });
  }
  items.push({ type: 'text', text: prompt });
  return items;
}

function interactionOpts(
  context: AgentToolContext,
  signal?: AbortSignal
): CreateInteractionOptions {
  const apiKey = context.geminiApiKey;
  if (!apiKey) {
    throw new Error(
      'No Gemini API key configured. Add one in Settings → AI Agent.'
    );
  }
  return { apiKey, signal, lane: 'oneshot' };
}

/**
 * One-shot call to Gemini Robotics ER 2 via the Interactions API (store:false
 * — no chaining). Sends one image (or several labeled images) plus a text
 * prompt and returns the model text. Used by all the vision and
 * vision-grounded control tools so they share one code path.
 */
export async function callER(
  context: AgentToolContext,
  prompt: string,
  frame: CallERFrame | LabeledFrame[],
  options: CallEROptions = {}
): Promise<CallERResult> {
  const opts = interactionOpts(context, options.signal);
  const data = await createInteraction(
    {
      model: options.model || ER_MODEL,
      store: false,
      input: buildInputItems(frame, prompt),
      generation_config: { thinking_level: options.thinkingLevel ?? 'minimal' },
    },
    opts
  );
  return { text: extractOutputText(data), raw: data };
}

export interface AgenticERResult {
  /** Final answer text (all model_output text joined). */
  text: string;
  /** Code-execution steps the model ran (zoom/crop/rotate etc.). */
  steps: Array<{ code?: string; result?: string }>;
  /** Images the model returned (crops, annotated views). */
  images: Array<{ mimeType: string; base64: string }>;
  raw: any;
}

function contentText(step: { content?: Array<{ text?: string }> }): string {
  return (step.content ?? [])
    .map((c) => (typeof c.text === 'string' ? c.text : ''))
    .filter(Boolean)
    .join('');
}

/** Defensive step parsing — code-exec step field names vary. */
function parseAgenticSteps(data: InteractionResponse): {
  textChunks: string[];
  steps: Array<{ code?: string; result?: string }>;
  images: Array<{ mimeType: string; base64: string }>;
} {
  const textChunks: string[] = [];
  const steps: Array<{ code?: string; result?: string }> = [];
  const images: Array<{ mimeType: string; base64: string }> = [];
  for (const s of data.steps ?? []) {
    if (s.type === 'model_output') {
      for (const c of s.content ?? []) {
        if (typeof c.text === 'string' && c.text) textChunks.push(c.text);
        if (typeof c.data === 'string' && c.data) {
          images.push({
            mimeType: (c.mime_type as string) || 'image/png',
            base64: c.data,
          });
        }
      }
    } else if (s.type === 'code_execution_call') {
      const code =
        typeof s.code === 'string'
          ? s.code
          : typeof s.arguments === 'string'
            ? s.arguments
            : contentText(s);
      steps.push({ code });
    } else if (s.type === 'code_execution_result') {
      const output = typeof s.output === 'string' ? s.output : contentText(s);
      if (steps.length > 0 && steps[steps.length - 1].result === undefined) {
        steps[steps.length - 1].result = output;
      } else {
        steps.push({ result: output });
      }
    }
  }
  return { textChunks, steps, images };
}

/**
 * Agentic-vision call: enables Gemini's code-execution tool so the model can
 * zoom, crop, rotate, and enhance the image internally before answering —
 * the ER headline capability for gauge/meter/label reading.
 *
 * NOTE: code execution cannot be combined with function tools in one request,
 * which is why this is a sub-call inside tool handlers (like callER) rather
 * than part of the agent loop itself. Expect 20–60s.
 */
export async function callERAgentic(
  context: AgentToolContext,
  prompt: string,
  frame: CallERFrame | LabeledFrame[],
  options: CallEROptions = {}
): Promise<AgenticERResult> {
  const opts = interactionOpts(context, options.signal);
  const data = await createInteraction(
    {
      model: options.model || ER_MODEL,
      store: false,
      input: buildInputItems(frame, prompt),
      tools: [{ type: 'code_execution' }],
      generation_config: { thinking_level: options.thinkingLevel ?? 'medium' },
    },
    opts
  );
  const { textChunks, steps, images } = parseAgenticSteps(data);
  return {
    text: textChunks.join('\n').trim(),
    steps,
    images,
    raw: data,
  };
}

/**
 * Strip a markdown ```json code fence (or any code fence) and return the inner
 * payload. ER models sometimes wrap structured outputs in a fence even when
 * asked for raw JSON.
 */
export function stripCodeFence(text: string): string {
  const fence = text.match(/^\s*```(?:json|JSON)?\s*([\s\S]*?)\s*```\s*$/);
  return fence ? fence[1] : text;
}

/**
 * Best-effort JSON.parse with code-fence stripping. Returns null on failure.
 */
export function parseJsonish<T = unknown>(text: string): T | null {
  const cleaned = stripCodeFence(text).trim();
  if (!cleaned) return null;
  try {
    return JSON.parse(cleaned) as T;
  } catch {
    // Try to recover the first JSON array/object substring.
    const match = cleaned.match(/(\[[\s\S]*\]|\{[\s\S]*\})/);
    if (!match) return null;
    try {
      return JSON.parse(match[1]) as T;
    } catch {
      return null;
    }
  }
}
