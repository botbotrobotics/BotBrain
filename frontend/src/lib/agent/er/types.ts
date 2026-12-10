/**
 * Wire types for the native Gemini Robotics-ER agent loop.
 *
 * These mirror the generativelanguage.googleapis.com v1beta Interactions API
 * (ER 2). The server owns conversation history: each call chains on
 * `previous_interaction_id` and sends only NEW input items, so there is no
 * client-side contents array and no thought-signature round-tripping.
 */

export type ThinkingLevel = 'minimal' | 'low' | 'medium' | 'high';

export type InteractionInputItem =
  | { type: 'text'; text: string }
  | { type: 'image'; data: string; mime_type: string }
  | { type: 'audio'; data: string; mime_type: string }
  | {
      type: 'function_result';
      name: string;
      call_id: string;
      result: Array<{ type: 'text'; text: string }>;
    };

export type InteractionTool =
  | {
      type: 'function';
      name: string;
      description?: string;
      parameters?: Record<string, unknown>;
    }
  | { type: 'code_execution' };

export interface InteractionRequest {
  model: string;
  /** true → response carries an `id` usable as previous_interaction_id. */
  store: boolean;
  input: InteractionInputItem[];
  previous_interaction_id?: string;
  system_instruction?: string;
  tools?: InteractionTool[];
  generation_config?: { thinking_level?: ThinkingLevel };
}

/**
 * One step of the interaction output. Field names vary by step type
 * (model_output carries `content`, function_call carries id/name/arguments,
 * code_execution_call/-result carry code/output) — keep it permissive.
 */
export interface InteractionStep {
  type: string;
  content?: Array<{
    type?: string;
    text?: string;
    data?: string;
    mime_type?: string;
    [key: string]: unknown;
  }>;
  id?: string;
  name?: string;
  /** Defend both shapes: some serializations emit arguments as a JSON string. */
  arguments?: Record<string, unknown> | string;
  [key: string]: unknown;
}

export interface InteractionResponse {
  /** Present ONLY when the request had store:true. */
  id?: string;
  status?: 'completed' | 'requires_action' | string;
  steps?: InteractionStep[];
  usage?: {
    total_input_tokens?: number;
    total_output_tokens?: number;
    [key: string]: unknown;
  };
  [key: string]: unknown;
}

/** One entry of the lightweight client-side record used for chain restarts. */
export interface ErTranscriptEntry {
  kind: 'user' | 'assistant' | 'tool';
  text: string;
}

/**
 * Per-conversation chain state (replaces the old client-side history array).
 *
 * Invariant: `pendingCalls` holds model-emitted function calls that have not
 * yet been answered with function_results on a SUCCESSFUL send. An aborted
 * turn leaves them populated; the next turn must answer them first.
 */
export interface ErChainState {
  interactionId: string | null;
  pendingCalls: Array<{ id: string; name: string }>;
  /** Cumulative Σ(new input + output tokens) — proactive-restart heuristic. */
  estimatedTokens: number;
  /** Only used to seed a summary when the chain restarts; never sent as-is. */
  transcript: ErTranscriptEntry[];
}

export function createErChainState(): ErChainState {
  return {
    interactionId: null,
    pendingCalls: [],
    estimatedTokens: 0,
    transcript: [],
  };
}

/** A camera frame ready to inline into a Gemini request. */
export interface ErFrame {
  base64: string;
  mimeType: string;
  width: number;
  height: number;
}

/** Overlay point in normalized image coordinates (0–1). */
export interface ErOverlayPoint {
  xNorm: number;
  yNorm: number;
  label: string;
}

/** Mission progress events emitted by mission tools / the loop for the UI. */
export type ErMissionEvent =
  | { type: 'plan'; subtasks: string[] }
  | {
      type: 'subtask_status';
      index: number;
      status: 'pending' | 'running' | 'passed' | 'failed' | 'skipped';
      note?: string;
    }
  | { type: 'frame'; thumbDataUrl: string; points?: ErOverlayPoint[] };

/** Events the loop emits so the chat hook can drive UI state. */
export type ErUiEvent =
  | { type: 'assistant_text'; msgId: string; text: string }
  /** `detail` is a human-readable args summary shown next to the tool name. */
  | { type: 'tool_start'; msgId: string; name: string; detail?: string }
  | { type: 'tool_end'; msgId: string; name: string; ok: boolean }
  /** Transient status line (e.g. rate-limit countdown); null clears it. */
  | { type: 'status'; text: string | null }
  | { type: 'mission'; event: ErMissionEvent };
