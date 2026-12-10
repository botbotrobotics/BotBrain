/**
 * Native agentic loop for Gemini Robotics-ER 2.
 *
 * Replaces the LangChain path for the gemini provider with direct Interactions
 * API calls, following Google's own robotics agent blueprint: native function
 * calling, a fresh camera frame after every batch of tool calls
 * (re-perception), and per-purpose thinking levels.
 *
 * History is SERVER-SIDE: each call sends only new input items and chains on
 * `previous_interaction_id` (store:true). When the chain breaks — context
 * overflow, expired interaction id, call/result mismatch — the loop restarts
 * it seeded with a condensed transcript summary.
 */

import type { AgentToolDefinition } from '../tools/types';
import type { AgentToolContext } from '../tools/shared/context';
import { executeRealtimeTool } from '../tools/realtime-tools';
import { parseToolResult, encodeResult } from '../tools/shared/result';
import { summarizeToolCall } from '../tools/shared/summary';
import { createTurnGuards } from '../loop/robustness';
import {
  createInteraction,
  extractOutputText,
  extractInteractionCalls,
  GeminiApiError,
} from './client';
import { buildErTools } from './declarations';
import { recordTranscript, buildChainRestartSummary } from './transcript';
import { frameToThumbDataUrl } from './frame';
import type {
  ErChainState,
  ErFrame,
  ErUiEvent,
  ErOverlayPoint,
  InteractionInputItem,
  InteractionResponse,
  ThinkingLevel,
} from './types';

export interface ErLoopConfig {
  maxIterations: number;
  softLandingAt: number;
  planningThinkingLevel: ThinkingLevel;
  /** Cumulative-token ceiling before the chain is proactively restarted
   * (hard API input limit is 131,072). */
  softTokenLimit: number;
}

// Mission-scale caps: the repetitive parts of long missions run inside local
// tools (patrol_coverage, explore, wait), so iterations are only spent on
// actual decisions — 300 decisions covers hours of mission time.
const DEFAULT_CONFIG: ErLoopConfig = {
  maxIterations: 300,
  softLandingAt: 280,
  planningThinkingLevel: 'high',
  softTokenLimit: 100_000,
};

/** Rough per-image token cost after downscaling to ~800px. */
const IMAGE_TOKEN_ESTIMATE = 300;

/**
 * Long-running/resumable tools are exempt from the exact-repeat guard: the
 * legitimate pattern is patrol → paused by event → react → SAME call again
 * to resume.
 */
const RESUMABLE_TOOLS = new Set([
  'patrol_coverage',
  'explore',
  'wait',
  'run_waypoint_route',
  'follow_visual',
  'run_subtask',
  'verify_success',
]);

export interface ErAgentEnv {
  apiKey: string;
  model: string;
  systemInstruction: string;
  /** Interaction-chain state, owned by the chat hook, mutated in place. */
  chain: ErChainState;
  toolDefs: AgentToolDefinition[];
  toolContext: AgentToolContext;
  readOnlyToolNames: Set<string>;
  /** Fresh, already-downscaled front-camera frame (null when unavailable). */
  getFrame: () => Promise<ErFrame | null>;
  buildStateBlock: () => string;
  /** Drain user messages injected mid-mission. */
  drainInjections: () => string[];
  /** Non-destructive check for pending injections (defer queued writes). */
  hasPendingInjections?: () => boolean;
  signal: AbortSignal;
  onEvent: (e: ErUiEvent) => void;
  /** Persist a structured error hint for the next [state] block. */
  setLastError: (msg: string) => void;
  config?: Partial<ErLoopConfig>;
}

/** Resolve with an aborted-result string as soon as the signal fires. */
function raceAbort(work: Promise<string>, signal: AbortSignal): Promise<string> {
  if (signal.aborted) {
    return Promise.resolve(
      encodeResult({ ok: false, code: 'aborted', detail: 'Turn was stopped by the user.' })
    );
  }
  return new Promise<string>((resolve) => {
    const onAbort = () =>
      resolve(
        encodeResult({ ok: false, code: 'aborted', detail: 'Turn was stopped by the user.' })
      );
    signal.addEventListener('abort', onAbort, { once: true });
    work
      .then(resolve)
      .catch((err) =>
        resolve(
          encodeResult({
            ok: false,
            code: 'tool_error',
            detail: err?.message || 'Tool execution failed.',
          })
        )
      )
      .finally(() => signal.removeEventListener('abort', onAbort));
  });
}

let msgCounter = 0;
function nextMsgId(prefix: string): string {
  msgCounter++;
  return `${Date.now()}-er-${prefix}-${msgCounter}`;
}

/** Crude fallback estimate when the response carries no usage block. */
function estimateInputItemTokens(items: InteractionInputItem[]): number {
  let chars = 0;
  let images = 0;
  for (const item of items) {
    if (item.type === 'image' || item.type === 'audio') images++;
    else chars += JSON.stringify(item).length;
  }
  return Math.ceil(chars / 4) + images * IMAGE_TOKEN_ESTIMATE;
}

/** Surface point_at / box_objects results as a frame-overlay mission event. */
async function emitOverlayIfPresent(
  env: ErAgentEnv,
  toolName: string,
  result: string,
  frame: ErFrame | null
): Promise<void> {
  if (!frame) return;
  const parsed = parseToolResult(result);
  if (!parsed || parsed.ok !== true || !parsed.post_state) return;
  const rawPoints = (parsed.post_state.points ||
    parsed.post_state.boxes) as Array<Record<string, unknown>> | undefined;
  if (!Array.isArray(rawPoints) || rawPoints.length === 0) return;
  const points: ErOverlayPoint[] = rawPoints
    .map((p) => ({
      xNorm: typeof p.xNorm === 'number' ? p.xNorm : (p.cx as number),
      yNorm: typeof p.yNorm === 'number' ? p.yNorm : (p.cy as number),
      label: String(p.label ?? toolName),
    }))
    .filter((p) => Number.isFinite(p.xNorm) && Number.isFinite(p.yNorm));
  if (points.length === 0) return;
  const thumbDataUrl = await frameToThumbDataUrl(frame);
  if (!thumbDataUrl) return;
  env.onEvent({
    type: 'mission',
    event: { type: 'frame', thumbDataUrl, points },
  });
}

function abortedResultItem(call: { id: string; name: string }): InteractionInputItem {
  return {
    type: 'function_result',
    name: call.name,
    call_id: call.id,
    result: [
      {
        type: 'text',
        text: encodeResult({
          ok: false,
          code: 'aborted',
          detail: 'Turn was stopped by the user before this call completed.',
        }),
      },
    ],
  };
}

export async function runErAgentTurn(
  userText: string,
  env: ErAgentEnv
): Promise<void> {
  const cfg: ErLoopConfig = { ...DEFAULT_CONFIG, ...env.config };
  const tools = buildErTools(env.toolDefs);
  const guards = createTurnGuards();
  const chain = env.chain;

  const onRetryWait = (ms: number, attempt: number) => {
    env.onEvent({
      type: 'status',
      text:
        ms > 0
          ? `Rate limited — retrying in ${Math.ceil(ms / 1000)}s (attempt ${attempt})`
          : null,
    });
  };

  const send = (
    input: InteractionInputItem[],
    usePrev: boolean
  ): Promise<InteractionResponse> =>
    createInteraction(
      {
        model: env.model,
        store: true,
        input,
        previous_interaction_id:
          usePrev && chain.interactionId ? chain.interactionId : undefined,
        system_instruction: env.systemInstruction,
        tools,
        generation_config: { thinking_level: cfg.planningThinkingLevel },
      },
      { apiKey: env.apiKey, signal: env.signal, lane: 'loop', onRetryWait }
    );

  /** Errors that mean the chain is unusable and must be reseeded. */
  const isRestartTrigger = (err: unknown): boolean =>
    err instanceof GeminiApiError &&
    (err.status === 404 ||
      (err.status === 400 &&
        /token|context|limit|exceed|function|call_id|interaction/i.test(err.body)));

  /**
   * Reseed a fresh chain: function_results reference call_ids of the dead
   * chain, so fold them into text; carry frames/text items as-is; prepend a
   * condensed transcript summary. Resets chain bookkeeping (transcript kept —
   * it IS the summary source).
   */
  const restartSeed = (input: InteractionInputItem[]): InteractionInputItem[] => {
    const foldedResults = input
      .filter((i) => i.type === 'function_result')
      .map((i) => `${i.name}: ${(i.result[0]?.text ?? '').slice(0, 300)}`);
    const carried = input.filter((i) => i.type !== 'function_result');
    chain.interactionId = null;
    chain.pendingCalls = [];
    chain.estimatedTokens = 0;
    return [
      { type: 'text', text: buildChainRestartSummary(chain.transcript) },
      ...(foldedResults.length > 0
        ? [
            {
              type: 'text',
              text: `Latest tool results (from just before the context restart):\n${foldedResults.join('\n')}`,
            } as const,
          ]
        : []),
      ...carried,
    ];
  };

  const sendWithChainRecovery = async (
    input: InteractionInputItem[]
  ): Promise<InteractionResponse> => {
    // Proactive restart before the API rejects us for context overflow.
    if (chain.interactionId && chain.estimatedTokens > cfg.softTokenLimit) {
      return send(restartSeed(input), false);
    }
    const hadChain = Boolean(chain.interactionId);
    try {
      return await send(input, true);
    } catch (err) {
      if (hadChain && isRestartTrigger(err)) {
        env.onEvent({ type: 'status', text: 'Context limit reached — condensing and continuing…' });
        try {
          return await send(restartSeed(input), false);
        } finally {
          env.onEvent({ type: 'status', text: null });
        }
      }
      throw err;
    }
  };

  // ── Opening input: leftover aborted calls first (same-array mixing is
  // valid), then fresh frame + [state] + the user's message. ──
  let pendingInput: InteractionInputItem[] = [];
  if (chain.interactionId) {
    for (const call of chain.pendingCalls) {
      pendingInput.push(abortedResultItem(call));
    }
  } else {
    // No chain to answer into — the calls died with it.
    chain.pendingCalls = [];
  }
  const openingFrame = await env.getFrame();
  if (openingFrame) {
    pendingInput.push({
      type: 'image',
      data: openingFrame.base64,
      mime_type: openingFrame.mimeType,
    });
  }
  pendingInput.push({
    type: 'text',
    text: `${env.buildStateBlock()}\n\n---\n\n${userText}`,
  });
  recordTranscript(chain, { kind: 'user', text: userText });

  let softLandingInjected = false;

  for (let iteration = 1; iteration <= cfg.maxIterations; iteration++) {
    if (env.signal.aborted) return;

    // Mid-mission user injections ride along as plain text items.
    for (const injected of env.drainInjections()) {
      pendingInput.push({
        type: 'text',
        text: `[user injected mid-mission] ${injected}`,
      });
      recordTranscript(chain, { kind: 'user', text: injected });
    }

    if (!softLandingInjected && iteration === cfg.softLandingAt) {
      softLandingInjected = true;
      pendingInput.push({
        type: 'text',
        text: `[system note] You have used ${cfg.softLandingAt} of ${cfg.maxIterations} iterations this turn. Wrap up now: either finish the task, summarize what you have done and what is left, or call ask_user. Do not start new long workflows.`,
      });
    }

    const inputTokenFallback = estimateInputItemTokens(pendingInput);
    const response = await sendWithChainRecovery(pendingInput);
    if (env.signal.aborted) return;

    // ── Chain bookkeeping. The send succeeded, so any pending calls it
    // answered are settled; never reuse a stale id if none came back. ──
    chain.pendingCalls = [];
    chain.interactionId = typeof response.id === 'string' ? response.id : null;
    chain.estimatedTokens +=
      (response.usage?.total_input_tokens ?? inputTokenFallback) +
      (response.usage?.total_output_tokens ?? 0);
    pendingInput = [];

    const text = extractOutputText(response);
    const functionCalls = extractInteractionCalls(response);

    if (text) {
      env.onEvent({ type: 'assistant_text', msgId: nextMsgId('text'), text });
      recordTranscript(chain, { kind: 'assistant', text });
    }

    if (functionCalls.length === 0) {
      if (!text) {
        env.onEvent({
          type: 'assistant_text',
          msgId: nextMsgId('text'),
          text: '(Empty response from model.)',
        });
      }
      return; // final answer — turn complete
    }

    // Record BEFORE executing: an abort anywhere in the batch must leave the
    // calls pending so the next turn can answer them.
    chain.pendingCalls = functionCalls.map(({ id, name }) => ({ id, name }));

    // Execute the batch: reads in parallel, writes serially in emission order.
    const keyed = functionCalls.map((call) => ({
      call,
      key: call.id,
      msgId: nextMsgId(`tool-${call.name}`),
      detail: summarizeToolCall(call.name, call.args) ?? undefined,
    }));
    const resultsByKey = new Map<string, string>();

    const execOne = async (
      entry: (typeof keyed)[number]
    ): Promise<void> => {
      const { call, key, msgId, detail } = entry;
      env.onEvent({ type: 'tool_start', msgId, name: call.name, detail });
      let result: string;
      if (env.signal.aborted) {
        result = encodeResult({
          ok: false,
          code: 'aborted',
          detail: 'Turn was stopped by the user.',
        });
      } else if (call.malformed) {
        // Truncated/garbled arguments — never execute; nudge a re-issue.
        result = encodeResult({
          ok: false,
          code: 'bad_arguments',
          detail: 'Your function call arguments were malformed or truncated.',
          suggestion: 'Re-issue the call with complete, valid arguments.',
        });
      } else {
        const argsJson = JSON.stringify(call.args ?? {});
        const blocked =
          (RESUMABLE_TOOLS.has(call.name)
            ? null
            : guards.checkRepeat(call.name, argsJson)) ??
          guards.checkCircuit(call.name);
        if (blocked) {
          result = encodeResult(blocked);
          env.setLastError(`${blocked.code} on ${call.name}`);
        } else {
          // Race against abort: a hard stop must end the turn immediately even
          // if the tool (e.g. a cancelled waypoint route) takes minutes to
          // settle its own timeouts. The orphaned promise is harmless — nav
          // was already cancelled by the abort path.
          result = await raceAbort(
            executeRealtimeTool(env.toolDefs, env.toolContext, call.name, argsJson),
            env.signal
          );
          const parsed = parseToolResult(result);
          const ok = parsed ? parsed.ok : !result.startsWith('Error');
          guards.record(call.name, argsJson, ok);
          if (parsed && parsed.ok === false) {
            env.setLastError(
              parsed.suggestion
                ? `${parsed.code}: ${parsed.detail} — suggestion: ${parsed.suggestion}`
                : `${parsed.code}: ${parsed.detail}`
            );
          }
        }
      }
      resultsByKey.set(key, result);
      recordTranscript(chain, {
        kind: 'tool',
        text: `${call.name}(${JSON.stringify(call.args ?? {}).slice(0, 120)}) → ${result.slice(0, 160)}`,
      });
      const parsedFinal = parseToolResult(result);
      const ok = parsedFinal ? parsedFinal.ok : !result.startsWith('Error');
      env.onEvent({ type: 'tool_end', msgId, name: call.name, ok });
    };

    const reads = keyed.filter((e) => env.readOnlyToolNames.has(e.call.name));
    const writes = keyed.filter((e) => !env.readOnlyToolNames.has(e.call.name));
    await Promise.all(reads.map(execOne));
    let deferRemainingWrites = false;
    for (const entry of writes) {
      if (env.signal.aborted) {
        resultsByKey.set(
          entry.key,
          encodeResult({
            ok: false,
            code: 'aborted',
            detail: 'Turn was stopped by the user.',
          })
        );
        env.onEvent({
          type: 'tool_end',
          msgId: entry.msgId,
          name: entry.call.name,
          ok: false,
        });
        continue;
      }
      // A user message arrived mid-batch: defer not-yet-started writes so the
      // model reads the message before continuing the physical sequence.
      if (deferRemainingWrites || env.hasPendingInjections?.()) {
        deferRemainingWrites = true;
        resultsByKey.set(
          entry.key,
          encodeResult({
            ok: false,
            code: 'deferred_user_message',
            detail:
              'Not executed: the user sent a new message before this call started.',
            suggestion:
              'Read the injected user message first, then re-issue this call if it is still appropriate.',
          })
        );
        env.onEvent({
          type: 'tool_start',
          msgId: entry.msgId,
          name: entry.call.name,
          detail: entry.detail,
        });
        env.onEvent({
          type: 'tool_end',
          msgId: entry.msgId,
          name: entry.call.name,
          ok: false,
        });
        continue;
      }
      await execOne(entry);
    }

    if (env.signal.aborted) return; // pendingCalls stay recorded for next turn

    // Re-perception: answer the calls + fresh frame + [state] in ONE mixed
    // input (valid on the Interactions API).
    pendingInput = keyed.map(
      (e): InteractionInputItem => ({
        type: 'function_result',
        name: e.call.name,
        call_id: e.call.id,
        result: [{ type: 'text', text: resultsByKey.get(e.key) ?? '' }],
      })
    );
    const freshFrame = await env.getFrame();
    if (freshFrame) {
      pendingInput.push({
        type: 'image',
        data: freshFrame.base64,
        mime_type: freshFrame.mimeType,
      });
    }
    pendingInput.push({
      type: 'text',
      text: `${env.buildStateBlock()}\n\nCurrent front-camera view after executing. The newest frame above is the ONLY current view — earlier frames are stale. Verify the result visually and continue.`,
    });

    // Overlay events for spatial tools (best-effort, after results are safe).
    for (const entry of keyed) {
      if (entry.call.name === 'point_at' || entry.call.name === 'box_objects') {
        await emitOverlayIfPresent(
          env,
          entry.call.name,
          resultsByKey.get(entry.key) ?? '',
          freshFrame
        );
      }
    }
  }

  env.onEvent({
    type: 'assistant_text',
    msgId: nextMsgId('text'),
    text: `(Stopped after ${cfg.maxIterations} iterations. The task may be incomplete — ask me to continue if needed.)`,
  });
}
