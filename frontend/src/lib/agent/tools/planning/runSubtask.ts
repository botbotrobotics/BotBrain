import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult, parseToolResult } from '../shared/result';
import { checkMovementSafety } from '../shared/safety';
import { summarizeToolCall, truncateSummary } from '../shared/summary';
import {
  detectSubtaskSuccess,
  collectVerificationFrames,
} from '../../er/success';

const schema = z.object({
  tool: z
    .string()
    .describe('Name of the tool to execute (e.g. "go_to_visual", "go_to_place", "set_posture").'),
  args: z
    .record(z.string(), z.any())
    .describe('Arguments object for that tool.'),
  success_criteria: z
    .string()
    .describe(
      'Concrete, visually checkable success condition (e.g. "the robot is within 1m of the blue door").'
    ),
  timeout_s: z
    .number()
    .min(5)
    .max(600)
    .optional()
    .describe('Max seconds to wait for the tool. Default 120.'),
  max_attempts: z
    .number()
    .int()
    .min(1)
    .max(3)
    .optional()
    .describe('How many attempts (execute + verify) before giving up. Default 2.'),
});

/** Tools that must not be nested inside run_subtask. */
const FORBIDDEN = new Set(['run_subtask', 'run_script', 'ask_user', 'plan_mission']);

/**
 * Long-horizon resumable tools must be called directly: run_subtask's timeout
 * (default 120s, max 600s) would kill a patrol/exploration mid-run, and a
 * single end-frame cannot visually verify an hours-long loop anyway.
 */
const LONG_HORIZON = new Set([
  'patrol_coverage',
  'explore',
  'wait',
  'run_waypoint_route',
  'follow_visual',
]);

export const runSubtask: AgentToolDefinition<typeof schema> = {
  name: 'run_subtask',
  category: 'planning',
  description:
    'Execute one tool and then VISUALLY verify it succeeded with a dedicated success-detector call on fresh camera frames, retrying automatically on failure. Use this for SHORT physical steps of a multi-step mission (go_to_place, posture changes) so every step is confirmed before you move on. Returns the verification reasoning either way. NOT for read-only tools, and NOT for long-horizon loops (patrol_coverage, explore, wait, run_waypoint_route, follow_visual) — call those directly; they verify and report themselves. If it fails after all attempts: decompose the step into smaller ones (e.g. approach first, then act), try an alternative tool, or skip this subtask and continue the mission, reporting the skip.',
  schema,
  handler: async (context, { tool, args, success_criteria, timeout_s, max_attempts }) => {
    // Late import to avoid a circular dependency at module-load time:
    // registry → planning/index → runSubtask → registry.
    const { AGENT_TOOL_REGISTRY } = await import('../registry');

    if (FORBIDDEN.has(tool)) {
      return encodeResult({
        ok: false,
        code: 'invalid_tool',
        detail: `run_subtask cannot wrap "${tool}".`,
        suggestion: 'Call that tool directly.',
      });
    }
    if (LONG_HORIZON.has(tool)) {
      return encodeResult({
        ok: false,
        code: 'invalid_tool',
        detail: `"${tool}" is a long-running, resumable tool — run_subtask's timeout would cut it off mid-run, and a single camera frame cannot verify it.`,
        suggestion: `Call ${tool} directly (it reports its own progress and skips unreachable spots), then mark the mission subtask passed based on its result message.`,
      });
    }
    // Own-property check: `tool` is model-generated, and a bare index would
    // let Object.prototype members ("toString") pass the unknown-tool guard.
    const def = Object.prototype.hasOwnProperty.call(AGENT_TOOL_REGISTRY, tool)
      ? AGENT_TOOL_REGISTRY[tool]
      : undefined;
    if (!def) {
      return encodeResult({
        ok: false,
        code: 'unknown_tool',
        detail: `Tool "${tool}" does not exist.`,
        suggestion: 'Check the tool name against your available tools.',
      });
    }
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'run_subtask needs a Gemini API key for success detection.',
        suggestion: 'Call the tool directly and verify via robot state.',
      });
    }

    const timeoutMs = (timeout_s ?? 120) * 1000;
    const attempts = max_attempts ?? 2;
    const signal = context.abortRef.current?.signal;
    let lastDetail = '';

    // Live progress for the tool-call chip: which inner tool is running,
    // which attempt, and when verification is happening.
    const innerSummary = summarizeToolCall(tool, args);
    const innerLabel = innerSummary
      ? `${tool.replace(/_/g, ' ')} ${innerSummary}`
      : tool.replace(/_/g, ' ');
    // Guarded so an orphaned handler (raceAbort resolves on stop but the
    // promise keeps running) can never patch a later turn's tool chip.
    const progress = (text: string) => {
      if (signal?.aborted) return;
      context.onToolProgress?.(text);
    };

    for (let attempt = 1; attempt <= attempts; attempt++) {
      if (signal?.aborted) {
        return encodeResult({
          ok: false,
          code: 'aborted',
          detail: `Aborted during attempt ${attempt}.`,
        });
      }

      progress(
        attempt > 1
          ? `attempt ${attempt}/${attempts} (retry) — running ${innerLabel}`
          : attempts > 1
            ? `attempt ${attempt}/${attempts} — running ${innerLabel}`
            : `running ${innerLabel}`
      );

      // Execute with validation + battery gate + timeout.
      let execResult: string;
      try {
        const parsed = def.schema.parse(args);
        if (def.requiresBatterySafe) {
          const refusal = checkMovementSafety(context);
          if (refusal) return encodeResult(refusal);
        }
        const run = Promise.resolve(def.handler(context, parsed)).then((r) =>
          typeof r === 'string' ? r : encodeResult(r)
        );
        const timeout = new Promise<string>((resolve) =>
          setTimeout(
            () =>
              resolve(
                encodeResult({
                  ok: false,
                  code: 'subtask_timeout',
                  detail: `"${tool}" did not finish within ${timeoutMs / 1000}s.`,
                })
              ),
            timeoutMs
          )
        );
        execResult = await Promise.race([run, timeout]);
      } catch (err: any) {
        execResult = encodeResult({
          ok: false,
          code: 'tool_error',
          detail: err?.message || 'Tool execution failed.',
        });
      }

      const parsedExec = parseToolResult(execResult);
      const execOk = parsedExec ? parsedExec.ok : !execResult.startsWith('Error');
      if (!execOk) {
        lastDetail = parsedExec && parsedExec.ok === false ? parsedExec.detail : execResult;
        continue; // retry
      }

      // Visual verification on fresh frames.
      const frames = collectVerificationFrames(context);
      if (frames.length === 0) {
        // No camera — fall back to trusting the tool result.
        return encodeResult({
          ok: true,
          message: `"${tool}" reported success (no camera available for visual verification). ${parsedExec && parsedExec.ok ? parsedExec.message : ''}`,
          post_state: { attempt, verified: false },
        });
      }
      let verdict;
      try {
        progress(`verifying: ${truncateSummary(success_criteria, 70)}`);
        verdict = await detectSubtaskSuccess(context, success_criteria, frames, {
          signal,
        });
      } catch (err: any) {
        return encodeResult({
          ok: true,
          message: `"${tool}" reported success but the visual verifier errored (${err?.message || 'unknown'}). Treat as unverified.`,
          post_state: { attempt, verified: false },
        });
      }

      if (verdict.success) {
        return encodeResult({
          ok: true,
          message: `Subtask done and visually verified: ${success_criteria}`,
          post_state: {
            attempt,
            verified: true,
            toolMessage: parsedExec && parsedExec.ok ? parsedExec.message : undefined,
            rationale: verdict.rationale,
          },
        });
      }
      lastDetail = `Tool "${tool}" completed but the camera does not show success. Detector reasoning:\n${verdict.rationale}`;
    }

    return encodeResult({
      ok: false,
      code: 'subtask_failed',
      detail: `Failed after ${attempts} attempt(s). ${lastDetail}`,
      suggestion:
        'Decompose into smaller steps (e.g. approach first, then act), try an alternative tool, or skip this subtask and continue the mission — report the skip to the user.',
    });
  },
};
