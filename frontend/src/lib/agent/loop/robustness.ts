/**
 * Per-turn robustness guards shared by agent loops: repeat-call blocking and
 * a per-tool circuit breaker. Extracted from the LangChain loop's inline
 * logic so the native ER loop gets identical behavior.
 */

import type { StructuredToolError } from '../tools/shared/result';

export interface TurnGuards {
  /** Blocks an exact (tool, args) repeat of the immediately previous call. */
  checkRepeat(name: string, argsJson: string): StructuredToolError | null;
  /** Blocks a tool after `limit` consecutive failures this turn. */
  checkCircuit(name: string): StructuredToolError | null;
  /** Record the outcome of an executed call. */
  record(name: string, argsJson: string, ok: boolean): void;
}

export function createTurnGuards(limit = 3): TurnGuards {
  const failureStreakByTool = new Map<string, number>();
  const lastCallSignatureByTool = new Map<string, string>();

  return {
    checkRepeat(name, argsJson) {
      const signature = `${name}::${argsJson}`;
      if (lastCallSignatureByTool.get(name) === signature) {
        return {
          ok: false,
          code: 'repeat_call_blocked',
          detail: `You just called ${name} with these exact arguments and nothing has changed. This call is being blocked to prevent a loop.`,
          suggestion:
            'Read the previous tool result or [state] again, then try a different approach or ask the user.',
        };
      }
      return null;
    },
    checkCircuit(name) {
      const streak = failureStreakByTool.get(name) || 0;
      if (streak >= limit) {
        return {
          ok: false,
          code: 'circuit_breaker_open',
          detail: `${name} has failed ${streak} times in a row this turn. Further calls are blocked.`,
          suggestion:
            'Call ask_user to explain the problem and get guidance, or try a completely different tool.',
        };
      }
      return null;
    },
    record(name, argsJson, ok) {
      lastCallSignatureByTool.set(name, `${name}::${argsJson}`);
      const streak = failureStreakByTool.get(name) || 0;
      failureStreakByTool.set(name, ok ? 0 : streak + 1);
    },
  };
}
