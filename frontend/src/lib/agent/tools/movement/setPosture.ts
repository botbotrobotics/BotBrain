import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { wrapStructuredAction } from '../shared/wrap-action';
import type { StructuredToolResult } from '../shared/result';

const schema = z.object({
  state: z
    .enum(['stand', 'balance', 'sit', 'lie'])
    .describe(
      'Target posture: "stand" = upright idle, "balance" = unlocked balance-stand (required before locomotion on Go2), "sit" = sitting, "lie" = lying down.'
    ),
});

/**
 * On Go2, transitioning into balance_stand from lying/damping/joint-lock/sit
 * requires TWO separate dispatches — first getUp, then balanceStand. A single
 * `balanceStand` call from those states is a no-op. This helper encapsulates
 * the full state machine so the agent can just ask for "balance" regardless
 * of the starting posture.
 */
async function ensureBalance(
  ctx: Parameters<AgentToolDefinition['handler']>[0]
): Promise<StructuredToolResult> {
  const go2 = ctx.getGo2State?.();
  // If we already know we're movement-ready, skip entirely.
  if (go2?.movementReady) {
    return { ok: true, message: 'Already in balance_stand / locomotion.' };
  }

  // If we don't know the posture (non-Go2 or no state yet), prep conservatively:
  // stand up first, then balance_stand. stand_up from a standing pose is a no-op.
  const needsStandUp =
    !go2 ||
    (go2.posture !== 'idle_stand' && go2.posture !== 'balance_stand' &&
      go2.posture !== 'locomotion');

  if (needsStandUp) {
    const up = await wrapStructuredAction(ctx, 'getUp', {
      successMessage: 'Stood up.',
      failureCode: 'stand_up_failed',
      failureSuggestion:
        'Ensure the robot is on a stable surface and retry; if it still fails inform the user.',
    });
    if (!up.ok) return up;
  }

  const bal = await wrapStructuredAction(ctx, 'balanceStand', {
    successMessage: 'Posture set to balance.',
    failureCode: 'balance_stand_failed',
    failureSuggestion:
      'Make sure the robot has fully stood up first, then retry.',
  });
  return bal;
}

export const setPosture: AgentToolDefinition<typeof schema> = {
  name: 'set_posture',
  category: 'movement',
  description:
    'Change the robot body posture. Check [state] before calling — if `posture` already matches the target, do NOT call this (it wastes a turn). Use "balance" as the pre-movement state on Go2; this tool handles the full stand-up→balance-stand sequence internally, so one call is enough even from lying / damping / sit. Do NOT use for gestures — use perform_gesture. Do NOT use to halt — use stop.',
  schema,
  handler: async (ctx, { state }): Promise<StructuredToolResult> => {
    if (state === 'balance') {
      return ensureBalance(ctx);
    }

    const actionByState: Record<string, { action: string; label: string }> = {
      stand: { action: 'getUp', label: 'Stand up' },
      sit: { action: 'sit', label: 'Sit' },
      lie: { action: 'getDown', label: 'Lie down' },
    };
    const entry = actionByState[state];
    return wrapStructuredAction(ctx, entry.action, {
      successMessage: `Posture set to ${state}.`,
      failureCode: 'posture_change_failed',
      failureSuggestion:
        'Check if the robot is on a stable surface and retry once; otherwise inform the user.',
    });
  },
};
