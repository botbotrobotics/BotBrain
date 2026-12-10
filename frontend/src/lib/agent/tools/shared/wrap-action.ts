import type { RobotActionCallbackOptions } from '@/types/RobotActionTypes';
import type { AgentToolContext } from './context';
import type { StructuredToolResult } from './result';

export function wrapAction(
  context: AgentToolContext,
  actionName: string
): Promise<string> {
  if (!context.isOnline) {
    return Promise.resolve(`Error: Robot is not connected.`);
  }
  if (context.hiddenActions?.includes(actionName)) {
    return Promise.resolve(
      `Error: Action "${actionName}" is disabled on this robot for safety. Do not retry; tell the user it is unavailable.`
    );
  }
  const action = context.robotActions[actionName];
  if (!action) {
    return Promise.resolve(`Error: Action "${actionName}" not found.`);
  }
  return new Promise<string>((resolve) => {
    const options: RobotActionCallbackOptions = {
      callback: () => resolve(`Success: ${action.label || actionName} executed.`),
      failedCallback: (error?: string) =>
        resolve(
          `Error: ${action.label || actionName} failed — ${error || 'unknown error'}.`
        ),
    };
    action.action(options);
  });
}

/**
 * Dispatch a robot action and return a StructuredToolResult. Use this for new
 * tool handlers so the agent loop can read `suggestion` and recover consistently.
 */
export function wrapStructuredAction(
  context: AgentToolContext,
  actionName: string,
  opts?: {
    successMessage?: string;
    failureCode?: string;
    failureSuggestion?: string;
  }
): Promise<StructuredToolResult> {
  if (!context.isOnline) {
    return Promise.resolve({
      ok: false,
      code: 'offline',
      detail: 'Robot is not connected.',
      suggestion: 'Tell the user to reconnect the robot before retrying.',
    });
  }
  if (context.hiddenActions?.includes(actionName)) {
    return Promise.resolve({
      ok: false,
      code: 'action_disabled',
      detail: `Action "${actionName}" is disabled on this robot for safety (payload restriction).`,
      suggestion:
        'Do NOT retry. Tell the user this action is unavailable on this robot.',
    });
  }
  const action = context.robotActions[actionName];
  if (!action) {
    return Promise.resolve({
      ok: false,
      code: 'action_not_found',
      detail: `Action "${actionName}" not found on this robot.`,
      suggestion:
        'This capability may not be supported on the current robot model. Inform the user.',
    });
  }
  return new Promise<StructuredToolResult>((resolve) => {
    const options: RobotActionCallbackOptions = {
      callback: () =>
        resolve({
          ok: true,
          message:
            opts?.successMessage || `${action.label || actionName} executed.`,
        }),
      failedCallback: (error?: string) =>
        resolve({
          ok: false,
          code: opts?.failureCode || 'action_failed',
          detail: `${action.label || actionName} failed — ${error || 'unknown error'}.`,
          suggestion:
            opts?.failureSuggestion ||
            'Try once more; if it still fails, inform the user.',
        }),
    };
    action.action(options);
  });
}
