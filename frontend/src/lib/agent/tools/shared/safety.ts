import type { AgentToolContext } from './context';
import type { StructuredToolResult } from './result';

export const SAFETY_LIMITS = {
  MAX_RELATIVE_MOVE_METERS: 5,
  MIN_BATTERY_PCT_FOR_MOVEMENT: 0.15,
} as const;

export function checkMovementSafety(
  context: AgentToolContext
): StructuredToolResult | null {
  const battery = context.getBatteryState();
  if (battery && typeof battery.percentage === 'number' && battery.percentage > 0) {
    if (battery.percentage < SAFETY_LIMITS.MIN_BATTERY_PCT_FOR_MOVEMENT) {
      return {
        ok: false,
        code: 'battery_low',
        detail: `Battery at ${Math.round(battery.percentage * 100)}% — below safety floor of ${Math.round(
          SAFETY_LIMITS.MIN_BATTERY_PCT_FOR_MOVEMENT * 100
        )}%.`,
        suggestion:
          'Tell the user the battery is too low for movement and ask them to put the robot on its charger.',
      };
    }
  }
  return null;
}
