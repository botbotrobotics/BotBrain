/**
 * Robot `mode` field values, originally from the Unitree SDK:
 * https://github.com/unitreerobotics/unitree_sdk2
 *
 * Now sourced from the `mode` field of `/robot_status`
 * (`bot_custom_interfaces/msg/RobotStatus`), where `0` means "unknown" —
 * the normal state right after boot, before the first DDS packet.
 * `RESERVE_4`, `RECOVERY_STAND` (8) and `RESERVE_9` are not in that enum and
 * should not occur, but are kept so unexpected values do not break callers.
 *
 * Used by the agent to reason about whether the robot is already in a
 * movement-ready state and skip redundant prep calls.
 */
export const GO2_MODE = {
  IDLE: 0,
  BALANCE_STAND: 1,
  POSE: 2,
  LOCOMOTION: 3,
  RESERVE_4: 4,
  LIE_DOWN: 5,
  JOINT_LOCK: 6,
  DAMPING: 7,
  RECOVERY_STAND: 8,
  RESERVE_9: 9,
  SIT: 10,
} as const;

export type Go2PostureName =
  | 'idle_stand'
  | 'balance_stand'
  | 'pose'
  | 'locomotion'
  | 'lie'
  | 'joint_lock'
  | 'damping'
  | 'recovery_stand'
  | 'sit'
  | 'unknown';

export function go2ModeToPosture(mode: number | null | undefined): Go2PostureName {
  switch (mode) {
    // `/robot_status` publishes 0 before the first DDS packet arrives, so it
    // means "not reported yet" rather than a known idle posture.
    case GO2_MODE.IDLE:
      return 'unknown';
    case GO2_MODE.BALANCE_STAND:
      return 'balance_stand';
    case GO2_MODE.POSE:
      return 'pose';
    case GO2_MODE.LOCOMOTION:
      return 'locomotion';
    case GO2_MODE.LIE_DOWN:
      return 'lie';
    case GO2_MODE.JOINT_LOCK:
      return 'joint_lock';
    case GO2_MODE.DAMPING:
      return 'damping';
    case GO2_MODE.RECOVERY_STAND:
      return 'recovery_stand';
    case GO2_MODE.SIT:
      return 'sit';
    default:
      return 'unknown';
  }
}

export function isGo2MovementReady(mode: number | null | undefined): boolean {
  return mode === GO2_MODE.BALANCE_STAND || mode === GO2_MODE.LOCOMOTION;
}
