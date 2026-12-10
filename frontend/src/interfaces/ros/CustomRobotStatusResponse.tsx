export interface CustomRobotStatusResponse {
  emergency_stop: boolean;
  light_state: boolean;
  obstacle_avoidance_state: boolean;
  /**
   * Robot mode, published by `/robot_status`
   * (`bot_custom_interfaces/msg/RobotStatus`).
   *
   * `0` means "unknown", not an error — it is the normal state right after
   * boot, before the first DDS packet arrives. Values `4`, `8` and `9` are not
   * in the enum and should not occur, but must not break consumers.
   */
  mode: number;
}
