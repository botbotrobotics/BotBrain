/**
 * Robot model slug → robot profile registry key (robots.type).
 *
 * Deliberately duplicated in utils/link_robot.sh — a shell script cannot import
 * from src/, and that copy derives the `type` of the robot it creates on boot.
 * Keep both in sync when adding models.
 */

export const MODEL_SLUG_TO_PROFILE: Record<string, string> = {
  go2: 'Go2-R1',
  go2w: 'Go2W-R1',
  g1: 'G1-R1',
  tita: 'Tita-R1',
};

export const DEFAULT_MODEL_PROFILE = 'Go2-R1';

/**
 * There is no profile → ROS slug direction here on purpose. Writing the robot's
 * model took a /set_robot_model call into robot_config_manager, which this
 * edition does not ship: the model is chosen once, when the robot is added, and
 * the fleet row never rewrites it. The robot's own model lives in
 * botbrain_ws/robot_config.yaml and is set by utils/install.sh.
 */

export function isKnownModelSlug(slug: string | null | undefined): boolean {
  return !!slug && slug in MODEL_SLUG_TO_PROFILE;
}

/**
 * Unknown slugs fall back to the default profile, so a model this app version
 * doesn't know yet never blocks adding the robot.
 */
export function getProfileForModelSlug(slug: string | null | undefined): string {
  return (slug && MODEL_SLUG_TO_PROFILE[slug]) || DEFAULT_MODEL_PROFILE;
}
