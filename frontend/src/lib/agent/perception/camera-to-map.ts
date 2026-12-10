/**
 * Transform camera-optical-frame points into the map frame.
 *
 *   p_map = T_map_base(2D pose) · T_base_cam(static TF) · p_cam
 *
 * The static TF base_link → camera_optical_frame already includes the optical
 * rotation (x-right/y-down/z-forward → ROS body axes), so plain matrix
 * composition is all that's needed. The base←camera matrix is cached per
 * camera frame id for the session.
 */

import type { TopicManager } from '@/utils/ros/TopicManager';
import { resolveStaticTransform, mat4Multiply } from '@/utils/ros/tf-static';

export interface Pose2D {
  x: number;
  y: number;
  theta: number;
}

const cameraToBaseCache = new Map<
  string,
  Promise<{ matrix: number[]; resolved: boolean }>
>();

/**
 * Resolve base_link ← cameraFrameId from /tf_static. Cached per frame id.
 * On failure (`resolved: false`) callers MUST fall back to the bearing
 * heuristic — the fallback matrix is a lidar mount offset, not a camera pose.
 */
export function getCameraToBase(
  topicManager: TopicManager,
  cameraFrameId: string
): Promise<{ matrix: number[]; resolved: boolean }> {
  const key = cameraFrameId;
  const cached = cameraToBaseCache.get(key);
  if (cached) return cached;
  const promise = resolveStaticTransform({
    topicManager,
    targetFrame: cameraFrameId,
    baseFrame: 'base_link',
    timeoutMs: 5000,
  }).promise.then((result) => {
    // Don't cache failures — the latched burst may just have been missed;
    // a later call should retry.
    if (!result.resolved) cameraToBaseCache.delete(key);
    return result;
  });
  cameraToBaseCache.set(key, promise);
  return promise;
}

/** Clear the TF cache (e.g. when connecting to a different robot). */
export function clearCameraToBaseCache(): void {
  cameraToBaseCache.clear();
}

/** Column-major T_map_base from the robot's 2D map pose (z=0). */
export function mat4FromPose2D(pose: Pose2D): number[] {
  const c = Math.cos(pose.theta);
  const s = Math.sin(pose.theta);
  return [
    c, s, 0, 0,
    -s, c, 0, 0,
    0, 0, 1, 0,
    pose.x, pose.y, 0, 1,
  ];
}

function applyMat4(
  m: number[],
  p: { x: number; y: number; z: number }
): { x: number; y: number; z: number } {
  return {
    x: m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
    y: m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
    z: m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14],
  };
}

/** p_map = T_map_base · T_base_cam · p_cam */
export function cameraPointToMap(
  pCam: { x: number; y: number; z: number },
  camToBase: number[],
  pose: Pose2D
): { x: number; y: number; z: number } {
  return applyMat4(mat4Multiply(mat4FromPose2D(pose), camToBase), pCam);
}
