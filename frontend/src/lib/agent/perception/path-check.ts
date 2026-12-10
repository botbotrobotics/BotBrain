/**
 * Nav-goal reachability gate via Nav2's IsPathValid service.
 *
 * Semantics: we sample a straight line robot→goal and only HARD-FAIL when the
 * goal cell itself is invalid — a blocked straight line is fine (Nav2 plans
 * around obstacles), but a goal inside an obstacle/inflation (typical when a
 * depth-grounded point lands ON the object) would make Nav2 churn. In that
 * case we walk the goal back along the ray to the last valid sample.
 * Service missing/timeout → proceed ungated (never brick navigation).
 */

import * as ROSLIB from 'roslib';
import type { Pose2D } from './camera-to-map';

export type GoalCheckResult =
  | {
      ok: true;
      goal: { x: number; y: number; theta: number };
      adjusted: boolean;
      /** True when the service was missing/timed out — goal NOT verified. */
      unavailable?: boolean;
      note?: string;
    }
  | { ok: false; reason: 'goal_in_obstacle' | 'no_valid_pose' };

function yawToQuat(theta: number): { x: number; y: number; z: number; w: number } {
  return { x: 0, y: 0, z: Math.sin(theta / 2), w: Math.cos(theta / 2) };
}

function buildPathMsg(
  from: Pose2D,
  goal: { x: number; y: number; theta: number },
  stepM: number
): { path: any; count: number } {
  const dx = goal.x - from.x;
  const dy = goal.y - from.y;
  const dist = Math.hypot(dx, dy);
  const steps = Math.max(2, Math.ceil(dist / stepM) + 1);
  const q = yawToQuat(goal.theta);
  const header = { frame_id: 'map', stamp: { sec: 0, nanosec: 0 } };
  const poses = [];
  for (let i = 0; i < steps; i++) {
    const t = i / (steps - 1);
    poses.push({
      header,
      pose: {
        position: { x: from.x + dx * t, y: from.y + dy * t, z: 0 },
        orientation: q,
      },
    });
  }
  return { path: { header, poses }, count: steps };
}

export async function checkGoalReachable(
  ros: ROSLIB.Ros,
  serviceName: string,
  from: Pose2D,
  goal: { x: number; y: number; theta: number },
  opts: { stepM?: number; timeoutMs?: number; minPullbackFromRobotM?: number } = {}
): Promise<GoalCheckResult> {
  const stepM = opts.stepM ?? 0.15;
  const timeoutMs = opts.timeoutMs ?? 3000;
  const minFromRobot = opts.minPullbackFromRobotM ?? 0.25;

  const { path, count } = buildPathMsg(from, goal, stepM);

  const response = await new Promise<any | null>((resolve) => {
    let settled = false;
    const finish = (v: any | null) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      resolve(v);
    };
    const timer = setTimeout(() => finish(null), timeoutMs);
    try {
      const service = new ROSLIB.Service({
        ros,
        name: serviceName,
        serviceType: 'nav2_msgs/srv/IsPathValid',
      });
      service.callService(
        { path } as any,
        (res: any) => finish(res),
        () => finish(null)
      );
    } catch {
      finish(null);
    }
  });

  // Service unavailable → proceed ungated with a note.
  if (!response) {
    return {
      ok: true,
      goal,
      adjusted: false,
      unavailable: true,
      note: 'is_path_valid unavailable — goal not verified',
    };
  }

  const invalid: number[] = Array.isArray(response.invalid_pose_indices)
    ? response.invalid_pose_indices
    : [];
  const invalidSet = new Set(invalid.map((i) => Number(i)));

  // Goal cell valid → publish as-is (mid-path blockage is Nav2's job).
  if (response.is_valid || !invalidSet.has(count - 1)) {
    return { ok: true, goal, adjusted: false };
  }

  // Goal cell invalid → walk back along the ray to the last valid sample.
  for (let i = count - 2; i >= 0; i--) {
    if (invalidSet.has(i)) continue;
    const t = i / (count - 1);
    const x = from.x + (goal.x - from.x) * t;
    const y = from.y + (goal.y - from.y) * t;
    if (Math.hypot(x - from.x, y - from.y) < minFromRobot) break;
    const pulledBackM = Math.hypot(goal.x - x, goal.y - y);
    return {
      ok: true,
      goal: { x, y, theta: goal.theta },
      adjusted: true,
      note: `goal was inside an obstacle; stopping ${pulledBackM.toFixed(2)}m short`,
    };
  }

  return { ok: false, reason: 'goal_in_obstacle' };
}
