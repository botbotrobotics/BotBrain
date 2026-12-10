import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { callER } from '../vision/gemini-er-call';
import {
  sceneFromER,
  pixelToBearing,
  estimateDistanceFromY,
  type SceneObservation,
} from './spatial';
import { groundPointFromER } from '../../perception/ground-point';
import type { AgentToolContext } from '../shared/context';

const schema = z.object({
  description: z
    .string()
    .describe('What to inspect / look around (e.g. "the cone", "the chair", "the box").'),
  radius_m: z
    .number()
    .min(0.4)
    .max(3)
    .optional()
    .describe('Orbit radius override. By default the tool picks an adaptive radius from scene analysis.'),
  num_viewpoints: z
    .number()
    .int()
    .min(2)
    .max(8)
    .optional()
    .describe('How many evenly-spaced viewpoints around the target. Default 4.'),
  arc_degrees: z
    .number()
    .min(60)
    .max(360)
    .optional()
    .describe('Total arc to cover. By default the tool shrinks the arc when the scene is tight.'),
});

interface Observation {
  index: number;
  angleDeg: number;
  caption: string;
  ok: boolean;
  attempts: number;
}

const MIN_RADIUS = 0.6;
const MAX_DEFAULT_RADIUS = 1.5;
const WALL_MARGIN_M = 0.3;

function clamp(value: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, value));
}

function pickRadius(scene: SceneObservation | null, override?: number): number {
  if (override !== undefined) return override;
  const footprint = scene?.objectRadiusM ?? 0;
  const desired = Math.max(footprint * 2 + 0.4, 1.0);
  return clamp(desired, MIN_RADIUS, MAX_DEFAULT_RADIUS);
}

function pickArc(scene: SceneObservation | null, radius: number, override?: number): number {
  if (override !== undefined) return (override * Math.PI) / 180;
  const behind = scene?.clearance.behindM;
  if (behind !== null && behind !== undefined && behind < radius + WALL_MARGIN_M) {
    return (180 * Math.PI) / 180;
  }
  return (270 * Math.PI) / 180;
}

/** Signed skew in radians that biases the arc toward the side with more clearance. */
function pickArcSkew(scene: SceneObservation | null): number {
  const left = scene?.clearance.leftM;
  const right = scene?.clearance.rightM;
  if (left == null || right == null) return 0;
  if (Math.abs(left - right) < 0.4) return 0;
  // +30° toward the open side (left is +, right is -)
  return ((left > right ? 30 : -30) * Math.PI) / 180;
}

async function navigateWithRetry(
  context: AgentToolContext,
  tx: number,
  ty: number,
  baseAngle: number,
  baseRadius: number,
  scene: SceneObservation | null,
  signal: AbortSignal | undefined
): Promise<{ ok: boolean; attempts: number }> {
  // Retry ladder: direct → shrunk radius → angle shifted toward the open side.
  const leftOpen = (scene?.clearance.leftM ?? 0) >= (scene?.clearance.rightM ?? 0);
  const shiftSign = leftOpen ? 1 : -1;
  const shiftRad = (15 * Math.PI) / 180;

  const attempts: Array<{ r: number; a: number }> = [
    { r: baseRadius, a: baseAngle },
    { r: Math.max(MIN_RADIUS, baseRadius * 0.75), a: baseAngle },
    { r: Math.max(MIN_RADIUS, baseRadius * 0.75), a: baseAngle + shiftSign * shiftRad },
  ];

  for (let i = 0; i < attempts.length; i++) {
    if (signal?.aborted) return { ok: false, attempts: i };
    const { r, a } = attempts[i];
    const wx = tx + r * Math.cos(a);
    const wy = ty + r * Math.sin(a);
    const facing = Math.atan2(ty - wy, tx - wx);
    // Bias nav2 toward an arc: drop a midpoint halfway between the current
    // pose angle and the target viewpoint angle, still on the orbit circle.
    const pose = context.getCurrentPose();
    let waypoints: Array<{ x: number; y: number; theta: number }>;
    if (pose) {
      const curAngle = Math.atan2(pose.y - ty, pose.x - tx);
      const midAngle = (curAngle + a) / 2;
      const mx = tx + r * Math.cos(midAngle);
      const my = ty + r * Math.sin(midAngle);
      const mFacing = Math.atan2(ty - my, tx - mx);
      waypoints = [
        { x: mx, y: my, theta: mFacing },
        { x: wx, y: wy, theta: facing },
      ];
    } else {
      waypoints = [{ x: wx, y: wy, theta: facing }];
    }

    const onAbort = () => context.cancelNavigation();
    signal?.addEventListener('abort', onAbort, { once: true });
    try {
      const result = await context.navigateWaypoints(waypoints);
      if (result.success) return { ok: true, attempts: i + 1 };
    } catch {
      // fall through to next attempt
    } finally {
      signal?.removeEventListener('abort', onAbort);
    }
  }
  return { ok: false, attempts: attempts.length };
}

export const inspectObject: AgentToolDefinition<typeof schema> = {
  name: 'inspect_object',
  category: 'control',
  description:
    'Look around / inspect a visible object from multiple sides using nav2. Performs one Gemini ER scene analysis (target point, metric distance, footprint size, clearance to walls), picks an adaptive orbit radius and arc, drives the robot to N viewpoints via smoothed arc waypoints (with retry), and captures a Gemini vision caption at each viewpoint. Use this for "look around X", "inspect X", "check all sides of X", "circle the X", "pan around X".',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { description, radius_m, num_viewpoints, arc_degrees }) => {
    if (!context.isOnline) {
      return encodeResult({ ok: false, code: 'offline', detail: 'Robot is not connected.' });
    }
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'inspect_object needs a Gemini API key.',
      });
    }
    const pose0 = context.getCurrentPose();
    if (!pose0) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot is not localized on the map.',
      });
    }

    // Phase A — scene analysis via Gemini ER 1.6.
    let scene: SceneObservation | null = null;
    try {
      scene = await sceneFromER(context, description);
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'point_failed',
        detail: err?.message || 'Gemini ER scene call failed.',
      });
    }
    if (!scene || !scene.target) {
      return encodeResult({
        ok: false,
        code: 'no_match',
        detail: `Cannot see "${description}" in the current frame.`,
        suggestion:
          'Turn the robot to scan the area first, then call inspect_object again when the target is in view.',
      });
    }

    const point = scene.target;
    const bearing = pixelToBearing(point.xNorm);
    const distEst = scene.distanceM ?? estimateDistanceFromY(point.yNorm);
    const targetAngle = pose0.theta + bearing;
    let tx = pose0.x + distEst * Math.cos(targetAngle);
    let ty = pose0.y + distEst * Math.sin(targetAngle);

    // Depth-grounded orbit center: when the depth camera can measure the
    // target, its map position replaces the bearing+estimate guess — the
    // single biggest source of orbit drift.
    try {
      const grounded = await groundPointFromER(context, description);
      if (grounded?.map && grounded.method === 'depth') {
        tx = grounded.map.x;
        ty = grounded.map.y;
      }
    } catch {
      // Non-fatal — keep the scene-based estimate.
    }

    const radius = pickRadius(scene, radius_m);
    const arc = pickArc(scene, radius, arc_degrees);
    const arcSkew = arc_degrees === undefined ? pickArcSkew(scene) : 0;
    const n = num_viewpoints ?? 4;

    // Center the arc on the side we are currently approaching from, then
    // skew toward whichever side has more clearance.
    const startAngleFromTarget =
      Math.atan2(pose0.y - ty, pose0.x - tx) + arcSkew;

    const observations: Observation[] = [];
    const half = arc / 2;
    const step = n > 1 ? arc / (n - 1) : 0;
    const signal = context.abortRef.current?.signal;

    for (let i = 0; i < n; i++) {
      if (signal?.aborted) {
        return encodeResult({
          ok: observations.length > 0,
          code: 'aborted',
          detail: `Aborted after ${observations.length} viewpoint(s).`,
        } as any);
      }
      const a = startAngleFromTarget - half + step * i;
      const angleDeg = Math.round(((a - startAngleFromTarget) * 180) / Math.PI);

      // Phase B — nav to viewpoint with retry ladder + smoothed arc waypoint.
      const { ok: navOk, attempts } = await navigateWithRetry(
        context,
        tx,
        ty,
        a,
        radius,
        scene,
        signal
      );
      if (!navOk) {
        observations.push({
          index: i,
          angleDeg,
          caption: 'navigation to this viewpoint failed (likely obstructed)',
          ok: false,
          attempts,
        });
        continue;
      }

      // Re-acquire target from the new viewpoint so later viewpoints correct
      // for any drift in (tx, ty). Depth-measured positions are trusted more
      // than heuristic ones.
      try {
        const re = await groundPointFromER(context, description);
        if (re?.map) {
          const drift = Math.hypot(re.map.x - tx, re.map.y - ty);
          if (re.method === 'depth' && drift < radius) {
            // Measured position — adopt it almost fully.
            tx = 0.2 * tx + 0.8 * re.map.x;
            ty = 0.2 * ty + 0.8 * re.map.y;
          } else if (drift < radius * 0.5) {
            // Heuristic position — nudge only, capped so a bad re-acquisition
            // can't teleport the orbit center.
            tx = 0.7 * tx + 0.3 * re.map.x;
            ty = 0.7 * ty + 0.3 * re.map.y;
          }
        }
      } catch {
        // Non-fatal — keep the existing target estimate.
      }

      // Capture Gemini ER caption from this viewpoint.
      const frame = context.getFrontCameraFrame();
      let caption = '(no frame)';
      if (frame) {
        try {
          const { text } = await callER(
            context,
            `You are inspecting "${description}" from one of several viewpoints. Describe what you see of the object from this angle in 1-2 short sentences. Note any features, damage, labels, or things behind it.`,
            frame,
            { signal, thinkingLevel: 'minimal' }
          );
          caption = text || '(empty)';
        } catch (err: any) {
          caption = `(see failed: ${err?.message || 'unknown'})`;
        }
      }
      observations.push({
        index: i,
        angleDeg,
        caption,
        ok: true,
        attempts,
      });
    }

    const okCount = observations.filter((o) => o.ok).length;
    const summary = observations
      .map(
        (o) =>
          `[viewpoint ${o.index + 1} @ ${o.angleDeg}° (${o.attempts} attempt${o.attempts === 1 ? '' : 's'})] ${o.caption}`
      )
      .join('\n');
    const header =
      okCount > 0
        ? `Inspected "${point.label}" from ${okCount}/${n} viewpoint(s) at radius ${radius.toFixed(2)}m (arc ${Math.round((arc * 180) / Math.PI)}°).`
        : `Could not reach any viewpoint around "${point.label}".`;
    const sceneLine = scene.notes ? `\nScene: ${scene.notes}` : '';
    return encodeResult({
      ok: okCount > 0,
      message: `${header}${sceneLine}\n${summary}`,
      post_state: {
        target: { x: tx, y: ty, label: point.label },
        radius,
        arc_deg: Math.round((arc * 180) / Math.PI),
        scene: {
          distance_m: scene.distanceM,
          object_radius_m: scene.objectRadiusM,
          clearance: scene.clearance,
        },
        observations,
      },
    } as any);
  },
};
