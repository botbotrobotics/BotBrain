/**
 * groundPointFromER — the central perception upgrade.
 *
 * Asks Gemini ER to point at an object, then grounds that 2D point in 3D:
 *   depth camera (RGBD snapshot) → pinhole deprojection → static TF → map.
 *
 * Degradation chain (honest, reported via `method`):
 *   'depth'        — measured from the aligned depth image (±few cm)
 *   'er_distance'  — model-estimated metric distance (±30%)
 *   'y_heuristic'  — legacy y-position guess (±50%; treat as rough)
 *
 * One ER call total: the pointing prompt also asks for an estimated distance
 * so the middle fallback costs nothing extra.
 */

import type { AgentToolContext } from '../tools/shared/context';
import { callER, parseJsonish } from '../tools/vision/gemini-er-call';
import {
  pixelToBearing,
  estimateDistanceFromY,
} from '../tools/control/spatial';
import { captureRgbdSnapshot, type RgbdSnapshot } from './rgbd-capture';
import { depthAtPixelSpiral, deprojectPixel } from './depth';
import { getCameraToBase, cameraPointToMap } from './camera-to-map';

export type GroundingMethod = 'depth' | 'er_distance' | 'y_heuristic';

export interface GroundedPoint {
  label: string;
  yNorm: number;
  xNorm: number;
  /** Map-frame position of the object (null when the robot is not localized). */
  map: { x: number; y: number; z: number } | null;
  /** Straight-line camera→object distance in meters. */
  distanceM: number;
  /** Relative bearing (radians, positive = left) in the robot body frame. */
  bearingRad: number;
  method: GroundingMethod;
  cameraSide: 'front' | 'back';
}

interface ERPointWithDistance {
  point: [number, number];
  label?: string;
  distance_m?: number | null;
}

function clamp01(v: number): number {
  if (v > 1) return Math.max(0, Math.min(1, v / 1000));
  return Math.max(0, Math.min(1, v));
}

function buildPrompt(description: string): string {
  return `Point to the single best instance of: "${description}" in this image.
If the object is NOT clearly visible, respond with the empty array [].
Otherwise respond ONLY with a JSON array containing exactly one object:
[{"point": [y, x], "label": "<short label>", "distance_m": <estimated metric distance from the camera to the object in meters, or null if unsure>}]
Coordinates normalized 0-1000, y=0 top, x=0 left. No prose, no code fence. Do not guess the point — return [] if uncertain.`;
}

export async function groundPointFromER(
  context: AgentToolContext,
  description: string,
  opts: { side?: 'front' | 'back'; signal?: AbortSignal } = {}
): Promise<GroundedPoint | null> {
  if (!context.geminiApiKey) return null;
  const side = opts.side ?? 'front';
  const signal = opts.signal ?? context.abortRef.current?.signal;

  // 1) Best frame source: RGBD snapshot (registered depth + intrinsics).
  let snapshot: RgbdSnapshot | null = null;
  const rgbdTopic =
    side === 'front'
      ? context.perceptionTopics?.rgbdFront
      : context.perceptionTopics?.rgbdBack;
  if (context.topicManager && rgbdTopic) {
    snapshot = await captureRgbdSnapshot(context.topicManager, rgbdTopic, {
      signal,
    });
  }

  const frame = snapshot
    ? {
        base64: snapshot.colorBase64,
        mimeType: snapshot.mimeType,
        width: snapshot.width,
        height: snapshot.height,
      }
    : side === 'front'
      ? context.getFrontCameraFrame()
      : (context.getBackCameraFrame?.() ?? null);
  if (!frame) return null;

  // 2) ER pointing (+ distance estimate) on that exact frame.
  const { text } = await callER(context, buildPrompt(description), frame, {
    signal,
    thinkingLevel: 'minimal',
  });
  const parsed = parseJsonish<ERPointWithDistance[]>(text);
  if (!Array.isArray(parsed) || parsed.length === 0) return null;
  const p = parsed[0];
  if (!Array.isArray(p.point) || p.point.length !== 2) return null;

  const yNorm = clamp01(p.point[0]);
  const xNorm = clamp01(p.point[1]);
  const label = p.label || description;
  const erDistance =
    typeof p.distance_m === 'number' &&
    Number.isFinite(p.distance_m) &&
    p.distance_m > 0.1 &&
    p.distance_m < 30
      ? p.distance_m
      : null;

  const pose = context.getCurrentPose();

  // 3) Depth path: deproject through intrinsics + static TF into the map.
  if (snapshot) {
    const u = xNorm * (snapshot.width - 1);
    const v = yNorm * (snapshot.height - 1);
    // Scale to depth resolution if it differs from color (defensive).
    const du = snapshot.depthWidth === snapshot.width
      ? u
      : (u * snapshot.depthWidth) / snapshot.width;
    const dv = snapshot.depthHeight === snapshot.height
      ? v
      : (v * snapshot.depthHeight) / snapshot.height;
    const zM = depthAtPixelSpiral(snapshot, du, dv);

    // Intrinsics-based bearing (more accurate than the fixed-HFOV fallback).
    const bearingCam = -Math.atan2(u - snapshot.intrinsics.cx, snapshot.intrinsics.fx);
    const bearingRad = side === 'back' ? bearingCam + Math.PI : bearingCam;

    if (zM !== null && context.topicManager && snapshot.cameraFrameId) {
      const pCam = deprojectPixel(snapshot.intrinsics, u, v, zM);
      const distanceM = Math.hypot(pCam.x, pCam.y, pCam.z);
      const tf = await getCameraToBase(
        context.topicManager,
        snapshot.cameraFrameId
      );
      if (tf.resolved && pose) {
        const map = cameraPointToMap(pCam, tf.matrix, pose);
        return {
          label,
          yNorm,
          xNorm,
          map,
          distanceM,
          bearingRad,
          method: 'depth',
          cameraSide: side,
        };
      }
      // Depth valid but TF unresolved — still report the measured distance;
      // approximate the map point from pose + bearing.
      return {
        label,
        yNorm,
        xNorm,
        map: pose ? approxMapPoint(pose, bearingRad, distanceM) : null,
        distanceM,
        bearingRad,
        method: 'depth',
        cameraSide: side,
      };
    }
  }

  // 4) Heuristic path: model distance if given, else y-position guess.
  const bearingBody = pixelToBearing(xNorm);
  const bearingRad = side === 'back' ? bearingBody + Math.PI : bearingBody;
  const distanceM = erDistance ?? estimateDistanceFromY(yNorm);
  return {
    label,
    yNorm,
    xNorm,
    map: pose ? approxMapPoint(pose, bearingRad, distanceM) : null,
    distanceM,
    bearingRad,
    method: erDistance !== null ? 'er_distance' : 'y_heuristic',
    cameraSide: side,
  };
}

function approxMapPoint(
  pose: { x: number; y: number; theta: number },
  bearingRad: number,
  distanceM: number
): { x: number; y: number; z: number } {
  const heading = pose.theta + bearingRad;
  return {
    x: pose.x + distanceM * Math.cos(heading),
    y: pose.y + distanceM * Math.sin(heading),
    z: 0,
  };
}

/** Human-readable accuracy note per grounding method (for tool messages). */
export function describeMethod(method: GroundingMethod): string {
  switch (method) {
    case 'depth':
      return 'depth-measured';
    case 'er_distance':
      return 'model-estimated (±30%)';
    case 'y_heuristic':
      return 'rough guess (±50%) — no depth reading';
  }
}
