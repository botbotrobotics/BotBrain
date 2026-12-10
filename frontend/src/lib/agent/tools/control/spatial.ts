import type { AgentToolContext } from '../shared/context';
import { callER, parseJsonish } from '../vision/gemini-er-call';

export interface SceneObservation {
  target: SpatialPoint | null;
  distanceM: number | null;
  objectRadiusM: number | null;
  clearance: {
    leftM: number | null;
    rightM: number | null;
    behindM: number | null;
  };
  notes: string;
}

interface RawScene {
  target?: { point?: [number, number]; label?: string } | null;
  distance_m?: number | null;
  object_radius_m?: number | null;
  clearance?: {
    left_m?: number | null;
    right_m?: number | null;
    behind_m?: number | null;
  } | null;
  notes?: string;
}

function sanitizeMeters(v: unknown, min: number, max: number): number | null {
  if (typeof v !== 'number' || !Number.isFinite(v)) return null;
  if (v < min || v > max) return null;
  return v;
}

/**
 * Richer ER spatial query used by inspect_object / go_to_visual. One call
 * returns the target point, an estimated metric distance, an estimated
 * physical footprint radius, and clearance to the nearest obstacles around
 * the object — everything needed to plan a safe orbit. Any field the model
 * is unsure about is returned as null; callers fall back to heuristics.
 */
export async function sceneFromER(
  context: AgentToolContext,
  description: string
): Promise<SceneObservation | null> {
  if (!context.geminiApiKey) return null;
  const frame = context.getFrontCameraFrame();
  if (!frame) return null;
  const prompt = `You are helping a ground robot plan a safe orbit around: "${description}".
Analyze the image and respond ONLY with this JSON object (no prose, no code fence):
{
  "target": {"point": [y, x], "label": "<short label>"} | null,
  "distance_m": <metric distance from camera to the object, or null>,
  "object_radius_m": <approximate footprint radius in meters, or null>,
  "clearance": {
    "left_m": <meters of free space to the left of the object, or null>,
    "right_m": <meters of free space to the right of the object, or null>,
    "behind_m": <meters of free space behind the object, or null>
  },
  "notes": "<one short sentence noting nearby walls, corners, or obstacles>"
}
Coordinates are normalized 0-1000, y=0 top, x=0 left. If the object is not
clearly visible, return target=null. NEVER guess distances — use null when
you are not confident. Distances should be in meters as a decimal number.`;
  const { text } = await callER(context, prompt, frame, {
    signal: context.abortRef.current?.signal,
    thinkingLevel: 'medium',
  });
  const raw = parseJsonish<RawScene>(text);
  if (!raw || typeof raw !== 'object') return null;

  let target: SpatialPoint | null = null;
  if (
    raw.target &&
    Array.isArray(raw.target.point) &&
    raw.target.point.length === 2
  ) {
    target = {
      yNorm: n(raw.target.point[0]),
      xNorm: n(raw.target.point[1]),
      label: raw.target.label || description,
    };
  }

  return {
    target,
    distanceM: sanitizeMeters(raw.distance_m, 0.2, 20),
    objectRadiusM: sanitizeMeters(raw.object_radius_m, 0.02, 2),
    clearance: {
      leftM: sanitizeMeters(raw.clearance?.left_m, 0, 20),
      rightM: sanitizeMeters(raw.clearance?.right_m, 0, 20),
      behindM: sanitizeMeters(raw.clearance?.behind_m, 0, 20),
    },
    notes: typeof raw.notes === 'string' ? raw.notes : '',
  };
}

// Front camera horizontal field of view (radians). Mirrors the value used by
// waypointProjection.ts for the standard front camera (70°). Distinct from the
// back camera since this module only consumes the front frame.
export const FRONT_CAMERA_HFOV_RAD = (70 * Math.PI) / 180;

export interface SpatialPoint {
  yNorm: number;
  xNorm: number;
  label: string;
}

interface ERPoint {
  point: [number, number];
  label?: string;
}

function n(coord: number): number {
  if (coord > 1) return Math.max(0, Math.min(1, coord / 1000));
  return Math.max(0, Math.min(1, coord));
}

/**
 * Ask Gemini ER 1.6 to point at the first match for `description` in the
 * current front camera frame. Returns null if there is no frame, no key, or
 * no match.
 */
export async function pointFromER(
  context: AgentToolContext,
  description: string
): Promise<SpatialPoint | null> {
  if (!context.geminiApiKey) return null;
  const frame = context.getFrontCameraFrame();
  if (!frame) return null;
  const prompt = `Point to the single best instance of: "${description}" in this image.
If the object is NOT clearly visible in the image, respond with the empty array [].
Otherwise respond ONLY with a JSON array containing exactly one object:
[{"point": [y, x], "label": "<short label>"}]
Coordinates normalized 0-1000, y=0 top, x=0 left. No prose, no code fence. Do not guess — return [] if uncertain.`;
  const { text } = await callER(context, prompt, frame, {
    signal: context.abortRef.current?.signal,
    thinkingLevel: 'minimal',
  });
  const parsed = parseJsonish<ERPoint[]>(text);
  if (!Array.isArray(parsed) || parsed.length === 0) return null;
  const p = parsed[0];
  if (!Array.isArray(p.point) || p.point.length !== 2) return null;
  return {
    yNorm: n(p.point[0]),
    xNorm: n(p.point[1]),
    label: p.label || description,
  };
}

/**
 * Convert a normalized horizontal pixel coordinate (0=left .. 1=right) to a
 * relative bearing in radians where positive = left (matching the ROS /
 * waypointProjection convention).
 */
export function pixelToBearing(xNorm: number, hfovRad = FRONT_CAMERA_HFOV_RAD): number {
  return -((xNorm - 0.5) * hfovRad);
}

/**
 * Heuristic distance estimate from the vertical pixel coordinate. The bottom
 * of the frame is treated as ~1 m away and the top as ~5 m away. Used as a
 * fallback when no depth topic is available. Always clamped to [0.4, maxM].
 */
export function estimateDistanceFromY(yNorm: number, maxM = 5): number {
  const clamped = Math.max(0, Math.min(1, yNorm));
  const raw = 5 - 4 * clamped; // y=0 → 5m, y=1 → 1m
  return Math.max(0.4, Math.min(maxM, raw));
}
