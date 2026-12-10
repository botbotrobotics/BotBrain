/**
 * Geometry helpers for hand-drawn navigation paths.
 *
 * A path drawn on the map arrives as a dense, noisy list of points -- one per
 * mouse sample -- in map-frame metres. Two different consumers need it in two
 * different shapes:
 *
 *   - Storage wants it *sparse*: the drawn shape kept, the sampling noise
 *     dropped, so a path is a few dozen points in the database instead of a
 *     few thousand (`simplifyPath`).
 *   - Nav2's /follow_path wants it *dense and evenly spaced*: the controller
 *     picks its lookahead point from the path's own poses, so a sparse path
 *     makes it cut corners or stall between points (`resamplePath`).
 *
 * All distances are metres in the map frame; all angles are radians.
 */

export interface PathPoint {
  x: number;
  y: number;
}

export interface PathPose extends PathPoint {
  theta: number;
}

/** Point spacing sent to the controller. Roughly the resolution of a 5cm map. */
export const DEFAULT_PATH_SPACING_M = 0.05;

/** How far a point may be pulled off the drawn line before it is kept. */
export const DEFAULT_PATH_TOLERANCE_M = 0.06;

/** Total length of the polyline through `points`. */
export function pathLengthM(points: PathPoint[]): number {
  let length = 0;
  for (let i = 1; i < points.length; i++) {
    length += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  }
  return length;
}

/** Perpendicular distance from `p` to the segment `a`-`b`. */
function perpendicularDistance(p: PathPoint, a: PathPoint, b: PathPoint): number {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const segmentLengthSq = dx * dx + dy * dy;

  // Degenerate segment (a === b): fall back to point distance.
  if (segmentLengthSq === 0) {
    return Math.hypot(p.x - a.x, p.y - a.y);
  }

  // Project p onto the segment, clamped to its ends.
  const t = Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / segmentLengthSq));
  return Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

/**
 * Ramer-Douglas-Peucker simplification.
 *
 * Iterative rather than recursive: a path drawn slowly across a large map can
 * carry several thousand samples, which is enough to blow the call stack on
 * the textbook recursive form.
 */
export function simplifyPath(
  points: PathPoint[],
  toleranceM: number = DEFAULT_PATH_TOLERANCE_M
): PathPoint[] {
  if (points.length <= 2) return [...points];

  const keep = new Array<boolean>(points.length).fill(false);
  keep[0] = true;
  keep[points.length - 1] = true;

  const stack: Array<[number, number]> = [[0, points.length - 1]];

  while (stack.length > 0) {
    const [first, last] = stack.pop()!;
    if (last <= first + 1) continue;

    let maxDistance = 0;
    let farthest = first;

    for (let i = first + 1; i < last; i++) {
      const distance = perpendicularDistance(points[i], points[first], points[last]);
      if (distance > maxDistance) {
        maxDistance = distance;
        farthest = i;
      }
    }

    if (maxDistance > toleranceM) {
      keep[farthest] = true;
      stack.push([first, farthest], [farthest, last]);
    }
  }

  return points.filter((_, i) => keep[i]);
}

/**
 * Re-sample a polyline so consecutive points sit `spacingM` apart, walking the
 * original segments and interpolating. The final point is always the original
 * end point, so the path still terminates exactly where it was drawn (that
 * last step may therefore be shorter than `spacingM`).
 */
export function resamplePath(
  points: PathPoint[],
  spacingM: number = DEFAULT_PATH_SPACING_M
): PathPoint[] {
  if (points.length < 2 || spacingM <= 0) return [...points];

  const resampled: PathPoint[] = [points[0]];
  // Distance still to cover before the next sample lands.
  let remaining = spacingM;

  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1];
    const b = points[i];
    let segmentLength = Math.hypot(b.x - a.x, b.y - a.y);
    if (segmentLength === 0) continue;

    const ux = (b.x - a.x) / segmentLength;
    const uy = (b.y - a.y) / segmentLength;
    let cursorX = a.x;
    let cursorY = a.y;

    while (segmentLength >= remaining) {
      cursorX += ux * remaining;
      cursorY += uy * remaining;
      resampled.push({ x: cursorX, y: cursorY });
      segmentLength -= remaining;
      remaining = spacingM;
    }

    // Carry the leftover into the next segment so spacing stays even across
    // the joins rather than resetting at every original vertex.
    remaining -= segmentLength;
  }

  const last = points[points.length - 1];
  const tail = resampled[resampled.length - 1];
  if (Math.hypot(last.x - tail.x, last.y - tail.y) > 1e-6) {
    resampled.push({ ...last });
  }

  return resampled;
}

/** How far back along a path to look when reading off its final heading. */
const HEADING_LOOKBACK_M = 0.1;

/**
 * Tangent length of a generated curve, as a fraction of the straight-line
 * distance being spanned. Higher bulges the curve out further; above ~0.8 a
 * sharp turn starts to overshoot past the target and double back.
 */
const CURVE_TANGENT_SCALE = 0.55;

/**
 * Direction the path is travelling as it reaches its last point, or null if it
 * is too short to have one.
 *
 * Walks back far enough to clear the sampling noise of a freehand stroke: the
 * last two points of a hand-drawn line can be a millimetre apart and point
 * anywhere.
 */
function incomingHeading(points: PathPoint[]): number | null {
  if (points.length < 2) return null;

  const end = points[points.length - 1];
  for (let i = points.length - 2; i >= 0; i--) {
    const dx = end.x - points[i].x;
    const dy = end.y - points[i].y;
    if (Math.hypot(dx, dy) >= HEADING_LOOKBACK_M) {
      return Math.atan2(dy, dx);
    }
  }

  // Shorter than the lookback but still a line: use whatever length it has.
  const first = points[0];
  const dx = end.x - first.x;
  const dy = end.y - first.y;
  return dx === 0 && dy === 0 ? null : Math.atan2(dy, dx);
}

/**
 * Points extending `path` to `target` along a curve that leaves the path in
 * the direction it was already travelling, so the join is smooth rather than a
 * corner. The returned points exclude the path's current end and finish
 * exactly on `target`.
 *
 * A cubic Hermite: the start tangent is the path's own heading, the end
 * tangent the straight line into the target. With no heading to continue --
 * the path is empty or a single point -- the extension is just the target
 * itself, which reads as a straight segment.
 */
export function smoothExtension(
  path: PathPoint[],
  target: PathPoint,
  spacingM: number = DEFAULT_PATH_SPACING_M
): PathPoint[] {
  if (path.length === 0) return [{ ...target }];

  const start = path[path.length - 1];
  const chordX = target.x - start.x;
  const chordY = target.y - start.y;
  const chord = Math.hypot(chordX, chordY);
  if (chord < 1e-6) return [];

  const heading = incomingHeading(path);
  if (heading === null) return [{ ...target }];

  const m = chord * CURVE_TANGENT_SCALE;
  const startTangentX = Math.cos(heading) * m;
  const startTangentY = Math.sin(heading) * m;
  const endTangentX = (chordX / chord) * m;
  const endTangentY = (chordY / chord) * m;

  // The curve is longer than the chord it spans, so this over-samples a little
  // rather than leaving gaps; the send-time re-sample evens it out anyway.
  const steps = Math.max(8, Math.ceil(chord / spacingM));
  const extension: PathPoint[] = [];

  for (let i = 1; i <= steps; i++) {
    const t = i / steps;
    const t2 = t * t;
    const t3 = t2 * t;
    const h00 = 2 * t3 - 3 * t2 + 1;
    const h10 = t3 - 2 * t2 + t;
    const h01 = -2 * t3 + 3 * t2;
    const h11 = t3 - t2;

    extension.push({
      x: h00 * start.x + h10 * startTangentX + h01 * target.x + h11 * endTangentX,
      y: h00 * start.y + h10 * startTangentY + h01 * target.y + h11 * endTangentY,
    });
  }

  return extension;
}

/**
 * Shortest distance from `point` to the polyline through `points`.
 *
 * Used to tell the operator how far the robot is from a path before it is
 * sent: Nav2's controller prunes the path to the pose nearest the robot, and
 * refuses a path it cannot find itself on at all.
 */
export function distanceToPath(point: PathPoint, points: PathPoint[]): number {
  if (points.length === 0) return Infinity;
  if (points.length === 1) return Math.hypot(point.x - points[0].x, point.y - points[0].y);

  let closest = Infinity;
  for (let i = 1; i < points.length; i++) {
    closest = Math.min(closest, perpendicularDistance(point, points[i - 1], points[i]));
  }
  return closest;
}

/**
 * Give every point a heading pointing at the next one, which is the direction
 * the robot travels through it. The last pose keeps the heading of the one
 * before it -- there is nothing after it to aim at -- so the robot finishes
 * facing along the path instead of snapping to 0.
 */
export function toPoses(points: PathPoint[]): PathPose[] {
  if (points.length === 0) return [];
  if (points.length === 1) return [{ ...points[0], theta: 0 }];

  const poses: PathPose[] = points.map((point, i) => {
    if (i === points.length - 1) {
      return { ...point, theta: 0 }; // filled in below
    }
    const next = points[i + 1];
    return { ...point, theta: Math.atan2(next.y - point.y, next.x - point.x) };
  });

  poses[poses.length - 1].theta = poses[poses.length - 2].theta;
  return poses;
}

/**
 * Turn stored path points into the pose list for a FollowPath goal:
 * evenly re-sampled, each pose oriented along the direction of travel.
 */
export function buildFollowPathPoses(
  points: PathPoint[],
  spacingM: number = DEFAULT_PATH_SPACING_M
): PathPose[] {
  return toPoses(resamplePath(points, spacingM));
}
