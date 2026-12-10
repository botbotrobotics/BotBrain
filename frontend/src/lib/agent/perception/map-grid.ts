/**
 * Occupancy-grid utilities for autonomous navigation: coverage-waypoint
 * generation over mapped free space, and frontier detection for exploration.
 *
 * Grid conventions (nav_msgs/OccupancyGrid): data[y*width + x]; -1 unknown,
 * 0 free, 100 occupied. World position of a cell center:
 *   wx = origin.x + (x + 0.5) * resolution
 */

import type * as ROSLIB from 'roslib';
import { readTopicOnce } from './read-topic-once';

export interface MapGrid {
  width: number;
  height: number;
  resolution: number; // m/cell
  originX: number;
  originY: number;
  data: Int8Array;
}

export async function fetchOccupancyGrid(
  ros: ROSLIB.Ros,
  topic = '/map',
  timeoutMs = 8000
): Promise<MapGrid | null> {
  const msg: any = await readTopicOnce(ros, topic, {
    messageType: 'nav_msgs/OccupancyGrid',
    timeoutMs,
  });
  if (!msg?.info || !msg?.data) return null;
  return {
    width: msg.info.width,
    height: msg.info.height,
    resolution: msg.info.resolution,
    originX: msg.info.origin?.position?.x ?? 0,
    originY: msg.info.origin?.position?.y ?? 0,
    data: Int8Array.from(msg.data as number[]),
  };
}

export function cellToWorld(g: MapGrid, cx: number, cy: number): { x: number; y: number } {
  return {
    x: g.originX + (cx + 0.5) * g.resolution,
    y: g.originY + (cy + 0.5) * g.resolution,
  };
}

export function worldToCell(g: MapGrid, x: number, y: number): { cx: number; cy: number } {
  return {
    cx: Math.floor((x - g.originX) / g.resolution),
    cy: Math.floor((y - g.originY) / g.resolution),
  };
}

/**
 * Chebyshev distance (in CELLS) from every free cell to the nearest
 * non-free cell (occupied, unknown, or map border). Two-pass chamfer
 * transform, O(width*height). Non-free cells get 0.
 */
export function clearanceField(g: MapGrid): Float32Array {
  const { width, height, data } = g;
  const INF = width + height + 1;
  const dist = new Float32Array(width * height);
  for (let i = 0; i < dist.length; i++) {
    dist[i] = data[i] === 0 ? INF : 0;
  }
  // Forward pass (top-left → bottom-right): up, left, up-left, up-right.
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const i = y * width + x;
      if (dist[i] === 0) continue;
      // Map borders count as obstacles (matches the old erosion semantics).
      let d = x === 0 || y === 0 || x === width - 1 || y === height - 1 ? 1 : dist[i];
      if (x > 0) d = Math.min(d, dist[i - 1] + 1);
      if (y > 0) {
        d = Math.min(d, dist[i - width] + 1);
        if (x > 0) d = Math.min(d, dist[i - width - 1] + 1);
        if (x < width - 1) d = Math.min(d, dist[i - width + 1] + 1);
      }
      dist[i] = d;
    }
  }
  // Backward pass: down, right, down-left, down-right.
  for (let y = height - 1; y >= 0; y--) {
    for (let x = width - 1; x >= 0; x--) {
      const i = y * width + x;
      if (dist[i] === 0) continue;
      let d = dist[i];
      if (x < width - 1) d = Math.min(d, dist[i + 1] + 1);
      if (y < height - 1) {
        d = Math.min(d, dist[i + width] + 1);
        if (x < width - 1) d = Math.min(d, dist[i + width + 1] + 1);
        if (x > 0) d = Math.min(d, dist[i + width - 1] + 1);
      }
      dist[i] = d;
    }
  }
  return dist;
}

/**
 * Boolean mask of cells that are free AND at least `clearanceM` away from any
 * occupied or unknown cell — i.e. safe standing spots for the robot.
 */
export function safeFreeMask(g: MapGrid, clearanceM = 0.35): Uint8Array {
  const field = clearanceField(g);
  const rCells = Math.max(1, Math.ceil(clearanceM / g.resolution));
  const mask = new Uint8Array(field.length);
  for (let i = 0; i < field.length; i++) {
    // field > rCells means every cell within Chebyshev radius rCells is free.
    if (field[i] > rCells) mask[i] = 1;
  }
  return mask;
}

/**
 * Sample waypoints covering all safe free space at ~spacingM intervals and
 * order them greedy-nearest-neighbor from the start pose. "Patrol the office"
 * with zero saved routes.
 */
export function sampleCoverageWaypoints(
  g: MapGrid,
  start: { x: number; y: number },
  spacingM = 2.0,
  clearanceM = 0.35,
  maxPoints = 60
): Array<{ x: number; y: number; theta: number }> {
  const field = clearanceField(g);
  const minCells = Math.max(1, Math.ceil(clearanceM / g.resolution));
  const step = Math.max(1, Math.round(spacingM / g.resolution));
  // Cap the clearance score a fixed ~0.5m band above the safety margin so
  // cells comfortably past the margin tie and the closest-to-block-center
  // wins — otherwise waypoints drift toward the medial axis and bunch up.
  const capCells = minCells + Math.max(2, Math.round(0.5 / g.resolution));
  // Absolute floor for the narrow-aisle fallback tier.
  const floorCells = Math.min(minCells, Math.max(1, Math.ceil(0.3 / g.resolution)));
  const points: Array<{ x: number; y: number }> = [];
  const seen = new Set<number>();
  // Offset sampling to cell-block centers so points sit inside open areas.
  for (let y = Math.floor(step / 2); y < g.height; y += step) {
    for (let x = Math.floor(step / 2); x < g.width; x += step) {
      // Snap each sample to the highest-clearance cell in its block (capped,
      // ties toward the block center). A nearest-safe-cell snap kept planting
      // waypoints right at the clearance margin along walls, where Nav2's
      // inflation radius rejects the goal — push them into open space instead.
      // Blocks with no margin-clearing cell fall back to their center-most
      // cell above a hard 0.3m floor so narrow aisles still get covered.
      let best: { cx: number; cy: number } | null = null;
      let bestClear = 0;
      let bestD = Infinity;
      let fallback: { cx: number; cy: number } | null = null;
      let fallbackClear = 0;
      const half = Math.floor(step / 2);
      for (let dy = -half; dy <= half; dy++) {
        for (let dx = -half; dx <= half; dx++) {
          const xx = x + dx;
          const yy = y + dy;
          if (xx < 0 || xx >= g.width || yy < 0 || yy >= g.height) continue;
          const clear = field[yy * g.width + xx];
          if (clear <= floorCells) continue;
          if (clear <= minCells) {
            if (clear > fallbackClear) {
              fallbackClear = clear;
              fallback = { cx: xx, cy: yy };
            }
            continue;
          }
          const score = Math.min(clear, capCells);
          const d = dx * dx + dy * dy;
          if (score > bestClear || (score === bestClear && d < bestD)) {
            bestClear = score;
            bestD = d;
            best = { cx: xx, cy: yy };
          }
        }
      }
      if (!best) best = fallback;
      if (best) {
        // Adjacent block windows share an edge column/row — dedupe.
        const key = best.cy * g.width + best.cx;
        if (!seen.has(key)) {
          seen.add(key);
          points.push(cellToWorld(g, best.cx, best.cy));
        }
      }
    }
  }

  // Greedy nearest-neighbor ordering from the robot's position. Cap the
  // candidate pool with an even stride so big maps keep whole-map coverage
  // instead of a low-y strip.
  const ordered: Array<{ x: number; y: number; theta: number }> = [];
  let cur = { x: start.x, y: start.y };
  const CANDIDATE_CAP = 500;
  const stride = Math.max(1, Math.ceil(points.length / CANDIDATE_CAP));
  const remaining = stride === 1 ? points.slice() : points.filter((_, i) => i % stride === 0);
  while (remaining.length > 0 && ordered.length < maxPoints) {
    let bi = 0;
    let bd = Infinity;
    for (let i = 0; i < remaining.length; i++) {
      const d = (remaining[i].x - cur.x) ** 2 + (remaining[i].y - cur.y) ** 2;
      if (d < bd) {
        bd = d;
        bi = i;
      }
    }
    const next = remaining.splice(bi, 1)[0];
    ordered.push({
      x: next.x,
      y: next.y,
      theta: Math.atan2(next.y - cur.y, next.x - cur.x),
    });
    cur = next;
  }
  return ordered;
}

export interface FrontierCluster {
  /** World-frame centroid, pulled back into known free space. */
  x: number;
  y: number;
  /** Number of frontier cells in the cluster (bigger = more unknown behind it). */
  size: number;
  distanceM: number;
}

/**
 * Frontier cells = free cells adjacent (4-neighborhood) to unknown cells.
 * Clustered by 8-neighbor flood fill; returns cluster centroids snapped to
 * the nearest safe free cell, sorted by (size / distance) desirability.
 */
export function findFrontiers(
  g: MapGrid,
  from: { x: number; y: number },
  clearanceM = 0.35,
  minClusterCells = 6
): FrontierCluster[] {
  const { width, height, data } = g;
  const isFree = (x: number, y: number) =>
    x >= 0 && x < width && y >= 0 && y < height && data[y * width + x] === 0;
  const isUnknown = (x: number, y: number) =>
    x >= 0 && x < width && y >= 0 && y < height && data[y * width + x] === -1;

  const frontier = new Uint8Array(width * height);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      if (!isFree(x, y)) continue;
      if (isUnknown(x + 1, y) || isUnknown(x - 1, y) || isUnknown(x, y + 1) || isUnknown(x, y - 1)) {
        frontier[y * width + x] = 1;
      }
    }
  }

  const mask = safeFreeMask(g, clearanceM);
  const visited = new Uint8Array(width * height);
  const clusters: FrontierCluster[] = [];
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const idx = y * width + x;
      if (!frontier[idx] || visited[idx]) continue;
      // Flood fill this cluster.
      const stack = [idx];
      visited[idx] = 1;
      let sx = 0;
      let sy = 0;
      let n = 0;
      while (stack.length) {
        const i = stack.pop()!;
        const ix = i % width;
        const iy = Math.floor(i / width);
        sx += ix;
        sy += iy;
        n++;
        for (let dy = -1; dy <= 1; dy++) {
          for (let dx = -1; dx <= 1; dx++) {
            const jx = ix + dx;
            const jy = iy + dy;
            if (jx < 0 || jx >= width || jy < 0 || jy >= height) continue;
            const j = jy * width + jx;
            if (frontier[j] && !visited[j]) {
              visited[j] = 1;
              stack.push(j);
            }
          }
        }
      }
      if (n < minClusterCells) continue;
      const ccx = Math.round(sx / n);
      const ccy = Math.round(sy / n);
      // Snap the centroid to the nearest SAFE free cell within a small radius
      // so the goal is standable, not on the unknown boundary itself.
      let goal: { cx: number; cy: number } | null = null;
      outer: for (let r = 0; r <= Math.ceil(0.8 / g.resolution); r++) {
        for (let dy = -r; dy <= r; dy++) {
          for (let dx = -r; dx <= r; dx++) {
            const xx = ccx + dx;
            const yy = ccy + dy;
            if (xx < 0 || xx >= width || yy < 0 || yy >= height) continue;
            if (mask[yy * width + xx]) {
              goal = { cx: xx, cy: yy };
              break outer;
            }
          }
        }
      }
      if (!goal) continue;
      const w = cellToWorld(g, goal.cx, goal.cy);
      clusters.push({
        x: w.x,
        y: w.y,
        size: n,
        distanceM: Math.hypot(w.x - from.x, w.y - from.y),
      });
    }
  }

  clusters.sort(
    (a, b) => b.size / Math.max(1, b.distanceM) - a.size / Math.max(1, a.distanceM)
  );
  return clusters;
}

/**
 * True when the straight segment a→b crosses only known-free cells.
 * Used to gate "close enough counts as covered" — a waypoint 1.5m away
 * through a shelf is NOT covered.
 */
export function hasLineOfSight(
  g: MapGrid,
  a: { x: number; y: number },
  b: { x: number; y: number }
): boolean {
  const steps = Math.max(2, Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / g.resolution));
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const { cx, cy } = worldToCell(g, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    if (cx < 0 || cx >= g.width || cy < 0 || cy >= g.height) return false;
    if (g.data[cy * g.width + cx] !== 0) return false; // occupied or unknown
  }
  return true;
}

/** Fraction of the grid that is known (free or occupied). */
export function knownFraction(g: MapGrid): number {
  let known = 0;
  for (let i = 0; i < g.data.length; i++) if (g.data[i] !== -1) known++;
  return known / g.data.length;
}
