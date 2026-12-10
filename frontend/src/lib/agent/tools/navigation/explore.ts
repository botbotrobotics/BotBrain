import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import {
  fetchOccupancyGrid,
  findFrontiers,
  knownFraction,
  hasLineOfSight,
} from '../../perception/map-grid';

const schema = z.object({
  time_budget_s: z
    .number()
    .min(30)
    .max(1800)
    .optional()
    .describe('Stop exploring after this many seconds. Default 300 (5 min).'),
  max_frontiers: z
    .number()
    .int()
    .min(1)
    .max(30)
    .optional()
    .describe('Max frontier goals to visit. Default 8.'),
});

/**
 * Frontier exploration: repeatedly navigate to the boundary between known
 * free space and unknown space, expanding the map autonomously. Yields on
 * watch events / user messages like patrol_coverage.
 */
export const explore: AgentToolDefinition<typeof schema> = {
  name: 'explore',
  category: 'navigation',
  description:
    'Autonomously explore UNMAPPED space: finds frontiers (edges between known free space and unknown space), drives to them, and repeats as the map grows. Use when the map is incomplete ("explore the office", "map the new wing") or when patrol_coverage reports too little free space. Runs locally, stops early on watch events or user messages, and reports how much the known map grew. The robot enters space it has not seen — keep anti-collision on.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { time_budget_s, max_frontiers }) => {
    if (!context.isOnline || !context.ros) {
      return encodeResult({ ok: false, code: 'offline', detail: 'Robot is not connected.' });
    }
    const pose0 = context.getCurrentPose();
    if (!pose0) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot is not localized on the map.',
      });
    }

    const deadline = Date.now() + (time_budget_s ?? 300) * 1000;
    const maxGoals = max_frontiers ?? 8;
    const signal = context.abortRef.current?.signal;
    const onAbort = () => context.cancelNavigation();
    signal?.addEventListener('abort', onAbort, { once: true });

    let startKnown: number | null = null;
    let endKnown: number | null = null;
    let visited = 0;
    let failed = 0;
    const blacklist: Array<{ x: number; y: number }> = [];

    try {
      for (let goalN = 0; goalN < maxGoals; goalN++) {
        if (Date.now() > deadline) break;
        if (signal?.aborted) {
          return encodeResult({
            ok: false,
            code: 'aborted',
            detail: `Exploration aborted after ${visited} frontier(s).`,
          });
        }
        if (context.hasPendingAgentEvents?.()) {
          return encodeResult({
            ok: true,
            message: `Exploration paused after ${visited} frontier(s) — an event or user message arrived. Read it and react; call explore again to continue.`,
            post_state: { reason: 'event', visited },
          });
        }

        const grid = await fetchOccupancyGrid(context.ros, '/map');
        if (!grid) {
          return encodeResult({
            ok: false,
            code: 'no_map',
            detail: 'Could not fetch the occupancy grid from /map.',
          });
        }
        if (startKnown === null) startKnown = knownFraction(grid);
        endKnown = knownFraction(grid);

        const pose = context.getCurrentPose() ?? pose0;
        const frontiers = findFrontiers(grid, pose, 0.45).filter(
          (f) => !blacklist.some((b) => Math.hypot(b.x - f.x, b.y - f.y) < 1.0)
        );
        if (frontiers.length === 0) {
          return encodeResult({
            ok: true,
            message: `Exploration complete — no reachable frontiers left. Known map: ${(endKnown * 100).toFixed(0)}% of grid (was ${((startKnown ?? endKnown) * 100).toFixed(0)}%), ${visited} frontier(s) visited.`,
            post_state: { visited, knownFraction: endKnown, done: true },
          });
        }

        const target = frontiers[0];
        context.onToolProgress?.(
          `frontier ${visited + failed + 1}: ${target.distanceM.toFixed(1)}m away — known map ${((endKnown ?? 0) * 100).toFixed(0)}%`
        );
        let ok = false;
        let nearMiss = false;
        try {
          const theta = Math.atan2(target.y - pose.y, target.x - pose.x);
          // Being near a frontier is enough — the lidar maps it from there —
          // but only with actual line of sight (not through a wall).
          const result = await context.navigateToPoint(target.x, target.y, theta, {
            arrivalRadiusM: 1.0,
            timeoutMs: 180_000,
            noProgressTimeoutMs: 45_000,
          });
          if (!result.success && typeof result.finalDistanceM === 'number' && result.finalDistanceM <= 1.8) {
            const here = context.getCurrentPose();
            nearMiss = !!here && hasLineOfSight(grid, here, target);
          }
          ok = result.success || nearMiss;
        } catch {
          ok = false;
        }
        if (ok) {
          visited++;
          // A near-miss still could not reach the goal — blacklist it so the
          // same frontier is not re-selected if the lidar failed to clear it.
          if (nearMiss) blacklist.push({ x: target.x, y: target.y });
        } else {
          failed++;
          blacklist.push({ x: target.x, y: target.y });
          if (failed >= 4) {
            return encodeResult({
              ok: visited > 0,
              message: `Exploration stopped — ${failed} frontier goals unreachable in a row. Visited ${visited}, known map now ${((endKnown ?? 0) * 100).toFixed(0)}%.`,
              post_state: { visited, failed, knownFraction: endKnown },
            } as any);
          }
        }
      }

      return encodeResult({
        ok: true,
        message: `Exploration budget reached: ${visited} frontier(s) visited, known map ${startKnown !== null && endKnown !== null ? `${(startKnown * 100).toFixed(0)}% → ${(endKnown * 100).toFixed(0)}%` : 'unchanged'}. Call explore again to continue.`,
        post_state: { visited, failed, knownFraction: endKnown },
      });
    } finally {
      signal?.removeEventListener('abort', onAbort);
    }
  },
};
