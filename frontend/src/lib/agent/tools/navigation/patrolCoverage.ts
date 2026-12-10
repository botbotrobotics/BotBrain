import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import {
  fetchOccupancyGrid,
  sampleCoverageWaypoints,
  hasLineOfSight,
} from '../../perception/map-grid';
import { checkGoalReachable } from '../../perception/path-check';

const schema = z.object({
  spacing_m: z
    .number()
    .min(1)
    .max(6)
    .optional()
    .describe('Distance between generated patrol waypoints. Default 2.5m.'),
  loops: z
    .number()
    .int()
    .min(1)
    .max(50)
    .optional()
    .describe('How many full laps to patrol. Default 1. Use with an armed watch for "keep patrolling until…" missions.'),
  max_waypoints: z
    .number()
    .int()
    .min(3)
    .max(60)
    .optional()
    .describe('Cap on waypoints per lap. Default 25.'),
  clearance_m: z
    .number()
    .min(0.3)
    .max(1.5)
    .optional()
    .describe('Minimum distance waypoints keep from walls/obstacles. Default 0.5m. Raise it if the robot struggles to reach waypoints near shelving or walls.'),
});

/** Waypoints are for area coverage — being near one counts as seeing it. */
const CLOSE_ENOUGH_M = 1.8;
/** Per-waypoint navigation cap; a doomed goal must not stall a whole patrol. */
const WAYPOINT_TIMEOUT_MS = 120_000;
const WAYPOINT_STALL_MS = 45_000;

/**
 * Autonomous coverage patrol: generates waypoints across ALL mapped free
 * space from the live occupancy grid (no saved routes/places needed) and
 * drives them. Yields immediately when a watch fires or the user speaks.
 */
export const patrolCoverage: AgentToolDefinition<typeof schema> = {
  name: 'patrol_coverage',
  category: 'navigation',
  description:
    'Patrol the ENTIRE mapped area autonomously — waypoints are generated from the live map to cover all reachable free space, no saved routes or places required. Waypoints keep clear of walls/obstacles, unreachable ones are skipped automatically (near-misses count as covered), and progress is reported live. Call it DIRECTLY — never inside run_subtask. Runs locally (no model calls per waypoint) and STOPS EARLY the moment an armed watch fires or the user sends a message, telling you where it stopped. For "keep patrolling until you see/hear X": arm_watch first, then patrol_coverage with loops set high. Battery-gated; check battery before long patrols and stop to report when it runs low.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { spacing_m, loops, max_waypoints, clearance_m }) => {
    if (!context.isOnline || !context.ros) {
      return encodeResult({ ok: false, code: 'offline', detail: 'Robot is not connected.' });
    }
    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot is not localized on the map.',
      });
    }

    const grid = await fetchOccupancyGrid(context.ros, '/map');
    if (!grid) {
      return encodeResult({
        ok: false,
        code: 'no_map',
        detail: 'Could not fetch the occupancy grid from /map.',
        suggestion: 'Make sure a map is loaded (map_server running), or use run_waypoint_route with a saved route.',
      });
    }

    const spacing = spacing_m ?? 2.5;
    const waypoints = sampleCoverageWaypoints(
      grid,
      pose,
      spacing,
      clearance_m ?? 0.5,
      max_waypoints ?? 25
    );
    if (waypoints.length < 2) {
      return encodeResult({
        ok: false,
        code: 'no_free_space',
        detail: 'The map has too little safe free space to generate a patrol.',
        suggestion: 'The map may be mostly unknown — run explore first to map the area.',
      });
    }

    const totalLoops = loops ?? 1;
    const signal = context.abortRef.current?.signal;
    const onAbort = () => context.cancelNavigation();
    signal?.addEventListener('abort', onAbort, { once: true });

    // Coverage semantics: getting near a waypoint counts — the point exists
    // to be SEEN from, not touched. Arrival radius scales with spacing.
    const arrivalRadiusM = Math.max(1.0, spacing * 0.4);
    let pathValidService = context.perceptionTopics?.isPathValidService;

    let visited = 0;
    let missed = 0;
    let skippedUnreachable = 0;
    try {
      for (let lap = 1; lap <= totalLoops; lap++) {
        for (let i = 0; i < waypoints.length; i++) {
          if (signal?.aborted) {
            return encodeResult({
              ok: false,
              code: 'aborted',
              detail: `Patrol aborted at lap ${lap}, waypoint ${i + 1}/${waypoints.length} (${visited} visited).`,
            });
          }
          if (context.hasPendingAgentEvents?.()) {
            return encodeResult({
              ok: true,
              message: `Patrol paused at lap ${lap}, waypoint ${i + 1}/${waypoints.length} — an event or user message arrived (${visited} waypoints visited so far). Read it and react; call patrol_coverage again to resume.`,
              post_state: { reason: 'event', lap, waypoint: i + 1, visited },
            });
          }
          let wp = waypoints[i];
          context.onToolProgress?.(
            totalLoops > 1
              ? `lap ${lap}/${totalLoops} — waypoint ${i + 1}/${waypoints.length} (${visited} visited)`
              : `waypoint ${i + 1}/${waypoints.length} (${visited} visited)`
          );

          // Pre-validate against the live Nav2 costmap: a goal inside the
          // inflation layer is skipped INSTANTLY (or pulled back to the last
          // valid spot) instead of stalling navigation for minutes.
          if (pathValidService && context.ros) {
            const here = context.getCurrentPose();
            if (here) {
              const check = await checkGoalReachable(
                context.ros,
                pathValidService,
                here,
                { x: wp.x, y: wp.y, theta: wp.theta }
              );
              if (check.ok && check.unavailable) {
                // Service missing/hung — don't pay 3s per waypoint for the
                // rest of the patrol.
                pathValidService = undefined;
              } else if (!check.ok) {
                skippedUnreachable++;
                const unreachable = missed + skippedUnreachable;
                if (unreachable >= 5 && unreachable > visited) {
                  return encodeResult({
                    ok: false,
                    code: 'patrol_failing',
                    detail: `Too many unreachable waypoints (${missed} failed navigation, ${skippedUnreachable} rejected by the costmap vs ${visited} visited).`,
                    suggestion: 'Check localization and the map; try go_to_place to a known spot to re-anchor, then retry. If waypoints hug walls/shelving, retry with a larger clearance_m.',
                  });
                }
                continue;
              } else if (check.adjusted) {
                // A pull-back beyond the arrival radius means the valid spot
                // no longer covers this waypoint's area (typically the near
                // side of an intervening shelf) — skip rather than hug it.
                const pullbackM = Math.hypot(check.goal.x - wp.x, check.goal.y - wp.y);
                if (pullbackM > arrivalRadiusM) {
                  skippedUnreachable++;
                  continue;
                }
                wp = { ...wp, ...check.goal };
              }
            }
          }

          let ok = false;
          try {
            const result = await context.navigateToPoint(wp.x, wp.y, wp.theta, {
              arrivalRadiusM,
              timeoutMs: WAYPOINT_TIMEOUT_MS,
              noProgressTimeoutMs: WAYPOINT_STALL_MS,
            });
            ok = result.success;
            // A near-miss covers the area ONLY if the robot can actually see
            // the waypoint from where it stopped — straight-line distance
            // through a shelf is not coverage.
            if (
              !ok &&
              typeof result.finalDistanceM === 'number' &&
              result.finalDistanceM <= CLOSE_ENOUGH_M
            ) {
              const here = context.getCurrentPose();
              ok = !!here && hasLineOfSight(grid, here, wp);
            }
          } catch {
            ok = false;
          }
          if (ok) visited++;
          else missed++;
          // A couple of unreachable points is normal (furniture moved);
          // many means the map/localization is off.
          const unreachable = missed + skippedUnreachable;
          if (unreachable >= 5 && unreachable > visited) {
            return encodeResult({
              ok: false,
              code: 'patrol_failing',
              detail: `Too many unreachable waypoints (${missed} failed navigation, ${skippedUnreachable} rejected by the costmap vs ${visited} visited).`,
              suggestion: 'Check localization and the map; try go_to_place to a known spot to re-anchor, then retry. If waypoints hug walls/shelving, retry with a larger clearance_m.',
            });
          }
        }
      }
      if (visited === 0 && skippedUnreachable > 0) {
        return encodeResult({
          ok: false,
          code: 'patrol_failing',
          detail: `No waypoints visited — all ${skippedUnreachable + missed} were skipped (${skippedUnreachable} rejected up-front by the costmap check). The robot never moved.`,
          suggestion: 'The costmap is likely stale or localization is off — check localization, reload the map, or retry with a larger clearance_m.',
        });
      }
      const skippedNote = [
        missed ? `${missed} unreachable (skipped)` : '',
        skippedUnreachable ? `${skippedUnreachable} skipped up-front (inside obstacles on the costmap)` : '',
      ]
        .filter(Boolean)
        .join(', ');
      return encodeResult({
        ok: true,
        message: `Patrol complete: ${totalLoops} lap(s), ${visited} waypoints visited${skippedNote ? `, ${skippedNote}` : ''}. No watch fired.`,
        post_state: { visited, missed, skippedUnreachable, loops: totalLoops },
      });
    } finally {
      signal?.removeEventListener('abort', onAbort);
    }
  },
};
