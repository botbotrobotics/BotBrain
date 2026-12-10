import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  route_name: z
    .string()
    .describe(
      'Name of the route to run. Pick from [state].waypoint_routes.'
    ),
});

export const runWaypointRoute: AgentToolDefinition<typeof schema> = {
  name: 'run_waypoint_route',
  category: 'waypoints',
  description:
    'Run a saved waypoint mission by name. Use for "run the patrol", "do the greet route". Route names are listed in [state].waypoint_routes — pick exactly from there.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { route_name }) => {
    if (!context.isOnline) {
      return encodeResult({
        ok: false,
        code: 'offline',
        detail: 'Robot is not connected.',
      });
    }
    try {
      const routes = await context.getWaypointRoutes();
      const route = routes.find(
        (r) => r.name.toLowerCase() === route_name.toLowerCase()
      );
      if (!route) {
        const available = routes.map((r) => r.name).join(', ') || 'none';
        return encodeResult({
          ok: false,
          code: 'route_not_found',
          detail: `Route "${route_name}" not found.`,
          suggestion: `Pick one of: ${available}.`,
        });
      }
      if (route.waypoints.length === 0) {
        return encodeResult({
          ok: false,
          code: 'route_empty',
          detail: `Route "${route.name}" has no waypoints.`,
        });
      }

      const waypoints = route.waypoints.map((wp) => ({
        x: wp.x,
        y: wp.y,
        theta: wp.theta ?? 0,
      }));

      const onAbort = () => context.cancelNavigation();
      const signal = context.abortRef.current?.signal;
      signal?.addEventListener('abort', onAbort, { once: true });

      try {
        const result = await context.navigateWaypoints(waypoints);
        if (result.success) {
          return encodeResult({
            ok: true,
            message: `Completed route "${route.name}" (${waypoints.length} waypoints).`,
          });
        }
        const errorMsg = result.error?.message || 'unknown error';
        const low = errorMsg.toLowerCase();
        if (low.includes('cancel') || low.includes('timed out')) {
          return encodeResult({
            ok: false,
            code: 'route_cancelled_or_timeout',
            detail: `Route "${route.name}" was cancelled or timed out.`,
          });
        }
        const missed = result.missedWaypoints.length;
        return encodeResult({
          ok: false,
          code: 'route_failed',
          detail: `${errorMsg}${missed > 0 ? ` (missed ${missed} waypoint(s))` : ''}`,
          suggestion:
            'Check for obstacles along the route; retry once, or ask the user.',
        });
      } finally {
        signal?.removeEventListener('abort', onAbort);
      }
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'route_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
