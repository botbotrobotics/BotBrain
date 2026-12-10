import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import type { AgentToolContext } from '../shared/context';
import { encodeResult } from '../shared/result';
import { getConfig } from '@/utils/config';
import {
  groundPointFromER,
  describeMethod,
  type GroundedPoint,
} from '../../perception/ground-point';

const schema = z.object({
  description: z
    .string()
    .describe('What to find (e.g. "the fire extinguisher", "a red cone", "the blue backpack").'),
  max_vantage_points: z
    .number()
    .int()
    .min(0)
    .max(5)
    .optional()
    .describe('How many other locations (memories/saved places) to drive to and sweep if the in-place sweep fails. Default 2.'),
  use_memory: z
    .boolean()
    .optional()
    .describe('Check spatial memory for the object first. Default true.'),
});

const SWEEP_STEP_DEG = 60;

async function turnTo(
  context: AgentToolContext,
  theta: number
): Promise<boolean> {
  const pose = context.getCurrentPose();
  if (!pose) return false;
  try {
    const result = await context.navigateToPoint(pose.x, pose.y, theta);
    return result.success;
  } catch {
    return false;
  }
}

/** One perception check at the current heading: front + back cameras. */
async function checkHere(
  context: AgentToolContext,
  description: string,
  signal: AbortSignal | undefined,
  checkBack: boolean
): Promise<GroundedPoint | null> {
  const front = await groundPointFromER(context, description, {
    side: 'front',
    signal,
  }).catch(() => null);
  if (front) return front;
  if (checkBack && context.getBackCameraFrame?.()) {
    const back = await groundPointFromER(context, description, {
      side: 'back',
      signal,
    }).catch(() => null);
    if (back) return back;
  }
  return null;
}

async function saveFoundToMemory(
  context: AgentToolContext,
  description: string,
  found: GroundedPoint
): Promise<void> {
  const service = context.spatialMemoryService;
  if (!service || !found.map) return;
  try {
    const frame =
      found.cameraSide === 'back'
        ? context.getBackCameraFrame?.()
        : context.getFrontCameraFrame();
    const sessionId = `search-${Date.now()}`;
    const imagePath = frame
      ? (await service.uploadImage(
          frame.base64,
          frame.mimeType,
          context.robotId || 'unknown',
          sessionId
        )) || ''
      : '';
    const pose = context.getCurrentPose();
    await service.saveMemory({
      imagePath,
      description: `Found ${found.label} at map (${found.map.x.toFixed(2)}, ${found.map.y.toFixed(2)}) while searching for "${description}"`,
      objects: [
        {
          name: found.label,
          estimated_distance_m: found.distanceM,
        } as any,
      ],
      pose,
      tags: [found.label, 'search_found'],
      robotId: context.robotId || 'unknown',
      sessionId,
      metadata: {
        map: found.map,
        groundingMethod: found.method,
      },
    });
  } catch {
    // Memory save is best-effort — never fail the search over it.
  }
}

function foundResult(
  context: AgentToolContext,
  description: string,
  found: GroundedPoint,
  where: string
) {
  const mapStr = found.map
    ? `map (${found.map.x.toFixed(2)}, ${found.map.y.toFixed(2)})`
    : 'map position unknown';
  return encodeResult({
    ok: true,
    message: `Found "${found.label}" ${where} — ${found.distanceM.toFixed(1)}m away (${describeMethod(found.method)}), ${mapStr}, seen on the ${found.cameraSide} camera.
>>> BEST ACTION: ${found.map ? `go_to_visual({description: "${found.label}"}) after facing it, or navigate to the map coordinates directly` : `face_object then go_to_visual({description: "${found.label}"})`}. Location saved to memory.`,
    post_state: {
      found: true,
      label: found.label,
      map: found.map,
      distanceM: found.distanceM,
      bearingRad: found.bearingRad,
      camera: found.cameraSide,
      groundingMethod: found.method,
    },
  });
}

export const searchForObject: AgentToolDefinition<typeof schema> = {
  name: 'search_for_object',
  category: 'search',
  description:
    'Systematically search for an object the robot cannot currently see: checks spatial memory, sweeps 360° in place using the front AND back cameras, then drives to up to N vantage points (recalled memories / saved places) and sweeps again. Returns the found object\'s precise map coordinates and saves the location to memory. SLOW (30s–3min) — before using it, try point_at or see (including camera="back") first; if the user says roughly where the object is, prefer go_to_place + point_at. If the search fails, report which areas were covered and ask the user for a hint rather than repeating it.',
  schema,
  requiresBatterySafe: true,
  handler: async (context, { description, max_vantage_points, use_memory }) => {
    if (!context.isOnline) {
      return encodeResult({ ok: false, code: 'offline', detail: 'Robot is not connected.' });
    }
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'search_for_object needs a Gemini API key.',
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
    const signal = context.abortRef.current?.signal;
    const covered: string[] = [];

    // Stage 1 — spatial memory recall → vantage candidates.
    const vantagePoints: Array<{ x: number; y: number; theta: number; label: string }> = [];
    if (use_memory !== false && context.spatialMemoryService) {
      const openaiKey = getConfig('openaiApiKey');
      if (openaiKey) {
        try {
          const hits = await context.spatialMemoryService.searchMemories(
            description,
            openaiKey,
            { limit: 3 }
          );
          for (const m of hits) {
            if (m.pose_x != null && m.pose_y != null) {
              vantagePoints.push({
                x: m.pose_x,
                y: m.pose_y,
                theta: m.pose_theta ?? 0,
                label: `memory: ${(m.description || '').slice(0, 60)}`,
              });
            }
          }
          if (hits.length > 0) covered.push(`memory recall (${hits.length} hits)`);
        } catch {
          // memory recall is best-effort
        }
      }
    }

    // Stage 2 — in-place sweep. Heading 0 covers front+back (~140°); then
    // rotate in 60° steps to fill the rest with the front camera.
    const hasBack = Boolean(context.getBackCameraFrame?.());
    const first = await checkHere(context, description, signal, true);
    if (first) {
      await saveFoundToMemory(context, description, first);
      return foundResult(context, description, first, 'from the current position');
    }
    covered.push('current heading (front+back)');

    const sweepHeadings = hasBack ? [60, 120, -60] : [60, 120, 180, -120, -60];
    for (const deg of sweepHeadings) {
      if (signal?.aborted) {
        return encodeResult({
          ok: false,
          code: 'aborted',
          detail: `Search aborted. Covered so far: ${covered.join('; ')}.`,
        });
      }
      const ok = await turnTo(context, pose0.theta + (deg * Math.PI) / 180);
      if (!ok) continue;
      const hit = await checkHere(context, description, signal, false);
      if (hit) {
        await saveFoundToMemory(context, description, hit);
        return foundResult(context, description, hit, `after rotating ${deg}°`);
      }
      covered.push(`heading ${deg > 0 ? '+' : ''}${deg}°`);
    }

    // Stage 3 — vantage points: memory hits first, then saved places.
    const maxVantage = max_vantage_points ?? 2;
    if (maxVantage > 0) {
      for (const place of context.places) {
        if (vantagePoints.length >= maxVantage + 2) break;
        vantagePoints.push({
          x: place.x,
          y: place.y,
          theta: place.theta,
          label: `place: ${place.name}`,
        });
      }
      let visited = 0;
      for (const vp of vantagePoints) {
        if (visited >= maxVantage) break;
        if (signal?.aborted) {
          return encodeResult({
            ok: false,
            code: 'aborted',
            detail: `Search aborted. Covered: ${covered.join('; ')}.`,
          });
        }
        // Skip vantage points we're already standing at.
        const here = context.getCurrentPose();
        if (here && Math.hypot(vp.x - here.x, vp.y - here.y) < 1.0) continue;
        visited++;
        let nav;
        try {
          nav = await context.navigateToPoint(vp.x, vp.y, vp.theta);
        } catch {
          nav = { success: false };
        }
        if (!nav.success) {
          covered.push(`${vp.label} (unreachable)`);
          continue;
        }
        const posev = context.getCurrentPose() ?? vp;
        const hit0 = await checkHere(context, description, signal, true);
        if (hit0) {
          await saveFoundToMemory(context, description, hit0);
          return foundResult(context, description, hit0, `at ${vp.label}`);
        }
        for (const deg of hasBack ? [90, -90] : [90, 180, -90]) {
          if (signal?.aborted) break;
          const ok = await turnTo(context, posev.theta + (deg * Math.PI) / 180);
          if (!ok) continue;
          const hit = await checkHere(context, description, signal, false);
          if (hit) {
            await saveFoundToMemory(context, description, hit);
            return foundResult(context, description, hit, `at ${vp.label}`);
          }
        }
        covered.push(vp.label);
      }
    }

    return encodeResult({
      ok: false,
      code: 'not_found',
      detail: `Could not find "${description}". Areas covered: ${covered.join('; ')}.`,
      suggestion:
        'Ask the user where the object roughly is, or whether to search more vantage points (increase max_vantage_points).',
    });
  },
};
