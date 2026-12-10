import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { placesService } from '@/services/places';

const schema = z.object({
  name: z
    .string()
    .min(1)
    .max(60)
    .describe('Name for this place (e.g. "kitchen", "server room door", "charging corner").'),
  description: z
    .string()
    .optional()
    .describe('Optional short description of what is here.'),
});

/**
 * Save the robot's current pose as a named place — lets the agent build its
 * own semantic map during exploration so later missions can say "go to the
 * kitchen" with zero manual setup.
 */
export const labelPlace: AgentToolDefinition<typeof schema> = {
  name: 'label_place',
  category: 'navigation',
  description:
    'Save the robot\'s CURRENT position as a named place (usable later with go_to_place). Use while exploring or when the user names a location ("this is the kitchen") — label rooms and key spots as you discover them so future missions can navigate semantically. Check [state] places first to avoid duplicate names.',
  schema,
  readOnly: true,
  handler: async (context, { name, description }) => {
    const pose = context.getCurrentPose();
    if (!pose) {
      return encodeResult({
        ok: false,
        code: 'not_localized',
        detail: 'Robot pose unknown — cannot label this place.',
      });
    }
    const existing = context.places.find(
      (p) => p.name.toLowerCase() === name.toLowerCase()
    );
    if (existing) {
      return encodeResult({
        ok: false,
        code: 'duplicate_name',
        detail: `A place named "${existing.name}" already exists at (${existing.x.toFixed(1)}, ${existing.y.toFixed(1)}).`,
        suggestion: 'Use a different name, or navigate with the existing place.',
      });
    }
    try {
      const place = await placesService.createPlace({
        name,
        x: pose.x,
        y: pose.y,
        theta: pose.theta,
        ...(description ? { description } : {}),
      } as any);
      return encodeResult({
        ok: true,
        message: `Saved place "${place.name}" at (${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}). It will appear in [state] places on the next turn and works with go_to_place.`,
        post_state: { place: { name: place.name, x: pose.x, y: pose.y, theta: pose.theta } },
      });
    } catch (err: any) {
      return encodeResult({
        ok: false,
        code: 'save_failed',
        detail: err?.message || 'Could not save the place.',
      });
    }
  },
};
