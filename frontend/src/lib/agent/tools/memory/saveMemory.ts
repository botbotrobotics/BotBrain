import { z } from 'zod';
import { v4 as uuidv4 } from 'uuid';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';
import { callER, parseJsonish } from '../vision/gemini-er-call';
import { getConfig } from '@/utils/config';
import { spatialMemoryService } from '@/services/spatial-memory';

const ANALYSIS_PROMPT = `You are a spatial memory system for a robot. Analyze this camera image EXHAUSTIVELY. List EVERY visible object, person, robot, furniture, device, sign, decoration, and structural element.

Respond ONLY with valid JSON (no markdown fences):
{
  "description": "<3-4 sentence DETAILED scene description. Mention ALL major objects, their colors, approximate distances, spatial arrangement, floor/wall materials, and any text/signs visible.>",
  "objects": [
    {
      "name": "<specific name: 'humanoid robot', 'red office chair', 'wooden desk', NOT generic 'object'>",
      "color": "<primary color>",
      "position": "far-left|left|center-left|center|center-right|right|far-right",
      "size": "small|medium|large",
      "relations": ["near X", "next to Y", "against wall"]
    }
  ],
  "tags": ["<include object names, colors, room type, distinctive features>"],
  "zone_guess": "kitchen|hallway|office|living_room|bedroom|bathroom|garage|outdoor|lobby|corridor|workshop|lab|warehouse|meeting_room|reception|null",
  "lighting": "bright|dim|dark|natural|artificial|mixed",
  "spatial_layout": "open|narrow|cluttered|sparse"
}

CRITICAL RULES:
1. List at minimum 5 objects. Include floors, walls, doors, windows, ceiling fixtures.
2. Be SPECIFIC — "Unitree Go2 quadruped robot" not "robot", "blue ergonomic office chair" not "chair".
3. relations MUST reference UNIQUE nearby landmarks that help distinguish THIS location from similar ones.
4. tags MUST include distinctive features: visible text, brand names, unique colors, unusual items.`;

const schema = z.object({
  description: z
    .string()
    .optional()
    .describe('Optional user-provided description (overrides AI-generated one)'),
  tags: z
    .array(z.string())
    .optional()
    .describe('Optional tags to add to the memory'),
  zone_label: z
    .string()
    .optional()
    .describe('Optional zone/area label: "kitchen", "meeting room", etc.'),
});

export const saveMemory: AgentToolDefinition<typeof schema> = {
  name: 'save_memory',
  category: 'memory',
  description:
    'Capture the current front-camera view and save it to persistent spatial memory with AI-generated description, object detection, and vector embedding. Optionally override description/tags/zone.',
  schema,
  readOnly: false,
  handler: async (context, { description, tags, zone_label }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'requires_gemini',
        detail: 'Gemini API key required for image analysis.',
        suggestion: 'Configure a Google AI Studio key in Settings.',
      });
    }

    const frame = context.getFrontCameraFrame();
    if (!frame) {
      return encodeResult({
        ok: false,
        code: 'no_camera',
        detail: 'No front-camera frame available.',
      });
    }

    const pose = context.getCurrentPose();
    const robotId = context.robotId || 'unknown';
    // Not crypto.randomUUID: undefined outside a secure context, and this runs in
    // the browser over plain HTTP on the robot's LAN address.
    const sessionId = uuidv4();

    // 1. Upload image
    const imagePath = await spatialMemoryService.uploadImage(
      frame.base64,
      frame.mimeType,
      robotId,
      sessionId
    );
    if (!imagePath) {
      return encodeResult({
        ok: false,
        code: 'upload_failed',
        detail: 'Failed to upload image to storage.',
        suggestion: 'Retry once.',
      });
    }

    // 2. Analyze with Gemini ER
    let aiDescription = '';
    let aiObjects: any[] = [];
    let aiTags: string[] = [];
    let aiZone: string | null = null;
    let metadata: Record<string, unknown> = {};

    try {
      const { text } = await callER(context, ANALYSIS_PROMPT, frame, {
        thinkingLevel: 'minimal',
        signal: context.abortRef.current?.signal,
      });
      const parsed = parseJsonish<any>(text);
      if (parsed) {
        aiDescription = parsed.description || '';
        aiObjects = parsed.objects || [];
        aiTags = parsed.tags || [];
        aiZone = parsed.zone_guess || null;
        metadata = {
          lighting: parsed.lighting,
          spatial_layout: parsed.spatial_layout,
        };
      }
    } catch (err: any) {
      // Analysis failed but we can still save with user-provided data
      console.warn('[save_memory] Gemini analysis failed:', err?.message);
    }

    // Apply user overrides
    const finalDescription = description || aiDescription || 'No description available';
    const finalTags = tags && tags.length > 0 ? [...new Set([...aiTags, ...tags])] : aiTags;
    const finalZone = zone_label || aiZone;

    // 3. Generate embedding
    const openaiKey = getConfig('openaiApiKey');
    let embedding: number[] | null = null;
    if (openaiKey) {
      const embeddingText = spatialMemoryService.buildEmbeddingText(
        finalDescription,
        finalTags,
        aiObjects,
        finalZone
      );
      embedding = await spatialMemoryService.generateEmbedding(embeddingText, openaiKey);
    }

    // 4. Save
    const row = await spatialMemoryService.saveMemory({
      imagePath,
      description: finalDescription,
      objects: aiObjects,
      pose,
      tags: finalTags,
      zoneLabel: finalZone,
      robotId,
      sessionId,
      metadata,
      embedding,
    });

    if (!row) {
      return encodeResult({
        ok: false,
        code: 'save_failed',
        detail: 'Failed to save memory to database.',
        suggestion: 'Retry once.',
      });
    }

    const poseStr =
      pose ? `(${pose.x.toFixed(2)}, ${pose.y.toFixed(2)})` : 'unknown pose';
    const objNames = aiObjects.map((o: any) => o.name).filter(Boolean).join(', ');

    return encodeResult({
      ok: true,
      message: `Memory saved at ${poseStr}${finalZone ? ` in ${finalZone}` : ''}. ${finalDescription}${objNames ? `\nObjects: ${objNames}` : ''}${embedding ? '\nEmbedding: generated' : '\nEmbedding: skipped (no OpenAI key)'}`,
    });
  },
};
