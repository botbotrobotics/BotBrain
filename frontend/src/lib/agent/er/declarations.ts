/**
 * Map the AgentToolDefinition registry to Interactions API function tools for
 * the native ER loop. Unlike the Gemini Live path (buildGeminiLiveTools), the
 * text agent keeps `ask_user` — clarifying questions flow through the chat UI.
 */

import { z } from 'zod';
import type { AgentToolDefinition } from '../tools/types';
import { sanitizeGeminiSchema } from '../tools/realtime-tools';
import type { InteractionTool } from './types';

let cachedDefs: AgentToolDefinition[] | null = null;
let cachedTools: InteractionTool[] | null = null;

export function buildErTools(defs: AgentToolDefinition[]): InteractionTool[] {
  if (cachedDefs === defs && cachedTools) return cachedTools;
  const tools = defs.map((def): InteractionTool => {
    const raw = z.toJSONSchema(def.schema) as Record<string, unknown>;
    const params = sanitizeGeminiSchema(raw) as Record<string, unknown>;
    if (!params.type) params.type = 'object';
    if (!params.properties) params.properties = {};
    return {
      type: 'function',
      name: def.name,
      description: def.description,
      parameters: params,
    };
  });
  cachedDefs = defs;
  cachedTools = tools;
  return tools;
}
