/**
 * Shared helpers for the native Gemini ER loop: schema sanitising and a tool
 * executor that runs tools against the same AgentToolContext as the text agent.
 */

import type { AgentToolDefinition } from './types';
import type { AgentToolContext } from './shared/context';
import { encodeResult } from './shared/result';
import { checkMovementSafety } from './shared/safety';


/**
 * Recursively strip keys that Gemini Live's JSON-schema subset rejects.
 * Gemini accepts: type, description, enum, items, properties, required,
 * nullable, format, anyOf. Strip: $schema, additionalProperties, const,
 * default, examples, definitions, $ref, $defs, oneOf, allOf, not.
 */
export function sanitizeGeminiSchema(node: unknown): unknown {
  if (Array.isArray(node)) {
    return node.map(sanitizeGeminiSchema);
  }
  if (node === null || typeof node !== 'object') {
    return node;
  }
  const out: Record<string, unknown> = {};
  for (const [key, value] of Object.entries(node as Record<string, unknown>)) {
    if (
      key === '$schema' ||
      key === 'additionalProperties' ||
      key === 'const' ||
      key === 'default' ||
      key === 'examples' ||
      key === 'definitions' ||
      key === '$defs' ||
      key === '$ref' ||
      key === 'oneOf' ||
      key === 'allOf' ||
      key === 'not' ||
      key === 'title' ||
      // zod v4 z.record() emits these; Gemini rejects them.
      key === 'propertyNames' ||
      key === 'patternProperties' ||
      key === 'minProperties' ||
      key === 'maxProperties' ||
      key === 'unevaluatedProperties' ||
      key === 'dependentRequired' ||
      key === 'dependentSchemas' ||
      key === 'if' ||
      key === 'then' ||
      key === 'else' ||
      key === 'contains' ||
      key === 'uniqueItems'
    ) {
      continue;
    }
    out[key] = sanitizeGeminiSchema(value);
  }
  return out;
}

/**
 * Execute a tool by name with JSON arguments, using the shared AgentToolContext.
 * Returns the tool result as a string (same format as the text agent).
 */
export async function executeRealtimeTool(
  defs: AgentToolDefinition[],
  context: AgentToolContext,
  toolName: string,
  argsJson: string
): Promise<string> {
  const def = defs.find((d) => d.name === toolName);
  if (!def) {
    return encodeResult({
      ok: false,
      code: 'unknown_tool',
      detail: `Tool "${toolName}" not found.`,
    });
  }

  try {
    // Parse and validate arguments
    const rawArgs = JSON.parse(argsJson);
    const parsed = def.schema.parse(rawArgs);

    // Safety check
    if (def.requiresBatterySafe) {
      const refusal = checkMovementSafety(context);
      if (refusal) return encodeResult(refusal);
    }

    // Execute handler
    const result = await def.handler(context, parsed);
    return typeof result === 'string' ? result : encodeResult(result);
  } catch (err: any) {
    return encodeResult({
      ok: false,
      code: 'tool_error',
      detail: err.message || 'Unknown error executing tool.',
    });
  }
}
