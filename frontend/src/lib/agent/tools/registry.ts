import { tool } from '@langchain/core/tools';
import type { StructuredToolInterface } from '@langchain/core/tools';
import type { AgentToolDefinition } from './types';
import type { AgentToolContext } from './shared/context';
import { encodeResult } from './shared/result';
import { checkMovementSafety } from './shared/safety';
import { movementTools } from './movement';
import { safetyTools } from './safety';
import { lightsTools } from './lights';
import { navigationTools } from './navigation';
import { waypointsTools } from './waypoints';
import { visionTools } from './vision';
import { interactionTools } from './interaction';
import { statusTools } from './status';
import { stateTools } from './state';
import { planningTools } from './planning';
import { controlTools } from './control';
import { searchTools } from './search';
import { memoryTools } from './memory';
export const ALL_TOOL_DEFS: AgentToolDefinition[] = [
    ...movementTools,
    ...safetyTools,
    ...lightsTools,
    ...navigationTools,
    ...waypointsTools,
    ...visionTools,
    ...interactionTools,
    ...statusTools,
    ...stateTools,
    ...planningTools,
    ...controlTools,
    ...searchTools,
    ...memoryTools,
];
/** Primary lookup: name → full tool definition. */
export const AGENT_TOOL_REGISTRY: Record<string, AgentToolDefinition> = Object.fromEntries(ALL_TOOL_DEFS.map((d) => [d.name, d]));
/**
 * Tool names considered read-only and therefore safe to execute in parallel
 * within a single assistant turn. Derived from the `readOnly` flag on each
 * definition — single source of truth.
 */
export const READ_ONLY_TOOL_NAMES: Set<string> = new Set(ALL_TOOL_DEFS.filter((d) => d.readOnly).map((d) => d.name));
export function createAgentTools(context: AgentToolContext): StructuredToolInterface[] {
    return ALL_TOOL_DEFS.map((def) => tool(async (args: unknown) => {
        if (def.requiresBatterySafe) {
            const refusal = checkMovementSafety(context);
            if (refusal)
                return encodeResult(refusal);
        }
        const result = await def.handler(context, args as any);
        return typeof result === 'string' ? result : encodeResult(result);
    }, {
        name: def.name,
        description: def.description,
        schema: def.schema,
    }));
}
