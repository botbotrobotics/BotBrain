/**
 * Agent tools — public barrel.
 *
 * The monolithic implementation was split into per-tool files under
 * ./tools/<category>/. This file preserves the original import surface so
 * consumers (useAgentChat, etc.) don't need to change their imports.
 *
 * To add a new tool:
 *   1. Create ./tools/<category>/<toolName>.ts exporting an AgentToolDefinition
 *   2. Add it to ./tools/<category>/index.ts
 *   3. Done — the registry picks it up automatically.
 */

export type { AgentToolContext, ScriptEvent } from './tools/shared/context';
export type { StructuredToolResult } from './tools/shared/result';
export { SAFETY_LIMITS } from './tools/shared/safety';
export {
  createAgentTools,
  READ_ONLY_TOOL_NAMES,
  AGENT_TOOL_REGISTRY,
  ALL_TOOL_DEFS,
} from './tools/registry';
export type { AgentToolDefinition, AgentToolCategory } from './tools/types';
