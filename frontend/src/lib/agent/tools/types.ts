import type { z } from 'zod';
import type { AgentToolContext } from './shared/context';
import type { StructuredToolResult } from './shared/result';

export type AgentToolCategory =
  | 'movement'
  | 'safety'
  | 'lights'
  | 'navigation'
  | 'waypoints'
  | 'vision'
  | 'interaction'
  | 'status'
  | 'state'
  | 'planning'
  | 'control'
  | 'search'
  | 'memory';

export interface AgentToolDefinition<
  Schema extends z.ZodTypeAny = z.ZodTypeAny,
> {
  name: string;
  category: AgentToolCategory;
  description: string;
  schema: Schema;
  /** Read-only tools run in parallel; write tools run serially. */
  readOnly?: boolean;
  /** Declarative safety gate — registry runs this before the handler. */
  requiresBatterySafe?: boolean;
  handler: (
    context: AgentToolContext,
    args: z.infer<Schema>
  ) => Promise<StructuredToolResult | string>;
}
