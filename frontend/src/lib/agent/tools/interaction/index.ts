import type { AgentToolDefinition } from '../types';
import { askUser } from './askUser';

export const interactionTools: AgentToolDefinition[] = [askUser];
