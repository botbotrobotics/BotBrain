import type { AgentToolDefinition } from '../types';
import { setEmergencyStop } from './setEmergencyStop';
import { setAntiCollision } from './setAntiCollision';

export const safetyTools: AgentToolDefinition[] = [setEmergencyStop, setAntiCollision];
