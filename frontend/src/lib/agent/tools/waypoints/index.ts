import type { AgentToolDefinition } from '../types';
import { runWaypointRoute } from './runWaypointRoute';

export const waypointsTools: AgentToolDefinition[] = [runWaypointRoute];
