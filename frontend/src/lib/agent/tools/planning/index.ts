import type { AgentToolDefinition } from '../types';
import { planMission } from './planMission';
import { runScript } from './runScript';
import { runSubtask } from './runSubtask';
import { wait } from './wait';

export const planningTools: AgentToolDefinition[] = [
  planMission,
  runScript,
  runSubtask,
  wait,
];
