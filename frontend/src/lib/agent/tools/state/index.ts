import type { AgentToolDefinition } from '../types';
import { scratchpadWrite } from './scratchpadWrite';
import { setMissionPlan, updateSubtask } from './mission';
import { armWatch, disarmWatch } from './watch';

export const stateTools: AgentToolDefinition[] = [
  scratchpadWrite,
  setMissionPlan,
  updateSubtask,
  armWatch,
  disarmWatch,
];
