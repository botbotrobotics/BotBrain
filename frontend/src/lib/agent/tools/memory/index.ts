import type { AgentToolDefinition } from '../types';
import { recallMemory } from './recallMemory';
import { queryMemoryMap } from './queryMemoryMap';
import { saveMemory } from './saveMemory';
import { nearbyMemories } from './nearbyMemories';
import { listMemories } from './listMemories';
import { forgetMemory } from './forgetMemory';
import { goToCoordinates } from './goToCoordinates';

export const memoryTools: AgentToolDefinition[] = [
  recallMemory,
  queryMemoryMap,
  saveMemory,
  nearbyMemories,
  listMemories,
  forgetMemory,
  goToCoordinates,
];
