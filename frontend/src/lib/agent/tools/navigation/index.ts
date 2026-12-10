import type { AgentToolDefinition } from '../types';
import { goToPlace } from './goToPlace';
import { moveRelative } from './moveRelative';
import { turn } from './turn';
import { patrolCoverage } from './patrolCoverage';
import { explore } from './explore';
import { labelPlace } from './labelPlace';

export const navigationTools: AgentToolDefinition[] = [
  goToPlace,
  moveRelative,
  turn,
  patrolCoverage,
  explore,
  labelPlace,
];
