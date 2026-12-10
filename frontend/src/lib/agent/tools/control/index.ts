import type { AgentToolDefinition } from '../types';
import { goToVisual } from './go_to_visual';
import { faceObject } from './face_object';
import { followVisual } from './follow_visual';
import { inspectObject } from './inspect_object';

export const controlTools: AgentToolDefinition[] = [
  goToVisual,
  faceObject,
  followVisual,
  inspectObject,
];
