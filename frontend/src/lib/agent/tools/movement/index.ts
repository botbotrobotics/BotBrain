import type { AgentToolDefinition } from '../types';
import { setPosture } from './setPosture';
import { performGesture } from './performGesture';
import { stop } from './stop';

export const movementTools: AgentToolDefinition[] = [setPosture, performGesture, stop];
