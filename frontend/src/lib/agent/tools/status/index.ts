import type { AgentToolDefinition } from '../types';
import { getRobotStatus } from './getRobotStatus';
import { readSensors } from './read_sensors';

export const statusTools: AgentToolDefinition[] = [getRobotStatus, readSensors];
