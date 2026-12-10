import type { AgentToolDefinition } from '../types';
import { look } from './look';
import { see } from './see';
import { pointAt } from './point_at';
import { boxObjects } from './box_objects';
import { locateObject } from './locate_object';
import { verifySuccess } from './verify_success';
import { readInstrument } from './read_instrument';

export const visionTools: AgentToolDefinition[] = [
  look,
  see,
  pointAt,
  boxObjects,
  locateObject,
  verifySuccess,
  readInstrument,
];
