import type { AgentToolDefinition } from '../types';
import { webSearch } from './web_search';
import { searchForObject } from './search_for_object';

export const searchTools: AgentToolDefinition[] = [webSearch, searchForObject];
