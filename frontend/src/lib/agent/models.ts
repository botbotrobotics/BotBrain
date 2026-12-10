export type AgentProvider = 'anthropic' | 'openai' | 'gemini';

export interface AgentModelOption {
  value: string;
  label: string;
  provider: AgentProvider;
}

export const ANTHROPIC_MODELS: AgentModelOption[] = [
  { value: 'claude-sonnet-5', label: 'Claude Sonnet 5', provider: 'anthropic' },
  { value: 'claude-haiku-4-5', label: 'Claude Haiku 4.5', provider: 'anthropic' },
  { value: 'claude-opus-5', label: 'Claude Opus 5', provider: 'anthropic' },
];

export const OPENAI_MODELS: AgentModelOption[] = [
  { value: 'gpt-5.6-sol', label: 'GPT-5.6 Sol', provider: 'openai' },
  { value: 'gpt-5.6-terra', label: 'GPT-5.6 Terra', provider: 'openai' },
  { value: 'gpt-5.6-luna', label: 'GPT-5.6 Luna', provider: 'openai' },
];

export const GEMINI_MODELS: AgentModelOption[] = [
  { value: 'gemini-robotics-er-2-preview', label: 'Gemini Robotics ER 2', provider: 'gemini' },
];

export const AGENT_MODELS: AgentModelOption[] = [
  ...ANTHROPIC_MODELS,
  ...OPENAI_MODELS,
  ...GEMINI_MODELS,
];

export function isGeminiEr(modelId: string | undefined | null): boolean {
  return !!modelId && /^gemini-robotics-er/i.test(modelId);
}

/**
 * Map any stored ER model id to the current one. Rescues configs that still
 * carry `gemini-robotics-er-1.6-preview` (shut down end of Aug 2026).
 */
export function normalizeGeminiErModel(
  model: string | undefined | null
): string {
  if (model && isGeminiEr(model) && !/1\.6/.test(model)) return model;
  return 'gemini-robotics-er-2-preview';
}

export function findAgentModel(value: string): AgentModelOption | undefined {
  return AGENT_MODELS.find((m) => m.value === value);
}

/**
 * Claude 5-family models use adaptive thinking (`budget_tokens` returns a 400
 * there); Haiku 4.5 is the inverse — it only supports a manual budget.
 */
export function anthropicThinking(
  model: string,
  haikuBudgetTokens: number
): { type: 'enabled'; budget_tokens: number } | { type: 'adaptive' } {
  return /haiku/.test(model)
    ? { type: 'enabled', budget_tokens: haikuBudgetTokens }
    : { type: 'adaptive' };
}
