'use client';

import { useEffect, useState } from 'react';
import { getConfig, setConfig } from '@/utils/config';
import { AGENT_MODELS, AgentModelOption, findAgentModel } from '@/lib/agent/models';
import { cn } from '@/utils/cn';

export default function AgentModelSelector() {
  const [mounted, setMounted] = useState(false);
  const [model, setModel] = useState<string>('');
  const [available, setAvailable] = useState<AgentModelOption[]>([]);

  const refresh = () => {
    const anthropicKey = getConfig('anthropicApiKey');
    const openaiKey = getConfig('openaiApiKey');
    const geminiKey = getConfig('geminiApiKey');
    const filtered = AGENT_MODELS.filter((m) => {
      if (m.provider === 'anthropic') return !!anthropicKey;
      if (m.provider === 'openai') return !!openaiKey;
      if (m.provider === 'gemini') return !!geminiKey;
      return false;
    });
    setAvailable(filtered);

    const current = getConfig('agentModel');
    if (filtered.some((m) => m.value === current)) {
      setModel(current);
    } else if (filtered.length > 0) {
      setModel(filtered[0].value);
    } else {
      setModel('');
    }
  };

  useEffect(() => {
    setMounted(true);
    refresh();
    const onStorage = (e: StorageEvent) => {
      if (e.key && e.key.startsWith('robotics_config_')) refresh();
    };
    window.addEventListener('storage', onStorage);
    return () => window.removeEventListener('storage', onStorage);
  }, []);

  if (!mounted) return null;

  const baseClasses = cn(
    'flex items-center gap-2 px-3 py-1.5 rounded-menu-btn-border',
    'transition-all duration-200 text-sm font-medium',
    'bg-gray-100 text-gray-700 hover:bg-gray-200',
    'dark:bg-botbot-darker dark:text-gray-300 dark:hover:bg-botbot-dark',
    'focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-accent',
  );

  if (available.length === 0) {
    return (
      <button
        type="button"
        disabled
        className={cn(baseClasses, 'opacity-60 cursor-not-allowed')}
        title="Add an API key in Settings to enable model selection"
      >
        No API key
      </button>
    );
  }

  const handleChange = (e: React.ChangeEvent<HTMLSelectElement>) => {
    const value = e.target.value;
    const option = findAgentModel(value);
    if (!option) return;
    setModel(value);
    setConfig('agentModel', value);
    setConfig('agentProvider', option.provider);
  };

  return (
    <select
      value={model}
      onChange={handleChange}
      className={baseClasses}
      title="Select agent model"
    >
      {available.map((m) => (
        <option key={m.value} value={m.value}>
          {m.label}
        </option>
      ))}
    </select>
  );
}
