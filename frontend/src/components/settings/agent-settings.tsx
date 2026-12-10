'use client';
import { useState, useEffect } from 'react';
import { getConfig, setConfig } from '@/utils/config';
import { Eye, EyeOff, Check, Save, Sparkles } from 'lucide-react';
import { ANTHROPIC_MODELS, OPENAI_MODELS, GEMINI_MODELS, AgentProvider } from '@/lib/agent/models';
import { useSupabase } from '@/contexts/SupabaseProvider';
export default function AgentSettings() {
    const { user, supabase } = useSupabase();
    const [provider, setProvider] = useState<AgentProvider>('anthropic');
    const [anthropicKey, setAnthropicKey] = useState('');
    const [openaiKey, setOpenaiKey] = useState('');
    const [geminiKey, setGeminiKey] = useState('');
    const [agentModel, setAgentModel] = useState('claude-sonnet-5');
    const [showKey, setShowKey] = useState(false);
    const [saved, setSaved] = useState(false);
    const [agentInstructions, setAgentInstructions] = useState('');
    useEffect(() => {
        setProvider(getConfig('agentProvider'));
        setAnthropicKey(getConfig('anthropicApiKey'));
        setOpenaiKey(getConfig('openaiApiKey'));
        setGeminiKey(getConfig('geminiApiKey'));
        setAgentModel(getConfig('agentModel'));
    }, []);
    // Load agent instructions from Supabase
    useEffect(() => {
        if (!supabase || !user)
            return;
        supabase
            .from('user_profiles')
            .select('agent_instructions')
            .eq('user_id', user.id)
            .single()
            .then(({ data }) => {
            setAgentInstructions((data as any)?.agent_instructions || '');
        });
    }, [supabase, user]);
    const handleProviderChange = (newProvider: AgentProvider) => {
        setProvider(newProvider);
        if (newProvider === 'openai') {
            setAgentModel('gpt-5.6-sol');
        }
        else if (newProvider === 'gemini') {
            setAgentModel('gemini-robotics-er-2-preview');
        }
        else {
            setAgentModel('claude-sonnet-5');
        }
    };
    const handleSave = async () => {
        setConfig('agentProvider', provider);
        setConfig('anthropicApiKey', anthropicKey);
        setConfig('openaiApiKey', openaiKey);
        setConfig('geminiApiKey', geminiKey);
        setConfig('agentModel', agentModel);
        if (supabase && user) {
            await (supabase.from('user_profiles') as any)
                .update({ agent_instructions: agentInstructions || null, updated_at: new Date().toISOString() })
                .eq('user_id', user.id);
        }
        setSaved(true);
        setTimeout(() => setSaved(false), 2000);
    };
    const models = provider === 'openai'
        ? OPENAI_MODELS
        : provider === 'gemini'
            ? GEMINI_MODELS
            : ANTHROPIC_MODELS;
    const currentKey = provider === 'openai' ? openaiKey : provider === 'gemini' ? geminiKey : anthropicKey;
    const setCurrentKey = provider === 'openai' ? setOpenaiKey : provider === 'gemini' ? setGeminiKey : setAnthropicKey;
    const keyPlaceholder = provider === 'openai' ? 'sk-...' : provider === 'gemini' ? 'AIza...' : 'sk-ant-...';
    const providerLabel = provider === 'openai' ? 'OpenAI' : provider === 'gemini' ? 'Google AI Studio' : 'Anthropic';
    return (<div className="bg-white dark:bg-botbot-darker rounded-lg shadow-md p-6">
      <div className="flex items-center gap-2 mb-4">
        <Sparkles className="w-5 h-5 text-primary dark:text-botbot-accent"/>
        <h2 className="text-lg font-semibold text-gray-800 dark:text-white">
          AI Agent
        </h2>
      </div>

      <div className="space-y-4">
        {/* Provider Picker */}
        <div className="space-y-2">
          <label className="block text-sm font-medium text-gray-700 dark:text-gray-300">
            Provider
          </label>
          <div className="flex gap-2">
            <button type="button" onClick={() => handleProviderChange('anthropic')} className={`flex-1 px-4 py-2 rounded-md text-sm font-medium transition-all duration-200 border ${provider === 'anthropic'
            ? 'bg-primary dark:bg-botbot-accent text-white border-primary dark:border-botbot-accent'
            : 'bg-white dark:bg-botbot-dark text-gray-700 dark:text-gray-300 border-gray-300 dark:border-botbot-darker hover:bg-gray-50 dark:hover:bg-botbot-darker'}`}>
              Anthropic
            </button>
            <button type="button" onClick={() => handleProviderChange('openai')} className={`flex-1 px-4 py-2 rounded-md text-sm font-medium transition-all duration-200 border ${provider === 'openai'
            ? 'bg-primary dark:bg-botbot-accent text-white border-primary dark:border-botbot-accent'
            : 'bg-white dark:bg-botbot-dark text-gray-700 dark:text-gray-300 border-gray-300 dark:border-botbot-darker hover:bg-gray-50 dark:hover:bg-botbot-darker'}`}>
              OpenAI
            </button>
            <button type="button" onClick={() => handleProviderChange('gemini')} className={`flex-1 px-4 py-2 rounded-md text-sm font-medium transition-all duration-200 border ${provider === 'gemini'
            ? 'bg-primary dark:bg-botbot-accent text-white border-primary dark:border-botbot-accent'
            : 'bg-white dark:bg-botbot-dark text-gray-700 dark:text-gray-300 border-gray-300 dark:border-botbot-darker hover:bg-gray-50 dark:hover:bg-botbot-darker'}`}>
              Google
            </button>
          </div>
        </div>

        {/* API Key */}
        <div className="space-y-2">
          <label htmlFor="agent-key" className="block text-sm font-medium text-gray-700 dark:text-gray-300">
            {providerLabel} API Key
          </label>
          <div className="relative">
            <input id="agent-key" type={showKey ? 'text' : 'password'} value={currentKey} onChange={(e) => setCurrentKey(e.target.value)} placeholder={keyPlaceholder} className="w-full p-2 pr-10 border border-gray-300 dark:border-botbot-darker rounded-md
                         focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-accent
                         bg-white dark:bg-botbot-dark text-gray-800 dark:text-gray-100"/>
            <button type="button" onClick={() => setShowKey(!showKey)} className="absolute right-2 top-1/2 -translate-y-1/2 text-gray-400 hover:text-gray-600 dark:hover:text-gray-300">
              {showKey ? (<EyeOff className="w-4 h-4"/>) : (<Eye className="w-4 h-4"/>)}
            </button>
          </div>
          <p className="text-xs text-gray-500 dark:text-gray-400">
            Your key stays in your browser (localStorage) and is sent directly to{' '}
            {providerLabel} via our proxy. Never stored on our servers.
          </p>
        </div>

        {/* Model */}
        <div className="space-y-2">
          <label htmlFor="agent-model" className="block text-sm font-medium text-gray-700 dark:text-gray-300">
            Model
          </label>
          <select id="agent-model" value={agentModel} onChange={(e) => setAgentModel(e.target.value)} className="w-full p-2 border border-gray-300 dark:border-botbot-darker rounded-md
                       focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-accent
                       bg-white dark:bg-botbot-dark text-gray-800 dark:text-gray-100">
            {models.map((m) => (<option key={m.value} value={m.value}>
                {m.label}
              </option>))}
          </select>
        </div>

        {/* Custom Instructions */}
        <div className="space-y-2">
          <label htmlFor="agent-instructions" className="block text-sm font-medium text-gray-700 dark:text-gray-300">
            Custom Instructions
          </label>
          <textarea id="agent-instructions" value={agentInstructions} onChange={(e) => setAgentInstructions(e.target.value.slice(0, 1000))} placeholder='e.g. "Always confirm before moving", "Be concise", "Reply in Spanish"' rows={3} className="w-full p-2 border border-gray-300 dark:border-botbot-darker rounded-md
                       focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-accent
                       bg-white dark:bg-botbot-dark text-gray-800 dark:text-gray-100 resize-none"/>
          <p className="text-xs text-gray-500 dark:text-gray-400">
            Standing instructions the AI agent will follow on every turn.
            {agentInstructions.length > 0 && ` ${agentInstructions.length}/1000`}
          </p>
        </div>

        {/* Save */}
        <button onClick={handleSave} className={`flex items-center gap-2 px-4 py-2 rounded-md text-sm font-medium transition-all duration-200 ${saved
            ? 'bg-green-500 text-white'
            : 'bg-primary dark:bg-botbot-accent text-white hover:bg-primary/90 dark:hover:bg-botbot-accent/90'}`}>
          {saved ? (<>
              <Check className="w-4 h-4"/>
              Saved
            </>) : (<>
              <Save className="w-4 h-4"/>
              Save
            </>)}
        </button>
      </div>
    </div>);
}
