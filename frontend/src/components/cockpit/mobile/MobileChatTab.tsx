'use client';
import { useEffect, useMemo, useRef, useState } from 'react';
import { Brain, ChevronDown, MessageCircle, ScanLine, Send, Square, Trash2, } from 'lucide-react';
import useAgentChat, { AgentMessage } from '@/hooks/useAgentChat';
import { getConfig, setConfig } from '@/utils/config';
import { AGENT_MODELS, AgentModelOption, findAgentModel, } from '@/lib/agent/models';
import { cn } from '@/utils/cn';
import { GlassCard, GlassPillButton, EmptyState, StatusChip } from './MobileGlass';
export default function MobileChatTab() {
    const agent = useAgentChat();
    const { messages, sendMessage, isLoading, error, currentToolCall, stop, clearMessages, isConfigured, pendingQuestion, answerPendingQuestion, isCapturing, isMemoryContextEnabled, captureCount, toggleCapture, toggleMemoryContext, } = agent;
    const [draft, setDraft] = useState('');
    const [modelMenuOpen, setModelMenuOpen] = useState(false);
    const [hasAnthropicKey, setHasAnthropicKey] = useState(false);
    const [hasOpenaiKey, setHasOpenaiKey] = useState(false);
    const [hasGeminiKey, setHasGeminiKey] = useState(false);
    const [agentModel, setAgentModel] = useState<string>('claude-sonnet-5');
    const [, forceRefresh] = useState(0);
    const messagesEndRef = useRef<HTMLDivElement>(null);
    const inputRef = useRef<HTMLInputElement>(null);
    const modelMenuRef = useRef<HTMLDivElement>(null);
    useEffect(() => {
        setHasAnthropicKey(!!getConfig('anthropicApiKey'));
        setHasOpenaiKey(!!getConfig('openaiApiKey'));
        setHasGeminiKey(!!getConfig('geminiApiKey'));
        setAgentModel(getConfig('agentModel'));
    }, []);
    useEffect(() => {
        if (!modelMenuOpen)
            return;
        const onClickOutside = (e: MouseEvent) => {
            if (!modelMenuRef.current?.contains(e.target as Node)) {
                setModelMenuOpen(false);
            }
        };
        window.addEventListener('mousedown', onClickOutside);
        return () => window.removeEventListener('mousedown', onClickOutside);
    }, [modelMenuOpen]);
    useEffect(() => {
        messagesEndRef.current?.scrollIntoView({ behavior: 'smooth', block: 'end' });
    }, [messages.length, currentToolCall, pendingQuestion]);
    const availableModels = useMemo<AgentModelOption[]>(() => AGENT_MODELS.filter((m) => {
        if (m.provider === 'anthropic')
            return hasAnthropicKey;
        if (m.provider === 'openai')
            return hasOpenaiKey;
        return hasGeminiKey;
    }), [hasAnthropicKey, hasOpenaiKey, hasGeminiKey]);
    const currentModel = findAgentModel(agentModel);
    const selectModel = (m: AgentModelOption) => {
        setConfig('agentProvider', m.provider);
        setConfig('agentModel', m.value);
        setAgentModel(m.value);
        setModelMenuOpen(false);
        forceRefresh((n) => n + 1);
    };
    const onSubmit = (e: React.FormEvent) => {
        e.preventDefault();
        const text = draft.trim();
        if (!text)
            return;
        if (!isConfigured)
            return;
        if (pendingQuestion) {
            setDraft('');
            answerPendingQuestion(text);
            return;
        }
        if (isLoading)
            return;
        setDraft('');
        void sendMessage(text);
    };
    const onInputFocus = () => {
        setTimeout(() => {
            messagesEndRef.current?.scrollIntoView({ behavior: 'smooth', block: 'end' });
        }, 100);
    };
    const showHeader = isLoading || !!currentToolCall || !!error;
    const inputDisabled = !isConfigured;
    const sendDisabled = !draft.trim() ||
        inputDisabled ||
        (isLoading && !pendingQuestion);
    const placeholder = !isConfigured
        ? 'Set API key in Settings first'
        : pendingQuestion
            ? 'Answer the agent…'
            : isLoading
                ? 'Add context to current mission…'
                : 'Ask anything…';
    return (<div className="flex flex-col gap-2 px-1" onPointerDown={(e) => e.stopPropagation()}>
      {showHeader && (<div className="flex items-center justify-between gap-2 px-1">
          <div className="flex items-center gap-1.5 min-w-0">
            {error ? (<StatusChip tone="error">{truncate(error, 40)}</StatusChip>) : currentToolCall ? (<StatusChip tone="warning" pulse>
                {currentToolCall}
              </StatusChip>) : isLoading ? (<StatusChip tone="info" pulse>
                Thinking…
              </StatusChip>) : null}
          </div>
          {isLoading && (<GlassPillButton variant="danger" size="sm" onClick={() => stop()}>
              <Square className="w-3 h-3"/>
              Stop
            </GlassPillButton>)}
        </div>)}

      <div className="flex flex-col gap-2 max-h-[50vh] overflow-y-auto overscroll-contain px-1 py-1
          [&::-webkit-scrollbar]:w-1.5
          [&::-webkit-scrollbar-track]:bg-transparent
          [&::-webkit-scrollbar-thumb]:bg-[rgba(186,85,255,0.35)]
          [&::-webkit-scrollbar-thumb]:rounded-full" style={{ touchAction: 'pan-y' }}>
        {messages.length === 0 ? (<EmptyState Icon={MessageCircle} title="Ask the agent anything" hint="Try: 'go to the kitchen' or 'what do you see?'"/>) : (messages.map((m) => <MessageBubble key={m.id} message={m}/>))}
        <div ref={messagesEndRef}/>
      </div>

      {pendingQuestion && (<div className="flex flex-col gap-1.5 px-1">
          <div className="text-white/70 text-xs">{pendingQuestion.question}</div>
          {pendingQuestion.suggestions && pendingQuestion.suggestions.length > 0 && (<div className="flex flex-wrap gap-1.5">
              {pendingQuestion.suggestions.map((s) => (<GlassPillButton key={s} variant="primary" size="sm" onClick={() => answerPendingQuestion(s)}>
                  {s}
                </GlassPillButton>))}
            </div>)}
        </div>)}

      <div className="mt-1 rounded-2xl border border-white/12 bg-black/25 px-2 py-2 flex flex-col gap-2">
      <div className="flex items-center gap-1.5 overflow-x-auto [&::-webkit-scrollbar]:hidden">
        <div className="relative flex-shrink-0" ref={modelMenuRef}>
          <button type="button" onClick={() => setModelMenuOpen((v) => !v)} disabled={availableModels.length === 0} className={cn('h-7 px-2.5 rounded-full border text-[11px] font-semibold tracking-wide', 'flex items-center gap-1.5', 'bg-white/8 border-white/15 text-white/85', 'hover:bg-white/12 disabled:opacity-45 disabled:cursor-not-allowed')} title="Select agent model">
            <span className="max-w-[110px] truncate">
              {currentModel?.label ?? 'Model'}
            </span>
            <ChevronDown className="w-3 h-3"/>
          </button>
          {modelMenuOpen && availableModels.length > 0 && (<div className="absolute bottom-full left-0 mb-1 w-56 rounded-xl border border-white/15
                bg-[linear-gradient(180deg,rgba(45,26,69,0.96)_0%,rgba(15,9,25,0.98)_100%)]
                backdrop-blur-xl shadow-[0_10px_32px_rgba(0,0,0,0.45)] z-50 overflow-hidden">
              {availableModels.map((m) => {
                const active = m.value === agentModel;
                return (<button key={m.value} type="button" onClick={() => selectModel(m)} className={cn('w-full text-left px-3 py-2 text-xs flex items-center justify-between', 'border-t border-white/8 first:border-t-0', active
                        ? 'bg-white/10 text-white'
                        : 'text-white/75 hover:bg-white/8')}>
                    <span className="truncate">{m.label}</span>
                    <span className="text-[9px] uppercase tracking-[0.1em] text-white/40 ml-2">
                      {m.provider}
                    </span>
                  </button>);
            })}
            </div>)}
        </div>

        <ToolbarToggle icon={Brain} active={isMemoryContextEnabled} activeColor="purple" badge={isMemoryContextEnabled ? captureCount : 0} disabled={!isConfigured} onClick={toggleMemoryContext} title={isMemoryContextEnabled
            ? 'Disable spatial memory context'
            : 'Enable spatial memory context'}/>

        <ToolbarToggle icon={ScanLine} active={isCapturing} activeColor="green" pulse={isCapturing} badge={isCapturing ? captureCount : 0} disabled={!isConfigured} onClick={toggleCapture} title={isCapturing ? 'Stop vision capture' : 'Start vision capture'}/>

        

        {messages.length > 0 && (<ToolbarToggle icon={Trash2} active={false} activeColor="purple" disabled={isLoading} onClick={() => clearMessages()} title="Delete chat"/>)}
      </div>

      <form onSubmit={onSubmit} className="flex items-center gap-1.5">
        <input ref={inputRef} type="text" value={draft} onChange={(e) => setDraft(e.target.value)} onFocus={onInputFocus} placeholder={placeholder} disabled={inputDisabled} inputMode="text" autoComplete="off" autoCapitalize="sentences" className={cn('flex-1 h-10 px-3 rounded-full text-sm text-white placeholder:text-white/40 outline-none appearance-none', 'border shadow-[inset_0_1px_0_rgba(255,255,255,0.08)]', 'disabled:opacity-50 disabled:cursor-not-allowed', 'bg-black/35 border-white/15 focus:border-botbot-purple/60 focus:bg-black/50')} style={{ WebkitTextFillColor: 'white', caretColor: 'white' }}/>
        <GlassPillButton type="submit" variant="primary" size="md" disabled={sendDisabled}>
          <Send className="w-4 h-4"/>
        </GlassPillButton>
      </form>
      </div>
    </div>);
}
function ToolbarToggle({ icon: Icon, active, activeColor, pulse, badge, disabled, onClick, title, }: {
    icon: React.ComponentType<{
        className?: string;
    }>;
    active: boolean;
    activeColor: 'purple' | 'green';
    pulse?: boolean;
    badge?: number;
    disabled?: boolean;
    onClick: () => void;
    title: string;
}) {
    const activeCls = activeColor === 'green'
        ? 'bg-emerald-500/30 border-emerald-400/50 text-white shadow-[0_0_12px_rgba(34,197,94,0.4)]'
        : 'bg-botbot-purple/40 border-botbot-purple/60 text-white shadow-[0_0_12px_rgba(186,85,255,0.4)]';
    return (<button type="button" onClick={onClick} disabled={disabled} title={title} className={cn('relative flex-shrink-0 h-7 w-9 rounded-full border flex items-center justify-center', 'transition-colors duration-150 active:scale-95', 'disabled:opacity-45 disabled:cursor-not-allowed', active ? activeCls : 'bg-white/8 border-white/15 text-white/70 hover:text-white', pulse && 'animate-pulse')}>
      <Icon className="w-3.5 h-3.5"/>
      {badge !== undefined && badge > 0 && (<span className={cn('absolute -top-1 -right-1 min-w-[14px] h-[14px] px-0.5 rounded-full', 'flex items-center justify-center text-[9px] font-bold text-white', activeColor === 'green' ? 'bg-emerald-600' : 'bg-botbot-purple')}>
          {badge > 99 ? '99' : badge}
        </span>)}
    </button>);
}
function MessageBubble({ message }: {
    message: AgentMessage;
}) {
    if (message.mission) {
        const done = message.mission.subtasks.filter((s) => s.status === 'passed' || s.status === 'skipped').length;
        return (<GlassCard state="active" className="self-start max-w-[85%] px-3 py-2">
        <div className="flex items-center gap-2 mb-1">
          <StatusChip tone="info">mission</StatusChip>
          {message.mission.subtasks.length > 0 && (<span className="text-white/60 text-[11px]">
              {done}/{message.mission.subtasks.length}
            </span>)}
        </div>
        {message.mission.subtasks.map((s, i) => (<div key={i} className="flex items-start gap-1.5 text-[11px] text-white/80">
            <span>
              {s.status === 'passed'
                    ? '✓'
                    : s.status === 'failed'
                        ? '✗'
                        : s.status === 'skipped'
                            ? '↷'
                            : s.status === 'running'
                                ? '…'
                                : '○'}
            </span>
            <div className="min-w-0">
              <span className={cn(s.status === 'passed' && 'line-through opacity-60', s.status === 'failed' && 'text-red-300')}>
                {s.label}
              </span>
              {s.note && (<div className="text-white/45 text-[10px] truncate">{s.note}</div>)}
            </div>
          </div>))}
        {message.mission.frameThumb && (<div className="relative inline-block mt-1.5 rounded overflow-hidden">
            {/* eslint-disable-next-line @next/next/no-img-element */}
            <img src={message.mission.frameThumb} alt="Robot perception frame" className="block max-w-full h-auto"/>
            {(message.mission.points ?? []).map((p, i) => (<span key={i} className="absolute w-2 h-2 -translate-x-1/2 -translate-y-1/2 rounded-full bg-fuchsia-400 ring-1 ring-white" style={{ left: `${p.xNorm * 100}%`, top: `${p.yNorm * 100}%` }}/>))}
          </div>)}
      </GlassCard>);
    }
    if (message.toolCall) {
        const status = message.toolCall.status;
        const state = status === 'error' ? 'error' : status === 'done' ? 'idle' : 'active';
        const tone = status === 'error' ? 'error' : status === 'done' ? 'success' : 'info';
        return (<GlassCard state={state} className="self-start max-w-[85%] px-3 py-2">
        <div className="flex items-center gap-2 min-w-0">
          <StatusChip tone={tone} pulse={status === 'running'}>
            {status}
          </StatusChip>
          <span className="text-white/80 text-xs font-medium shrink-0">
            {message.toolCall.name.replace(/_/g, ' ')}
          </span>
          {message.toolCall.detail && (<span className="text-white/50 text-[11px] truncate">
              {message.toolCall.detail}
            </span>)}
        </div>
        {status === 'running' && message.toolCall.progress && (<div className="text-white/60 text-[11px] mt-1 italic truncate">
            {message.toolCall.progress}
          </div>)}
        {message.content && (<div className="text-white/65 text-[11px] mt-1 whitespace-pre-wrap break-words">
            {message.content}
          </div>)}
      </GlassCard>);
    }
    const isUser = message.role === 'user';
    return (<GlassCard state={isUser ? 'selected' : 'idle'} className={cn('max-w-[85%] px-3 py-2', isUser ? 'self-end' : 'self-start', message.injected && 'opacity-60')}>
      <div className="text-white text-sm whitespace-pre-wrap break-words">
        {message.content}
      </div>
    </GlassCard>);
}
function truncate(s: string, n: number) {
    return s.length > n ? s.slice(0, n - 1) + '…' : s;
}
