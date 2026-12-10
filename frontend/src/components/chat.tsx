'use client';
import { Loader2, ArrowRight, User, Sparkles, Settings, Wrench, Trash2, Check, X, Square, Brain, ScanLine, ChevronDown, } from 'lucide-react';
import React, { useEffect, useRef, useState } from 'react';
import InputField from './ui/input-field';
import { useLanguage } from '@/contexts/LanguageContext';
import { cn } from '@/utils/cn';
import useAgentChat, { AgentMessage } from '@/hooks/useAgentChat';
import MissionProgressCard from '@/components/chat/MissionProgressCard';
import Link from 'next/link';
import ReactMarkdown from 'react-markdown';
import remarkGfm from 'remark-gfm';
const markdownComponents = {
    // Use <div> instead of <p> so that block children (pre, ul, etc.) emitted by
    // react-markdown v9 don't produce invalid <pre> inside <p> hydration errors.
    p: ({ children }: any) => <div className="body-text whitespace-pre-wrap">{children}</div>,
    ul: ({ children }: any) => <ul className="list-disc pl-5 my-1 space-y-0.5">{children}</ul>,
    ol: ({ children }: any) => <ol className="list-decimal pl-5 my-1 space-y-0.5">{children}</ol>,
    li: ({ children }: any) => <li className="body-text">{children}</li>,
    strong: ({ children }: any) => <strong className="font-semibold">{children}</strong>,
    em: ({ children }: any) => <em className="italic">{children}</em>,
    a: ({ children, href }: any) => (<a href={href} target="_blank" rel="noreferrer" className="underline hover:opacity-80">
      {children}
    </a>),
    code: ({ children, className }: any) => (<code className={className ||
            'px-1 py-0.5 rounded bg-black/10 dark:bg-black/30 text-[0.9em] font-mono'}>
      {children}
    </code>),
    pre: ({ children }: any) => (<pre className="my-1 p-2 bg-black/10 dark:bg-black/30 rounded overflow-x-auto text-xs font-mono">
      {children}
    </pre>),
    h1: ({ children }: any) => <h1 className="text-base font-semibold mt-1">{children}</h1>,
    h2: ({ children }: any) => <h2 className="text-base font-semibold mt-1">{children}</h2>,
    h3: ({ children }: any) => <h3 className="text-sm font-semibold mt-1">{children}</h3>,
};
function MarkdownMessage({ content }: {
    content: string;
}) {
    return (<div className="body-text space-y-1 [&>*:first-child]:mt-0 [&>*:last-child]:mb-0">
      <ReactMarkdown remarkPlugins={[remarkGfm]} components={markdownComponents}>
        {content}
      </ReactMarkdown>
    </div>);
}
interface ChatProps {
    onSend?: () => void;
    collapsed?: boolean;
}
export default function Chat({ onSend, collapsed = false, }: ChatProps) {
    const [message, setMessage] = useState('');
    const messagesEndRef = useRef<HTMLDivElement>(null);
    const messagesScrollableAreaRef = useRef<HTMLDivElement>(null);
    const { t } = useLanguage();
    const agent = useAgentChat();
    const disableInput = !agent.isConfigured;
    useEffect(() => {
        if (messagesScrollableAreaRef.current) {
            messagesScrollableAreaRef.current.scrollTo({
                top: messagesScrollableAreaRef.current.scrollHeight,
                behavior: 'smooth',
            });
        }
    }, [agent.messages]);
    const sendMessage = (content: string) => {
        if (agent.pendingQuestion) {
            agent.answerPendingQuestion(content);
            setMessage('');
            onSend?.();
            return;
        }
        agent.sendMessage(content);
        setMessage('');
        onSend?.();
    };
    const clearChat = () => {
        agent.clearMessages();
    };
    const renderAgentMessage = (msg: AgentMessage) => {
        const isUser = msg.role === 'user';
        const isEmpty = !msg.content && !msg.toolCall && !msg.mission;
        if (isEmpty)
            return null;
        // Mission progress card (native Gemini ER loop) renders as its own block.
        if (msg.mission) {
            return (<div key={msg.id} className="flex items-start gap-3">
          <div className="w-8 h-8 rounded-full flex items-center justify-center flex-shrink-0 bg-[#f0d5ff] dark:bg-botbot-darker">
            <Sparkles className="w-4 h-4 text-[#821db7] dark:text-white"/>
          </div>
          <MissionProgressCard mission={msg.mission} timestamp={msg.timestamp}/>
        </div>);
        }
        return (<div key={msg.id} className={`flex items-start gap-3 ${isUser ? 'flex-row-reverse' : ''}`}>
        <div className={`w-8 h-8 rounded-full flex items-center justify-center flex-shrink-0 ${isUser
                ? 'bg-[#821db7] dark:bg-botbot-dark'
                : 'bg-[#f0d5ff] dark:bg-botbot-darker'}`}>
          {isUser ? (<User className="w-4 h-4 text-white"/>) : (<Sparkles className="w-4 h-4 text-[#821db7] dark:text-white"/>)}
        </div>
        <div className={`max-w-[80%] rounded-lg p-3 ${isUser
                ? 'bg-[#821db7] dark:bg-botbot-dark text-white'
                : 'bg-[#f0d5ff] dark:bg-botbot-darker'}`}>
          {msg.content && (isUser ? (<>
                {msg.injected && (<div className="text-[10px] uppercase tracking-wide opacity-70 mb-1">
                    injected mid-mission
                  </div>)}
                <p className="body-text whitespace-pre-wrap">{msg.content}</p>
              </>) : (<MarkdownMessage content={msg.content}/>))}
          {msg.toolCall && (<>
              <div className={cn('flex items-center gap-1.5 text-xs mt-1 px-2 py-1 rounded-full w-fit', msg.toolCall.status === 'running'
                    ? 'bg-blue-100 text-blue-700 dark:bg-blue-900/30 dark:text-blue-300'
                    : msg.toolCall.status === 'error'
                        ? 'bg-red-100 text-red-700 dark:bg-red-900/30 dark:text-red-300'
                        : 'bg-green-100 text-green-700 dark:bg-green-900/30 dark:text-green-300')}>
                <Wrench className="w-3 h-3 shrink-0"/>
                <span className="shrink-0">{msg.toolCall.name.replace(/_/g, ' ')}</span>
                {msg.toolCall.detail &&
                    !(msg.toolCall.name === 'run_script' &&
                        msg.toolCall.scriptDescription) && (<span className="opacity-70 font-normal truncate max-w-[260px]">
                      {msg.toolCall.detail}
                    </span>)}
                {msg.toolCall.status === 'running' && (<Loader2 className="w-3 h-3 animate-spin shrink-0"/>)}
                {msg.toolCall.status === 'done' && (<Check className="w-3 h-3 shrink-0" strokeWidth={3}/>)}
                {msg.toolCall.status === 'error' && (<X className="w-3 h-3 shrink-0" strokeWidth={3}/>)}
              </div>
              {msg.toolCall.status === 'running' && msg.toolCall.progress && (<div className="mt-1 text-[11px] italic opacity-80 truncate">
                  {msg.toolCall.progress}
                </div>)}
              {msg.toolCall.name === 'run_script' && (msg.toolCall.scriptDescription || msg.toolCall.scriptCode) && (<details className="mt-2 text-xs">
                  <summary className="cursor-pointer opacity-80 hover:opacity-100">
                    {msg.toolCall.scriptDescription || 'Script'}
                  </summary>
                  {msg.toolCall.scriptCode && (<pre className="mt-1 p-2 bg-black/10 dark:bg-black/30 rounded overflow-x-auto text-[11px] leading-tight whitespace-pre">
                      {msg.toolCall.scriptCode}
                    </pre>)}
                </details>)}
              {msg.toolCall.scriptLogs && msg.toolCall.scriptLogs.length > 0 && (<div className="mt-1 text-[11px] font-mono opacity-80 space-y-0.5">
                  {msg.toolCall.scriptLogs.map((line, i) => (<div key={i}>› {line}</div>))}
                </div>)}
            </>)}
          <div className="flex items-center gap-2 mt-1">
            <span className="text-xs opacity-75">
              {msg.timestamp.toLocaleTimeString()}
            </span>
          </div>
        </div>
      </div>);
    };
    return (<div className={cn('w-full flex flex-col overflow-hidden', collapsed ? '' : 'h-full')}>
      {!collapsed && (<div className="flex-1 w-full overflow-y-auto space-y-4 pr-2 mb-2" ref={messagesScrollableAreaRef}>
          {!agent.isConfigured && (<div className="flex items-center gap-3 p-4 bg-amber-50 dark:bg-amber-900/20 rounded-lg">
              <Settings className="w-5 h-5 text-amber-600 dark:text-amber-400 flex-shrink-0"/>
              <div className="text-sm text-amber-800 dark:text-amber-200">
                Configure your Anthropic, OpenAI, or Google (Gemini) API key in{' '}
                <Link href="/settings" className="underline font-medium hover:text-amber-900 dark:hover:text-amber-100">
                  Settings
                </Link>{' '}
                to use the chat.
              </div>
            </div>)}

          {agent.messages.map(renderAgentMessage)}

          {agent.pendingQuestion && (<div className="flex items-start gap-3">
              <div className="w-8 h-8 rounded-full bg-[#f0d5ff] dark:bg-botbot-darker flex items-center justify-center flex-shrink-0">
                <Sparkles className="w-4 h-4 text-[#821db7] dark:text-white"/>
              </div>
              <div className="max-w-[80%] rounded-lg p-3 bg-[#f0d5ff] dark:bg-botbot-darker">
                <MarkdownMessage content={agent.pendingQuestion.question}/>
                {agent.pendingQuestion.suggestions && agent.pendingQuestion.suggestions.length > 0 && (<div className="flex flex-wrap gap-1.5 mt-2">
                    {agent.pendingQuestion.suggestions.map((s) => (<button key={s} type="button" onClick={() => agent.answerPendingQuestion(s)} className="px-2.5 py-1 text-xs rounded-full bg-white/60 dark:bg-white/10 hover:bg-white dark:hover:bg-white/20 border border-[#821db7]/30">
                        {s}
                      </button>))}
                  </div>)}
                <p className="text-xs opacity-60 mt-2">Or type your own answer below.</p>
              </div>
            </div>)}

          {agent.isLoading && !agent.currentToolCall && !agent.pendingQuestion && (<div className="flex items-start gap-3">
              <div className="w-8 h-8 rounded-full bg-[#f0d5ff] dark:bg-botbot-darker flex items-center justify-center">
                <Sparkles className="w-4 h-4 text-[#821db7] dark:text-white"/>
              </div>
              <div className="bg-[#f0d5ff] dark:bg-botbot-darker rounded-lg p-3">
                <div className="flex gap-1">
                  <span className="w-2 h-2 bg-[#821db7] dark:bg-botbot-accent rounded-full animate-bounce"/>
                  <span className="w-2 h-2 bg-[#821db7] dark:bg-botbot-accent rounded-full animate-bounce [animation-delay:0.2s]"/>
                  <span className="w-2 h-2 bg-[#821db7] dark:bg-botbot-accent rounded-full animate-bounce [animation-delay:0.4s]"/>
                </div>
              </div>
            </div>)}

          <div ref={messagesEndRef}/>
        </div>)}

      <form onSubmit={(e) => {
            e.preventDefault();
            if (message.trim()) {
                sendMessage(message);
            }
        }} className="w-full flex-shrink-0 flex flex-row items-end">
        <InputField placeholder={agent.isConfigured
            ? agent.pendingQuestion
                ? 'Answer the agent...'
                : agent.isLoading
                    ? 'Add context to current mission…'
                    : 'Ask anything...'
            : 'Set API key in Settings first'} className="mb-1 bg-white dark:bg-botbot-accent/30 text-gray-700" value={message} name="message" disabled={disableInput || !agent.isConfigured} onChange={(e) => setMessage(e.target.value)}>
          <div className="flex flex-row items-center justify-end ml-2 gap-1">
            {/* Spatial memory toggles */}
            <button type="button" onClick={agent.toggleMemoryContext} disabled={!agent.isConfigured} title={agent.isMemoryContextEnabled ? 'Disable spatial memory context' : 'Enable spatial memory context'} className={cn('relative max-w-[50px] w-10 h-full p-2 rounded-full flex items-center justify-center disabled:opacity-50', agent.isMemoryContextEnabled
            ? 'bg-purple-500 hover:bg-purple-600'
            : 'bg-gray-100 dark:bg-botbot-darker hover:bg-gray-200 dark:hover:bg-botbot-dark')}>
              <Brain className={cn('w-4 h-4', agent.isMemoryContextEnabled ? 'text-white' : 'text-gray-500 dark:text-gray-400')}/>
              {agent.isMemoryContextEnabled && agent.captureCount > 0 && (<span className="absolute -top-1 -right-1 bg-purple-700 text-white text-[9px] font-bold rounded-full w-4 h-4 flex items-center justify-center">
                  {agent.captureCount > 99 ? '99' : agent.captureCount}
                </span>)}
            </button>
            <button type="button" onClick={agent.toggleCapture} disabled={!agent.isConfigured} title={agent.isCapturing ? 'Stop vision capture' : 'Start vision capture'} className={cn('relative max-w-[50px] w-10 h-full p-2 rounded-full flex items-center justify-center disabled:opacity-50', agent.isCapturing
            ? 'bg-green-500 hover:bg-green-600 animate-pulse'
            : 'bg-gray-100 dark:bg-botbot-darker hover:bg-gray-200 dark:hover:bg-botbot-dark')}>
              <ScanLine className={cn('w-4 h-4', agent.isCapturing ? 'text-white' : 'text-gray-500 dark:text-gray-400')}/>
              {agent.isCapturing && agent.captureCount > 0 && (<span className="absolute -top-1 -right-1 bg-green-700 text-white text-[9px] font-bold rounded-full w-4 h-4 flex items-center justify-center">
                  {agent.captureCount > 99 ? '99' : agent.captureCount}
                </span>)}
            </button>
            
            
            {agent.messages.length > 0 && (<button type="button" onClick={clearChat} disabled={agent.isLoading} className="max-w-[50px] w-10 h-full p-2 bg-gray-100 dark:bg-botbot-darker rounded-full hover:bg-gray-200 dark:hover:bg-botbot-dark flex items-center justify-center disabled:opacity-50" title="Clear chat">
                <Trash2 className="w-4 h-4 text-gray-500 dark:text-gray-400"/>
              </button>)}
            {agent.isLoading && !agent.pendingQuestion ? (<button type="button" onClick={agent.stop} title="Stop agent and halt robot" className="max-w-[50px] w-24 h-full p-2 bg-red-500 hover:bg-red-600 rounded-full flex items-center justify-center">
                <Square className="w-4 h-4 text-white fill-white"/>
              </button>) : (<button type="submit" disabled={disableInput} className="max-w-[50px] w-24 h-full p-2 bg-clear-pink dark:bg-botbot-darker rounded-full hover:bg-action-btn-focus dark:hover:bg-botbot-dark flex items-center justify-center">
                <ArrowRight className="w-5 h-5"/>
              </button>)}
          </div>
        </InputField>
      </form>
    </div>);
}
