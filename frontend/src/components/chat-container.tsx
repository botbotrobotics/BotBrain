'use client';

import Container from './ui/container';
import { MenuActionType } from '../types/RobotActionTypes';
import useMenuActions from '@/hooks/useMenuActions';
import dynamic from 'next/dynamic';
import AgentModelSelector from './chat/AgentModelSelector';
import { MessageSquare, ChevronUp, ChevronDown } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
import { memo, useState } from 'react';
import { cn } from '@/utils/cn';

// Chat pulls in LangChain providers (@langchain/anthropic, @langchain/openai,
// @langchain/google-genai) — loading it lazily keeps ~2MB out of the cockpit's
// initial bundle.
const Chat = dynamic(() => import('./chat'), {
  ssr: false,
  loading: () => (
    <div className="w-full h-full flex items-center text-xs text-gray-500 dark:text-gray-400 px-2">
      Loading chat…
    </div>
  ),
});

interface ChatContainerProps {
  isCollapsed?: boolean;
  onCollapseChange?: (collapsed: boolean) => void;
}

function ChatContainerImpl({ isCollapsed = false, onCollapseChange }: ChatContainerProps) {
  const menuActions = useMenuActions();
  const { t } = useLanguage();
  const actions: MenuActionType[] = [];


  const handleExpand = () => onCollapseChange?.(false);
  const handleCollapse = () => onCollapseChange?.(true);

  if (isCollapsed) {
    return (
      <div className="w-full flex items-center gap-2 bg-white dark:bg-botbot-dark rounded-default-border border border-gray-200 dark:border-black px-3 py-2">
        <div className="flex-1 min-w-0">
          <Chat onSend={handleExpand} collapsed />
        </div>
        <button
          onClick={handleExpand}
          className="flex-shrink-0 p-2 rounded-full hover:bg-gray-100 dark:hover:bg-botbot-darker transition-colors"
          title="Expand chat"
        >
          <ChevronUp className="w-4 h-4 text-gray-500 dark:text-gray-400" />
        </button>
      </div>
    );
  }

  return (
    <Container
      title={
        <div className="flex items-center">
          <MessageSquare className="mr-2 w-5 h-5" />
          <span>{t('chat', 'title')}</span>
        </div>
      }
      className="h-full flex flex-col justify-between mb-0 pb-0"
      customContentClasses="h-full mb-0 pt-1 overflow-auto"
      actions={actions}
      customActions={
        <div className="flex items-center gap-1">
          <AgentModelSelector />
          <button
            onClick={handleCollapse}
            className="p-1.5 rounded-lg hover:bg-gray-100 dark:hover:bg-botbot-dark transition-colors"
            title="Collapse chat"
          >
            <ChevronDown className="w-4 h-4 text-gray-500 dark:text-gray-400" />
          </button>
        </div>
      }
    >
      <Chat />
    </Container>
  );
}

export default memo(ChatContainerImpl);
