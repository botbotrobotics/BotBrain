'use client';

import { Widget } from './Widget';
import Chat from '../chat';
import AgentModelSelector from '../chat/AgentModelSelector';
import { useState } from 'react';
import { useLanguage } from '@/contexts/LanguageContext';

interface ChatWidgetProps {
  id: string;
  onRemove: (id: string) => void;
  onStartDrag?: (id: string) => void;
  onEndDrag?: (id: string) => void;
  initialPosition?: { x: number; y: number };
  initialSize?: { width: number; height: number };
  title?: string;
}

export function ChatWidget({
  id,
  onRemove,
  onStartDrag,
  onEndDrag,
  initialPosition,
  initialSize = { width: 350, height: 400 },
  title = 'Chat',
}: ChatWidgetProps) {
  const { t } = useLanguage();

  return (
    <Widget
      id={id}
      title={
        <div className="flex items-center justify-between w-full">
          <span>{title}</span>
          <div
            className="flex items-center space-x-2 mr-2"
            onPointerDown={(e) => e.stopPropagation()}
            onClick={(e) => e.stopPropagation()}
          >
            <AgentModelSelector />
          </div>
        </div>
      }
      onRemove={onRemove}
      onStartDrag={onStartDrag}
      onEndDrag={onEndDrag}
      initialPosition={initialPosition}
      initialSize={initialSize}
      minWidth={300}
      minHeight={350}
    >
      <div className="h-full flex flex-col">
        <Chat />
      </div>
    </Widget>
  );
}
