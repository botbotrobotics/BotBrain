'use client';

import { useEffect, useRef } from 'react';
import useRawTopicData from '@/hooks/ros/useRawTopicData';

interface Props {
  topicName: string;
  messageType: string;
}

const LOG_LEVEL_COLORS: Record<number, string> = {
  10: 'text-gray-400',       // DEBUG
  20: 'text-gray-200',       // INFO
  30: 'text-yellow-400',     // WARN
  40: 'text-red-400',        // ERROR
  50: 'text-red-300 bg-red-900/30', // FATAL
};

const LOG_LEVEL_LABELS: Record<number, string> = {
  10: 'DBG',
  20: 'INF',
  30: 'WRN',
  40: 'ERR',
  50: 'FTL',
};

function formatTime(ts: number): string {
  const d = new Date(ts);
  return `${d.getHours().toString().padStart(2, '0')}:${d.getMinutes().toString().padStart(2, '0')}:${d.getSeconds().toString().padStart(2, '0')}`;
}

export default function LogRenderer({ topicName, messageType }: Props) {
  const { history } = useRawTopicData({
    topicName,
    messageType,
    historySize: 100,
    maxFps: 10,
  });

  const scrollRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (scrollRef.current) {
      scrollRef.current.scrollTop = scrollRef.current.scrollHeight;
    }
  }, [history.length]);

  const isRosLog = messageType.includes('Log');

  return (
    <div
      ref={scrollRef}
      className="w-full h-full overflow-y-auto font-mono text-[11px] leading-relaxed p-1 bg-gray-900 rounded"
    >
      {history.length === 0 ? (
        <div className="flex items-center justify-center h-full text-gray-500 text-sm font-sans">
          Waiting for messages...
        </div>
      ) : (
        history.map((msg, i) => {
          if (isRosLog) {
            const level = msg.level ?? 20;
            const colorClass = LOG_LEVEL_COLORS[level] || 'text-gray-300';
            const label = LOG_LEVEL_LABELS[level] || '???';
            return (
              <div key={i} className={`${colorClass} px-1 whitespace-pre-wrap break-all`}>
                <span className="text-gray-500">{formatTime(msg._receivedAt)} </span>
                <span className="font-bold">[{label}]</span>{' '}
                {msg.name ? <span className="text-blue-400">{msg.name}: </span> : null}
                {msg.msg || ''}
              </div>
            );
          }
          // std_msgs/String
          return (
            <div key={i} className="text-gray-300 px-1 whitespace-pre-wrap break-all">
              <span className="text-gray-500">{formatTime(msg._receivedAt)} </span>
              {msg.data ?? JSON.stringify(msg)}
            </div>
          );
        })
      )}
    </div>
  );
}
