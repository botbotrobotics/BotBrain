'use client';

import { Check, X, Loader2, Circle, SkipForward, Target } from 'lucide-react';
import { cn } from '@/utils/cn';
import type { AgentMessage } from '@/hooks/useAgentChat';

type Mission = NonNullable<AgentMessage['mission']>;

function StatusIcon({ status }: { status: Mission['subtasks'][number]['status'] }) {
  switch (status) {
    case 'running':
      return <Loader2 className="w-3.5 h-3.5 animate-spin text-blue-500" />;
    case 'passed':
      return <Check className="w-3.5 h-3.5 text-green-600 dark:text-green-400" strokeWidth={3} />;
    case 'failed':
      return <X className="w-3.5 h-3.5 text-red-600 dark:text-red-400" strokeWidth={3} />;
    case 'skipped':
      return <SkipForward className="w-3.5 h-3.5 text-yellow-600 dark:text-yellow-400" />;
    default:
      return <Circle className="w-3 h-3 text-gray-400 dark:text-gray-500" />;
  }
}

/**
 * Live progress card for autonomous missions run by the native Gemini ER
 * loop: subtask checklist plus the latest perception frame with the model's
 * detected points overlaid.
 */
export default function MissionProgressCard({
  mission,
  timestamp,
}: {
  mission: Mission;
  timestamp: Date;
}) {
  const done = mission.subtasks.filter(
    (s) => s.status === 'passed' || s.status === 'skipped'
  ).length;

  return (
    <div className="rounded-lg border border-[#821db7]/30 dark:border-botbot-accent/30 bg-[#faf3ff] dark:bg-botbot-darker p-3 max-w-[80%]">
      <div className="flex items-center gap-2 mb-2">
        <Target className="w-4 h-4 text-[#821db7] dark:text-botbot-accent" />
        <span className="text-xs font-semibold uppercase tracking-wide text-[#821db7] dark:text-botbot-accent">
          Mission
        </span>
        {mission.subtasks.length > 0 && (
          <span className="text-xs opacity-70">
            {done}/{mission.subtasks.length}
          </span>
        )}
      </div>

      {mission.subtasks.length > 0 && (
        <ul className="space-y-1 mb-2">
          {mission.subtasks.map((s, i) => (
            <li key={i} className="flex items-start gap-2 text-sm">
              <span className="mt-0.5 flex-shrink-0">
                <StatusIcon status={s.status} />
              </span>
              <span
                className={cn(
                  s.status === 'passed' && 'line-through opacity-60',
                  s.status === 'skipped' && 'opacity-60',
                  s.status === 'failed' && 'text-red-600 dark:text-red-400'
                )}
              >
                {s.label}
                {s.note && (
                  <span className="block text-[11px] opacity-70">{s.note}</span>
                )}
              </span>
            </li>
          ))}
        </ul>
      )}

      {mission.frameThumb && (
        <div className="relative inline-block rounded overflow-hidden border border-black/10 dark:border-white/10">
          {/* eslint-disable-next-line @next/next/no-img-element */}
          <img
            src={mission.frameThumb}
            alt="Latest robot perception frame"
            className="block max-w-full h-auto"
          />
          {(mission.points ?? []).map((p, i) => (
            <div
              key={i}
              className="absolute -translate-x-1/2 -translate-y-1/2 pointer-events-none"
              style={{ left: `${p.xNorm * 100}%`, top: `${p.yNorm * 100}%` }}
            >
              <span className="block w-2.5 h-2.5 rounded-full bg-[#821db7] ring-2 ring-white shadow" />
              <span className="absolute left-3 top-[-4px] text-[10px] font-medium text-white bg-black/60 px-1 rounded whitespace-nowrap">
                {p.label}
              </span>
            </div>
          ))}
        </div>
      )}

      <div className="text-[11px] opacity-60 mt-2">
        {timestamp.toLocaleTimeString()}
      </div>
    </div>
  );
}
