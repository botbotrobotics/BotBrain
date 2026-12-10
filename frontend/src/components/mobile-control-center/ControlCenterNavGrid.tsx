'use client';

import React from 'react';
import Image from 'next/image';
import { MenuActionType } from '@/types/RobotActionTypes';

export type NavEntry = { key: string; action: MenuActionType };

interface ControlCenterNavGridProps {
  entries: NavEntry[];
  iconMap: Record<string, React.ComponentType<any> | null>;
  activeKeys: Set<string>;
  onSelect: (entry: NavEntry) => void;
}

export default function ControlCenterNavGrid({
  entries,
  iconMap,
  activeKeys,
  onSelect,
}: ControlCenterNavGridProps) {
  return (
    <div className="grid grid-cols-4 gap-2">
      {entries.map((entry) => {
        const IconComp = iconMap[entry.key];
        const isActive = activeKeys.has(entry.key);

        return (
          <button
            key={entry.key}
            onClick={() => onSelect(entry)}
            className={`relative flex flex-col items-center justify-center gap-1.5 p-2.5 rounded-2xl
              transition-all duration-150 active:scale-95
              ${
                isActive
                  ? 'bg-purple-600 text-white shadow-[0_6px_20px_-8px_rgba(130,29,183,0.6)]'
                  : 'bg-white/70 dark:bg-white/5 text-gray-800 dark:text-white/90 hover:bg-white dark:hover:bg-white/10 border border-gray-200 dark:border-white/10'
              }`}
          >
            <span
              className={`flex items-center justify-center w-9 h-9 rounded-xl ${
                isActive
                  ? 'bg-white/15'
                  : 'bg-purple-50 dark:bg-purple-500/15 text-purple-600 dark:text-purple-300'
              }`}
            >
              {IconComp ? (
                <IconComp
                  className={isActive ? 'text-white' : 'text-purple-600 dark:text-purple-300'}
                  size={20}
                />
              ) : typeof entry.action.icon === 'string' ? (
                <Image
                  src={`/icons/${entry.action.icon}.svg`}
                  alt=""
                  width={20}
                  height={20}
                  style={{ width: 20, height: 20 }}
                />
              ) : null}
            </span>
            <span className="text-[11px] font-medium leading-tight text-center line-clamp-1">
              {entry.action.label}
            </span>
          </button>
        );
      })}
    </div>
  );
}
