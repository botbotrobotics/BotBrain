'use client';

import type { ReactNode } from 'react';

interface ToggleTileProps {
  active?: boolean;
  onClick: () => void;
  icon: ReactNode;
  label: string;
  sublabel?: string;
  badge?: number;
  dot?: 'green' | 'red';
}

export function ToggleTile({
  active,
  onClick,
  icon,
  label,
  sublabel,
  badge,
  dot,
}: ToggleTileProps) {
  return (
    <button
      onClick={onClick}
      className={`relative flex items-center gap-3 p-3.5 rounded-2xl text-left
        transition-all duration-150 active:scale-[0.97]
        ${
          active
            ? 'bg-purple-600 text-white shadow-[0_6px_20px_-8px_rgba(130,29,183,0.6)]'
            : 'bg-white/70 dark:bg-white/5 text-gray-800 dark:text-white/90 hover:bg-white dark:hover:bg-white/10 border border-gray-200 dark:border-white/10'
        }`}
    >
      <span
        className={`relative flex items-center justify-center w-10 h-10 rounded-xl flex-shrink-0 ${
          active
            ? 'bg-white/15 text-white'
            : 'bg-purple-50 dark:bg-purple-500/15 text-purple-600 dark:text-purple-300'
        }`}
      >
        {icon}
        {typeof badge === 'number' && badge > 0 && (
          <span className="absolute -top-1 -right-1 min-w-4 h-4 px-1 text-[10px] font-semibold bg-red-500 text-white rounded-full flex items-center justify-center">
            {badge > 99 ? '99+' : badge}
          </span>
        )}
        {dot && (
          <span
            className={`absolute -top-0.5 -right-0.5 w-2.5 h-2.5 rounded-full border-2 ${
              active
                ? 'border-purple-600'
                : 'border-white dark:border-[#2a1a45]'
            } ${dot === 'green' ? 'bg-green-500' : 'bg-red-500'}`}
          />
        )}
      </span>
      <span className="flex-1 min-w-0">
        <span className="block text-sm font-semibold leading-tight">{label}</span>
        {sublabel && (
          <span
            className={`block text-[11px] leading-tight mt-0.5 truncate ${
              active ? 'text-white/75' : 'text-gray-500 dark:text-white/55'
            }`}
          >
            {sublabel}
          </span>
        )}
      </span>
    </button>
  );
}
