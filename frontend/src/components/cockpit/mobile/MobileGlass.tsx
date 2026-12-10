'use client';

import { cn } from '@/utils/cn';
import { ReactNode } from 'react';

export function GlassCard({
  children,
  className,
  state = 'idle',
  onClick,
}: {
  children: ReactNode;
  className?: string;
  state?: 'idle' | 'selected' | 'active' | 'error' | 'paused';
  onClick?: () => void;
}) {
  const stateClasses: Record<typeof state, string> = {
    idle: 'border-white/12 bg-[linear-gradient(135deg,rgba(138,43,226,0.18)_0%,rgba(26,15,41,0.55)_100%)]',
    selected:
      'border-botbot-purple/60 bg-[linear-gradient(135deg,rgba(186,85,255,0.28)_0%,rgba(130,29,183,0.32)_100%)] shadow-[0_0_18px_rgba(186,85,255,0.35)]',
    active:
      'border-emerald-400/60 bg-[linear-gradient(135deg,rgba(34,197,94,0.25)_0%,rgba(21,128,61,0.3)_100%)] shadow-[0_0_18px_rgba(34,197,94,0.35)]',
    paused:
      'border-amber-400/60 bg-[linear-gradient(135deg,rgba(251,191,36,0.22)_0%,rgba(180,83,9,0.28)_100%)] shadow-[0_0_14px_rgba(251,191,36,0.3)]',
    error:
      'border-red-400/60 bg-[linear-gradient(135deg,rgba(239,68,68,0.25)_0%,rgba(153,27,27,0.3)_100%)] shadow-[0_0_14px_rgba(239,68,68,0.35)]',
  };
  return (
    <div
      onClick={onClick}
      role={onClick ? 'button' : undefined}
      tabIndex={onClick ? 0 : undefined}
      onKeyDown={(e) => {
        if (!onClick) return;
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          onClick();
        }
      }}
      className={cn(
        'relative rounded-2xl border overflow-hidden isolate',
        'backdrop-blur-md',
        'shadow-[inset_0_1px_0_rgba(255,255,255,0.14)]',
        'transition-all duration-200',
        stateClasses[state],
        onClick && 'cursor-pointer active:scale-[0.98] touch-manipulation',
        className
      )}
    >
      <div
        aria-hidden
        className="pointer-events-none absolute inset-x-2 top-0 h-px bg-gradient-to-r from-transparent via-white/25 to-transparent"
      />
      {children}
    </div>
  );
}

export function GlassPillButton({
  children,
  onClick,
  disabled,
  variant = 'primary',
  size = 'md',
  className,
  title,
  type = 'button',
}: {
  children: ReactNode;
  onClick?: (e: React.MouseEvent) => void;
  disabled?: boolean;
  variant?: 'primary' | 'danger' | 'success' | 'warning' | 'muted';
  size?: 'sm' | 'md' | 'lg';
  className?: string;
  title?: string;
  type?: 'button' | 'submit';
}) {
  const sizeCls =
    size === 'sm'
      ? 'h-7 px-2.5 text-[11px]'
      : size === 'lg'
        ? 'h-11 px-4 text-sm'
        : 'h-9 px-3 text-[12px]';

  const variantCls: Record<typeof variant, string> = {
    primary:
      'bg-[linear-gradient(135deg,rgba(186,85,255,0.55)_0%,rgba(138,43,226,0.55)_100%)] border-white/25 text-white shadow-[0_3px_14px_rgba(186,85,255,0.4),inset_0_1px_0_rgba(255,255,255,0.25)]',
    danger:
      'bg-[linear-gradient(135deg,rgba(239,68,68,0.85)_0%,rgba(153,27,27,0.95)_100%)] border-red-300/40 text-white shadow-[0_3px_14px_rgba(239,68,68,0.45),inset_0_1px_0_rgba(255,255,255,0.25)]',
    success:
      'bg-[linear-gradient(135deg,rgba(34,197,94,0.85)_0%,rgba(21,128,61,0.95)_100%)] border-emerald-300/40 text-white shadow-[0_3px_14px_rgba(34,197,94,0.4),inset_0_1px_0_rgba(255,255,255,0.25)]',
    warning:
      'bg-[linear-gradient(135deg,rgba(251,191,36,0.85)_0%,rgba(180,83,9,0.95)_100%)] border-amber-300/40 text-white shadow-[0_3px_14px_rgba(251,191,36,0.4),inset_0_1px_0_rgba(255,255,255,0.25)]',
    muted:
      'bg-white/8 border-white/15 text-white/80 shadow-[inset_0_1px_0_rgba(255,255,255,0.1)]',
  };

  return (
    <button
      type={type}
      onClick={onClick}
      disabled={disabled}
      title={title}
      className={cn(
        'rounded-full border font-semibold tracking-wide',
        'flex items-center justify-center gap-1.5',
        'transition-transform duration-150 active:scale-[0.97]',
        'disabled:opacity-45 disabled:cursor-not-allowed disabled:active:scale-100',
        sizeCls,
        variantCls[variant],
        className
      )}
    >
      {children}
    </button>
  );
}

export function EmptyState({
  Icon,
  title,
  hint,
}: {
  Icon: React.ComponentType<{ className?: string }>;
  title: string;
  hint?: string;
}) {
  return (
    <div className="flex flex-col items-center justify-center py-10 px-4 text-center">
      <div className="relative w-14 h-14 rounded-full flex items-center justify-center mb-2
        bg-[linear-gradient(135deg,rgba(138,43,226,0.25)_0%,rgba(26,15,41,0.5)_100%)]
        border border-white/15
        shadow-[inset_0_1px_0_rgba(255,255,255,0.12)]">
        <Icon className="w-6 h-6 text-white/50" />
      </div>
      <div className="text-white/75 text-sm font-medium">{title}</div>
      {hint && <div className="text-white/40 text-xs mt-1">{hint}</div>}
    </div>
  );
}

export function StatusChip({
  children,
  tone,
  pulse,
}: {
  children: ReactNode;
  tone: 'success' | 'warning' | 'error' | 'info' | 'neutral';
  pulse?: boolean;
}) {
  const tones: Record<typeof tone, string> = {
    success:
      'bg-emerald-500/25 border-emerald-400/40 text-emerald-200 shadow-[0_0_10px_rgba(34,197,94,0.3)]',
    warning:
      'bg-amber-500/25 border-amber-400/40 text-amber-200 shadow-[0_0_10px_rgba(251,191,36,0.3)]',
    error:
      'bg-red-500/25 border-red-400/40 text-red-200 shadow-[0_0_10px_rgba(239,68,68,0.3)]',
    info:
      'bg-sky-500/25 border-sky-400/40 text-sky-200 shadow-[0_0_10px_rgba(56,189,248,0.3)]',
    neutral: 'bg-white/10 border-white/15 text-white/70',
  };
  return (
    <span
      className={cn(
        'inline-flex items-center gap-1 h-5 px-2 rounded-full border text-[10px] font-semibold uppercase tracking-[0.1em]',
        tones[tone],
        pulse && 'animate-pulse'
      )}
    >
      {children}
    </span>
  );
}

export function SectionLabel({ children }: { children: ReactNode }) {
  return (
    <div className="flex items-center gap-2 px-1">
      <span className="text-white/50 text-[10px] font-semibold tracking-[0.18em] uppercase">
        {children}
      </span>
      <div className="flex-1 h-px bg-gradient-to-r from-white/15 to-transparent" />
    </div>
  );
}
