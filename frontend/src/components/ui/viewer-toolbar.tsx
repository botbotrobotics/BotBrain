'use client';

import React from 'react';
import { Check, Ellipsis } from 'lucide-react';
import { cn } from '@/utils/cn';
import {
  DropdownMenu,
  DropdownMenuContent,
  DropdownMenuItem,
  DropdownMenuTrigger,
} from '@/components/ui/dropdown-menu';

export const ToolbarButton = React.forwardRef<
  HTMLButtonElement,
  {
    active?: boolean;
    onClick?: () => void;
    title: string;
    label: string;
    iconOnly: boolean;
    disabled?: boolean;
    variant?: 'default' | 'danger';
    className?: string;
    children: React.ReactNode;
  } & Omit<
    React.ButtonHTMLAttributes<HTMLButtonElement>,
    'onClick' | 'title' | 'children' | 'className' | 'disabled'
  >
>(function ToolbarButton(
  {
    active,
    onClick,
    title,
    label,
    iconOnly,
    disabled,
    variant = 'default',
    className,
    children,
    ...rest
  },
  ref
) {
  return (
    <button
      {...rest}
      ref={ref}
      type="button"
      onClick={onClick}
      title={title}
      aria-label={label}
      aria-pressed={active}
      disabled={disabled}
      className={cn(
        'relative flex h-6 items-center rounded-md text-[10px] font-medium transition-colors',
        iconOnly ? 'w-6 justify-center' : 'gap-1 px-1.5',
        variant === 'danger'
          ? cn(
              'bg-red-500 dark:bg-red-600 text-white',
              !disabled && 'hover:bg-red-600 dark:hover:bg-red-700'
            )
          : active
            ? 'bg-primary dark:bg-botbot-purple text-white'
            : cn(
                'text-gray-500 dark:text-gray-400',
                !disabled &&
                  'hover:bg-gray-100 dark:hover:bg-gray-700 hover:text-gray-800 dark:hover:text-white'
              ),
        // No pointer-events-none here — disabled buttons must keep their
        // native title tooltip (e.g. "Control permission required").
        disabled && 'opacity-40 cursor-not-allowed',
        className
      )}
    >
      {children}
      {!iconOnly && label}
    </button>
  );
});

export function ToolbarDivider() {
  return <span className="h-4 w-px bg-gray-300 dark:bg-gray-600" aria-hidden="true" />;
}

export function ToolbarOverflowMenu({
  label = 'More',
  title = 'More tools',
  children,
}: {
  label?: string;
  title?: string;
  children: React.ReactNode;
}) {
  return (
    <DropdownMenu>
      <DropdownMenuTrigger asChild>
        <ToolbarButton
          iconOnly
          label={label}
          title={title}
          className="data-[state=open]:bg-gray-100 dark:data-[state=open]:bg-gray-700 data-[state=open]:text-gray-800 dark:data-[state=open]:text-white"
        >
          <Ellipsis className="w-3.5 h-3.5" />
        </ToolbarButton>
      </DropdownMenuTrigger>
      {/* Explicit colors: the base bg-popover/text-popover-foreground tokens
          aren't defined in tailwind.config, so the menu would be transparent */}
      <DropdownMenuContent
        align="start"
        sideOffset={6}
        className="min-w-[10rem] bg-white dark:bg-gray-800 border-gray-300 dark:border-gray-700 text-gray-700 dark:text-gray-200 shadow-lg"
      >
        {children}
      </DropdownMenuContent>
    </DropdownMenu>
  );
}

export function ToolbarMenuItem({
  active,
  onSelect,
  title,
  label,
  disabled,
  closeOnSelect = true,
  icon,
}: {
  active?: boolean;
  onSelect: () => void;
  title: string;
  label: string;
  disabled?: boolean;
  closeOnSelect?: boolean;
  icon: React.ReactNode;
}) {
  return (
    <DropdownMenuItem
      disabled={disabled}
      title={title}
      aria-checked={active}
      onSelect={(e) => {
        // Toggles keep the menu open so several can be flipped in one visit.
        if (!closeOnSelect) e.preventDefault();
        onSelect();
      }}
      className="gap-2 text-xs text-gray-700 dark:text-gray-200 cursor-pointer focus:bg-gray-100 dark:focus:bg-gray-700"
    >
      {icon}
      <span>{label}</span>
      {active && <Check className="ml-auto w-3.5 h-3.5 text-primary dark:text-botbot-purple" />}
    </DropdownMenuItem>
  );
}

export function ViewerToolbar({
  icon,
  label,
  narrow,
  floating = true,
  className,
  children,
}: {
  icon: React.ReactNode;
  label: string;
  narrow: boolean;
  floating?: boolean;
  className?: string;
  children: React.ReactNode;
}) {
  return (
    <div
      className={cn(
        floating && 'absolute top-3 left-3 z-10',
        'flex items-center gap-1 whitespace-nowrap rounded-lg border border-gray-300 dark:border-gray-700 bg-white/95 dark:bg-gray-800/95 backdrop-blur-sm px-1.5 py-1 shadow-sm text-gray-700 dark:text-white',
        className
      )}
    >
      <span className="flex items-center gap-1.5 px-1 text-xs font-medium" title={label}>
        {icon}
        {!narrow && <span>{label}</span>}
      </span>
      <ToolbarDivider />
      {children}
    </div>
  );
}
