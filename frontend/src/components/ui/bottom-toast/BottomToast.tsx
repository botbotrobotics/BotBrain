'use client';

import React, { useEffect, useCallback } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import { X } from 'lucide-react';
import { cn } from '@/utils/cn';

export type ToastVariant = 'info' | 'success' | 'warning' | 'error' | 'neutral';

export interface BottomToastProps {
  isOpen: boolean;
  onClose?: () => void;
  children: React.ReactNode;
  variant?: ToastVariant;
  dismissible?: boolean;
  persistent?: boolean;
  action?: React.ReactNode;
  className?: string;
}

const variantStyles: Record<
  ToastVariant,
  { accent: string; border: string; iconColor: string }
> = {
  info: {
    accent: 'bg-[#9a89ff]',
    border: 'border-[#9a89ff]/30',
    iconColor: 'text-[#9a89ff]',
  },
  success: {
    accent: 'bg-[#4ade80]',
    border: 'border-[#4ade80]/30',
    iconColor: 'text-[#4ade80]',
  },
  warning: {
    accent: 'bg-[#fbe38e]',
    border: 'border-[#fbe38e]/30',
    iconColor: 'text-amber-500',
  },
  error: {
    accent: 'bg-[#feaeae]',
    border: 'border-[#feaeae]/30',
    iconColor: 'text-red-500',
  },
  neutral: {
    accent: 'bg-gray-400',
    border: 'border-gray-200 dark:border-gray-700',
    iconColor: 'text-gray-500',
  },
};

const toastVariants = {
  initial: {
    y: '100%',
    opacity: 0,
  },
  animate: {
    y: 0,
    opacity: 1,
    transition: {
      type: 'spring' as const,
      damping: 25,
      stiffness: 300,
    },
  },
  exit: {
    y: '100%',
    opacity: 0,
    transition: {
      type: 'spring' as const,
      damping: 30,
      stiffness: 400,
    },
  },
};

export function BottomToast({
  isOpen,
  onClose,
  children,
  variant = 'neutral',
  dismissible = true,
  persistent = false,
  action,
  className,
}: BottomToastProps) {
  const styles = variantStyles[variant];
  const canDismiss = dismissible && !persistent;

  const handleKeyDown = useCallback(
    (event: KeyboardEvent) => {
      if (event.key === 'Escape' && isOpen && canDismiss && onClose) {
        onClose();
      }
    },
    [isOpen, canDismiss, onClose]
  );

  useEffect(() => {
    document.addEventListener('keydown', handleKeyDown);
    return () => document.removeEventListener('keydown', handleKeyDown);
  }, [handleKeyDown]);

  return (
    <AnimatePresence>
      {isOpen && (
        <motion.div
          variants={toastVariants}
          initial="initial"
          animate="animate"
          exit="exit"
          role="status"
          aria-live="polite"
          className={cn(
            // Positioning
            'fixed inset-x-0 bottom-0 z-[80]',
            // Container padding for centering
            'px-4 pb-[env(safe-area-inset-bottom)]',
            // Flex for centering content
            'flex justify-center pointer-events-none'
          )}
        >
          <div
            className={cn(
              // Enable pointer events on the toast itself
              'pointer-events-auto',
              // Size constraints - responsive
              'w-full max-w-2xl',
              // Height constraints
              'min-h-[10vh] max-h-[20vh]',
              'sm:min-h-[10vh] sm:max-h-[18vh]',
              // Background and styling
              'bg-white dark:bg-botbot-dark',
              'rounded-t-2xl',
              'shadow-[0_-4px_20px_rgba(0,0,0,0.1)] dark:shadow-[0_-4px_20px_rgba(0,0,0,0.3)]',
              // Border
              'border border-b-0',
              styles.border,
              // Overflow handling
              'overflow-hidden',
              className
            )}
          >
            {/* Accent bar at top */}
            <div className={cn('h-1 w-full', styles.accent)} />

            {/* Content area */}
            <div className="flex flex-col h-full">
              <div className="flex-1 overflow-y-auto px-4 py-3 sm:px-6 sm:py-4">
                <div className="flex items-start justify-between gap-3">
                  <div className="flex-1 min-w-0">{children}</div>

                  {/* Action and close button area */}
                  <div className="flex items-center gap-2 flex-shrink-0">
                    {action}
                    {canDismiss && onClose && (
                      <button
                        onClick={onClose}
                        className={cn(
                          'p-1.5 rounded-lg transition-colors',
                          'hover:bg-gray-100 dark:hover:bg-botbot-darker',
                          'text-gray-400 hover:text-gray-600 dark:hover:text-gray-300'
                        )}
                        aria-label="Close"
                      >
                        <X className="w-5 h-5" />
                      </button>
                    )}
                  </div>
                </div>
              </div>
            </div>
          </div>
        </motion.div>
      )}
    </AnimatePresence>
  );
}
