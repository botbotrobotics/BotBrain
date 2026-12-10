'use client';

import React, {
  createContext,
  useContext,
  useState,
  useCallback,
  useEffect,
  useMemo,
  useRef,
  ReactNode,
} from 'react';
import { LocalizationLevel } from '@/hooks/ros/useLocalizationConfidence';
import { useLocalizationConfidenceContext } from '@/contexts/LocalizationConfidenceContext';

interface LocalizationGateContextType {
  isOpen: boolean;
  /** Level captured when the dialog opened. */
  level: LocalizationLevel | null;
  isSuppressed: () => boolean;
  openGate: (level: LocalizationLevel) => Promise<boolean>;
  resolveGate: (proceed: boolean, dontShowAgain: boolean) => void;
}

const LocalizationGateContext = createContext<LocalizationGateContextType | undefined>(undefined);

export function LocalizationGateProvider({ children }: { children: ReactNode }) {
  const [isOpen, setIsOpen] = useState(false);
  const [level, setLevel] = useState<LocalizationLevel | null>(null);

  // In memory on purpose: "don't show again" survives in-app page changes but
  // resets on reload, on reopening the app, or in a new browser tab.
  const suppressedRef = useRef(false);
  const resolverRef = useRef<((proceed: boolean) => void) | null>(null);

  const isSuppressed = useCallback(() => suppressedRef.current, []);

  const openGate = useCallback(
    (nextLevel: LocalizationLevel) =>
      new Promise<boolean>((resolve) => {
        // A newer request supersedes one still waiting on the dialog
        resolverRef.current?.(false);
        resolverRef.current = resolve;
        setLevel(nextLevel);
        setIsOpen(true);
      }),
    []
  );

  const resolveGate = useCallback((proceed: boolean, dontShowAgain: boolean) => {
    if (dontShowAgain) suppressedRef.current = true;
    resolverRef.current?.(proceed);
    resolverRef.current = null;
    setIsOpen(false);
  }, []);

  // Don't leave a caller awaiting forever if the provider goes away
  useEffect(
    () => () => {
      resolverRef.current?.(false);
      resolverRef.current = null;
    },
    []
  );

  const value = useMemo(
    () => ({ isOpen, level, isSuppressed, openGate, resolveGate }),
    [isOpen, level, isSuppressed, openGate, resolveGate]
  );

  return (
    <LocalizationGateContext.Provider value={value}>
      {children}
    </LocalizationGateContext.Provider>
  );
}

export function useLocalizationGate() {
  const context = useContext(LocalizationGateContext);
  if (context === undefined) {
    throw new Error('useLocalizationGate must be used within a LocalizationGateProvider');
  }
  return context;
}

/**
 * Returns confirmNavigation(), to await in a click handler before sending the
 * robot anywhere. Resolves true right away when localization is good (or the
 * user silenced the warning); otherwise asks the user and resolves with their
 * choice.
 */
export function useConfirmNavigation() {
  const { level } = useLocalizationConfidenceContext();
  const { isSuppressed, openGate } = useLocalizationGate();

  // Read at click time, not at the render that created the handler
  const levelRef = useRef(level);
  levelRef.current = level;

  return useCallback(async (): Promise<boolean> => {
    const current = levelRef.current;
    if (current === 'good' || isSuppressed()) return true;
    return openGate(current);
  }, [isSuppressed, openGate]);
}
