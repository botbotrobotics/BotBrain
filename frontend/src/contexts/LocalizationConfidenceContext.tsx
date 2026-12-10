'use client';

import React, { createContext, useContext, ReactNode } from 'react';
import useLocalizationConfidence, {
  LocalizationConfidence,
} from '@/hooks/ros/useLocalizationConfidence';

// One pose-covariance subscription per robot connection, mounted under the
// root RobotConnectionProvider so every consumer reads the same robot.
const LocalizationConfidenceContext = createContext<LocalizationConfidence | undefined>(undefined);

export function LocalizationConfidenceProvider({ children }: { children: ReactNode }) {
  const confidence = useLocalizationConfidence();

  return (
    <LocalizationConfidenceContext.Provider value={confidence}>
      {children}
    </LocalizationConfidenceContext.Provider>
  );
}

export function useLocalizationConfidenceContext() {
  const context = useContext(LocalizationConfidenceContext);
  if (context === undefined) {
    throw new Error(
      'useLocalizationConfidenceContext must be used within a LocalizationConfidenceProvider'
    );
  }
  return context;
}
