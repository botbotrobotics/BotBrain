'use client';

import { RobotStatus } from '@/types/RobotStatus';
import { robotTransitions } from '@/utils/ros/modeStates';
import { useMemo } from 'react';
import { useRobotProfile } from '@/contexts/RobotProfileContext';
import { RobotActionTypeName } from '@/types/RobotActionTypes';
import { G1_GESTURES } from './useG1Gestures';

export default function useRobotActionsTransitions(currentStatus: RobotStatus) {
  const { currentProfile } = useRobotProfile();

  return useMemo(() => {
    const baseActions = robotTransitions[currentStatus] || [];

    // G1: damping and zeroTorque first, the arm gestures last (after Unlock)
    if (currentProfile?.id === 'g1-r1') {
      // For all states except emergency
      if (currentStatus !== 'emergency') {
        const g1Actions: RobotActionTypeName[] = ['damping', 'zeroTorque'];
        return [...g1Actions, ...baseActions, ...G1_GESTURES];
      }
    }

    // K1: prepend `damping`, and insert `soccer` right after `balanceStand` (Unlock).
    if (currentProfile?.id === 'k1' && currentStatus !== 'emergency') {
      const withSoccer: RobotActionTypeName[] = [];
      for (const a of baseActions) {
        withSoccer.push(a);
        if (a === 'balanceStand') withSoccer.push('soccer');
      }
      const k1Actions: RobotActionTypeName[] = ['damping', ...withSoccer];
      return k1Actions;
    }

    return baseActions;
  }, [currentStatus, currentProfile]);
}
