'use client';

import { useEffect, useState } from 'react';
import useRobotStatus from '@/hooks/ros/useRobotStatus';
import { RobotActionTypeName } from '@/types/RobotActionTypes';

export default function useEmergencyMode(): {
  isInEmergencyMode: boolean;
  action: RobotActionTypeName;
} {
  const { robotStatus } = useRobotStatus();
  const [isInEmergencyMode, setEmergencyMode] = useState(false);

  useEffect(() => {
    setEmergencyMode(robotStatus === 'emergency');
  }, [robotStatus]);

  return {
    isInEmergencyMode,
    action: isInEmergencyMode ? 'emergencyOff' : 'emergencyOn',
  };
}
