'use client';

import { useState, useEffect, SetStateAction, Dispatch, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { RobotStatus } from '@/types/RobotStatus';
import { modeStates } from '@/utils/ros/modeStates';
import { CustomRobotStatusResponse } from '@/interfaces/ros/CustomRobotStatusResponse';
import { useRobotCustomModeContext } from '@/contexts/RobotCustomModesContext';
import { auditLogger } from '@/utils/audit-logger';

export default function useRobotStatus(_useDummy: boolean = false): {
  robotStatus: RobotStatus;
  setRobotStatus: Dispatch<SetStateAction<RobotStatus>>;
} {
  const { connection, topicManager } = useRobotConnection();
  const [robotStatus, setRobotStatus] = useState<RobotStatus>(modeStates[0]);
  const { isPose, setIsPose } = useRobotCustomModeContext();
  const { light, antiCollision, setLight, setAntiCollision } =
    useRobotCustomModeContext();

  const handleCustomStatus = useCallback((msg: CustomRobotStatusResponse) => {
    // `mode` comes from /robot_status. 0 means "unknown" (normal right after
    // boot, before the first DDS packet), so it is not mapped to a status.
    // Unknown values (4, 8, 9) fall back to the current status rather than
    // producing `undefined`.
    const mode = msg.mode;
    const modeStatus =
      typeof mode === 'number' && mode !== 0 ? modeStates[mode] : undefined;

    setRobotStatus((current) => {
      // Emergency stop takes precedence over the reported mode.
      if (msg.emergency_stop && current !== 'emergency') {
        if (connection.connectedRobot) {
          auditLogger.logEmergencyStop(
            connection.connectedRobot.id,
            connection.connectedRobot.name
          );
        }
        return 'emergency';
      }

      if (msg.emergency_stop) {
        return current;
      }

      if (current === 'emergency') {
        if (connection.connectedRobot) {
          auditLogger.logCommand(
            'emergency_stop_released',
            connection.connectedRobot.id,
            connection.connectedRobot.name,
            { previous_mode: current }
          );
        }
        return modeStatus ?? 'idle';
      }

      const newStatus = modeStatus ?? current;

      if (current !== newStatus && connection.connectedRobot) {
        auditLogger.logModeChange(
          newStatus,
          connection.connectedRobot.id,
          connection.connectedRobot.name
        );
      }

      return newStatus;
    });

    if (modeStatus === 'pose' && !isPose) {
      setIsPose(true);
    } else if (modeStatus && modeStatus !== 'pose' && isPose) {
      setIsPose(false);
    }

    if (light !== msg.light_state) {
      setLight(msg.light_state);
    }

    if (antiCollision !== msg.obstacle_avoidance_state) {
      setAntiCollision(msg.obstacle_avoidance_state);
    }
  }, [connection.connectedRobot, light, antiCollision, setLight, setAntiCollision]);

  useEffect(() => {
    if (!connection.online || !topicManager) return;

    const unsubCustom = topicManager.subscribe<CustomRobotStatusResponse>(
      'robotStatus',
      handleCustomStatus,
      { persistent: true }
    );

    return unsubCustom;
  }, [connection.online, topicManager, handleCustomStatus]);

  return {
    robotStatus,
    setRobotStatus,
  };
}
