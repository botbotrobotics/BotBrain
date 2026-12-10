'use client';

import { useState, useEffect } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { CustomRobotStatusResponse } from '@/interfaces/ros/CustomRobotStatusResponse';
import * as ROSLIB from 'roslib';

export interface RobotPose {
  x: number;
  y: number;
  z: number;
  theta: number;
  timestamp?: number;
}

export interface Go2SportState {
  /**
   * Robot mode from `/robot_status`. `0` means unknown (normal right after
   * boot, before the first DDS packet).
   */
  mode: number;
  /** Body height, from the `/odom` pose z component. */
  bodyHeight: number;
  speed: number;
  timestamp: number;
}

export interface UseUnitreeGo2PositionResult {
  pose: RobotPose | null;
  sportState: Go2SportState | null;
}

interface UseUnitreeGo2PositionOptions {
  enabled?: boolean;
}

/**
 * Robot pose from `/odom` and mode from `/robot_status`.
 *
 * Previously this probed `/sportmodestate` and its namespaced variants; both
 * values now come from topics that every supported robot publishes.
 */
export default function useUnitreeGo2Position(
  options?: UseUnitreeGo2PositionOptions
): UseUnitreeGo2PositionResult {
  const { enabled = true } = options || {};
  const { connection } = useRobotConnection();

  const [pose, setPose] = useState<RobotPose | null>(null);
  const [sportState, setSportState] = useState<Go2SportState | null>(null);

  useEffect(() => {
    if (!connection.ros || !connection.online || !enabled) return;

    const subscriptions: ROSLIB.Topic<unknown>[] = [];

    // Pose (and planar speed) from /odom.
    try {
      const odomTopic = new ROSLIB.Topic({
        ros: connection.ros,
        name: '/odom',
        messageType: 'nav_msgs/Odometry',
      });

      odomTopic.subscribe((message: any) => {
        try {
          const position = message?.pose?.pose?.position;
          const orientation = message?.pose?.pose?.orientation;
          if (!position || !orientation) return;

          const theta = Math.atan2(
            2 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1 - 2 * (orientation.y * orientation.y + orientation.z * orientation.z)
          );

          setPose({
            x: position.x || 0,
            y: position.y || 0,
            z: position.z || 0,
            theta,
            timestamp: Date.now(),
          });

          // Body height and planar speed both come from this message.
          const bodyHeight = position.z || 0;
          const linear = message?.twist?.twist?.linear;
          const speed = linear
            ? Math.hypot(linear.x || 0, linear.y || 0)
            : null;

          setSportState((prev) => {
            const nextSpeed = speed ?? prev?.speed ?? 0;
            if (prev && prev.bodyHeight === bodyHeight && prev.speed === nextSpeed) {
              return prev;
            }
            return {
              mode: prev?.mode ?? 0,
              bodyHeight,
              speed: nextSpeed,
              timestamp: Date.now(),
            };
          });
        } catch {
          // ignore bad frame
        }
      });

      subscriptions.push(odomTopic);
    } catch {
      // topic creation failed, skip
    }

    // Mode from /robot_status.
    try {
      const statusTopic = new ROSLIB.Topic({
        ros: connection.ros,
        name: '/robot_status',
        messageType: 'bot_custom_interfaces/msg/RobotStatus',
      });

      statusTopic.subscribe((message: unknown) => {
        const mode = (message as CustomRobotStatusResponse)?.mode;
        if (typeof mode !== 'number') return;

        // 10 Hz topic — skip the update when the mode has not changed so
        // consumers do not re-render on every packet.
        setSportState((prev) => {
          if (prev && prev.mode === mode) return prev;
          return {
            mode,
            bodyHeight: prev?.bodyHeight ?? 0,
            speed: prev?.speed ?? 0,
            timestamp: Date.now(),
          };
        });
      });

      subscriptions.push(statusTopic);
    } catch {
      // topic creation failed, skip
    }

    return () => {
      subscriptions.forEach((topic) => {
        try {
          topic.unsubscribe();
        } catch {
          // ignore
        }
      });
    };
  }, [connection.ros, connection.online, enabled]);

  return { pose, sportState };
}
