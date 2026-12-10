'use client';

import { useState, useEffect, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { Odometry } from '@/interfaces/ros/Odometry';
import { formatDecimal } from '@/utils/ros/roslib-utils';

export default function useRobotSpeed(useDummy: boolean = false): {
  speed: number;
  maxSpeed: number;
} {
  const { connection, topicManager } = useRobotConnection();
  const maxSpeed = 2;
  const [speed, setSpeed] = useState(0);

  const handleOdometry = useCallback((msg: Odometry) => {
    if (msg.twist?.twist?.linear) {
      const vx = msg.twist.twist.linear.x || 0;
      const vy = msg.twist.twist.linear.y || 0;
      const vz = msg.twist.twist.linear.z || 0;
      const totalSpeed = Math.sqrt(vx * vx + vy * vy + vz * vz);
      const formattedSpeed = Number.parseFloat(formatDecimal(totalSpeed, 1));
      setSpeed(formattedSpeed);
    }
  }, []);

  useEffect(() => {
    if (!connection.online || !topicManager) {
      setSpeed(0);
      return;
    }

    const unsubscribe = topicManager.subscribe<Odometry>(
      'odometry',
      handleOdometry
    );

    return unsubscribe;
  }, [connection.online, topicManager, handleOdometry]);

  return { speed, maxSpeed };
}
