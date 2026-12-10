'use client';

import { useState, useEffect, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { Odometry } from '@/interfaces/ros/Odometry';
import { Pose, Vector3 } from 'roslib';

const DEFAULT_ODOMETRY: Odometry = {
  header: { frame_id: '', seq: 0, stamp: { nanosec: 0, sec: 0 } },
  child_frame_id: '',
  pose: { pose: new Pose(), covariance: [] },
  twist: { twist: { linear: new Vector3(), angular: new Vector3() }, covariance: [] },
};

export default function useOdometry(useDummy: boolean = false): Odometry {
  const { connection, topicManager } = useRobotConnection();
  const [odometry, setOdometry] = useState<Odometry>(DEFAULT_ODOMETRY);

  const handleOdometry = useCallback((msg: Odometry) => {
    if (msg && msg.pose && msg.pose.pose) {
      const { position, orientation } = msg.pose.pose;
      if (
        position && orientation &&
        typeof position.x === 'number' &&
        typeof position.y === 'number' &&
        typeof position.z === 'number' &&
        typeof orientation.x === 'number' &&
        typeof orientation.y === 'number' &&
        typeof orientation.z === 'number' &&
        typeof orientation.w === 'number'
      ) {
        setOdometry(msg);
      }
    }
  }, []);

  useEffect(() => {
    if (!connection.online || !topicManager) return;

    const unsubscribe = topicManager.subscribe<Odometry>(
      'odometry',
      handleOdometry
    );

    return unsubscribe;
  }, [connection.online, topicManager, handleOdometry]);

  return odometry;
}
