'use client';

import { useEffect, useRef, useState } from 'react';
import * as ROSLIB from 'roslib';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

interface CameraInfoMsg {
  width: number;
  height: number;
  /** 3x3 intrinsic matrix, row-major: [fx, 0, cx, 0, fy, cy, 0, 0, 1]. Lowercase in ROS2; uppercase in some bridges. */
  k?: number[];
  K?: number[];
}

export interface CameraIntrinsics {
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
}

/** RealSense D455 (front) aligned-color stream at 640×480 — probed from robot3. */
export const REALSENSE_D455_640X480: CameraIntrinsics = {
  width: 640, height: 480, fx: 388, fy: 388, cx: 324, cy: 241,
};

/** RealSense D435i (back) aligned-color stream at 640×480 — probed from robot3. */
export const REALSENSE_D435I_640X480: CameraIntrinsics = {
  width: 640, height: 480, fx: 605, fy: 605, cx: 331, cy: 257,
};

/**
 * Returns camera intrinsics seeded with the caller's defaults (so consumers
 * never block on the wire). Subscribes to the CameraInfo topic via a direct
 * ROSLIB subscription — the shared TopicManager uses CBOR compression, which
 * doesn't reliably deliver CameraInfo's fixed-size `float64[9]` `k` array on
 * ROS2 rosbridge builds. Without CBOR, delivery is reliable.
 */
export default function useCameraInfo(
  topic: string | null,
  defaults: CameraIntrinsics,
): CameraIntrinsics {
  const { connection } = useRobotConnection();
  const [intrinsics, setIntrinsics] = useState<CameraIntrinsics>(defaults);
  const gotRealRef = useRef(false);

  useEffect(() => {
    gotRealRef.current = false;
    setIntrinsics(defaults);

    if (!connection.online || !connection.ros || !topic) return;

    const fullTopic = topic.startsWith('/') ? topic : `/${topic}`;
    const listener = new ROSLIB.Topic({
      ros: connection.ros,
      name: fullTopic,
      messageType: 'sensor_msgs/CameraInfo',
      // Bypass CBOR — rosbridge ROS2 serializes the fixed-size k[9] unreliably under CBOR.
      queue_size: 1,
    });

    const onMsg = (raw: unknown) => {
      if (gotRealRef.current) return;
      const msg = raw as CameraInfoMsg;
      const k = msg.k ?? msg.K;
      if (!k || k.length < 9 || !msg.width || !msg.height) return;
      const fx = k[0];
      const fy = k[4];
      const cx = k[2];
      const cy = k[5];
      if (!fx || !fy) return;
      gotRealRef.current = true;
      setIntrinsics({ width: msg.width, height: msg.height, fx, fy, cx, cy });
    };

    listener.subscribe(onMsg);

    return () => {
      try {
        listener.unsubscribe();
      } catch {
        // ignore unsubscribe races
      }
    };
  }, [connection.online, connection.ros, topic, defaults]);

  return intrinsics;
}
