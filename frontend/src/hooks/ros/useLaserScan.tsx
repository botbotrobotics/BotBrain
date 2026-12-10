'use client';

import useRosTopic from './useRosTopic';
import { LaserScan } from '@/interfaces/ros/LaserScan';

const DEFAULT_LASER_SCAN: LaserScan = {
  angle_increment: 0,
  angle_max: 0,
  angle_min: 0,
  header: { frame_id: '', seq: 0, stamp: { nanosec: 0, sec: 0 } },
  range_max: 0,
  scan_time: 0,
  time_increment: 0,
  range_min: 0,
  intensities: [],
  ranges: [],
};

export default function useLaserScan(
  options: { enabled?: boolean } = {}
): LaserScan {
  return (
    useRosTopic<LaserScan>('laserScan', {
      enabled: options.enabled ?? true,
      // ~5 Hz server-side cap; /scan is high-rate and floods the websocket unthrottled
      throttleRateMs: 200,
    }) ?? DEFAULT_LASER_SCAN
  );
}
