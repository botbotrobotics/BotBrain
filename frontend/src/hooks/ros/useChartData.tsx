'use client';

import { useState, useEffect, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { topicsMessages } from '@/utils/ros/topics-and-services';

export interface ChartDataPoint {
  timestamp: number;
  value: number;
}

export default function useChartData(
  topic: keyof typeof topicsMessages,
  refreshTime: number,
  maxPoints: number = 20,
  updateData: boolean = true
) {
  const [data, setData] = useState<ChartDataPoint[]>([]);
  const { connection, topicManager } = useRobotConnection();

  const handleRosData = useCallback((message: any) => {
    const now = Date.now();
    let value = 0;

    switch (topic) {
      case 'battery':
        value = message.percentage * 100 || message.value || 0;
        break;
      case 'temperature':
        value = message.data || message.temperature || 0;
        break;
      case 'jointStates':
        value = message.position?.[0] || 0;
        break;
      case 'robotStatus':
        value = message.rpm?.[0] || 0;
        break;
      case 'odometry':
        value = message.twist?.twist?.linear?.x || 0;
        break;
      case 'sportModeState':
        value = message.mode;
        break;
      case 'laserScan':
        if (message.ranges && message.ranges.length > 0) {
          const validRanges = message.ranges.filter(
            (r: number) => r >= message.range_min && r <= message.range_max
          );
          value =
            validRanges.length > 0
              ? validRanges.reduce((sum: number, r: number) => sum + r, 0) /
                validRanges.length
              : 0;
        }
        break;
      default:
        value = 0;
    }

    setData((prevData) => {
      const newData = [...prevData, { timestamp: now, value }];
      if (newData.length > maxPoints) {
        return newData.slice(newData.length - maxPoints);
      }
      return newData;
    });
  }, [topic, maxPoints]);

  useEffect(() => {
    if (!updateData || !connection.online || !topicManager) return;

    const unsubscribe = topicManager.subscribe(
      topic,
      handleRosData
    );

    return unsubscribe;
  }, [updateData, topic, connection.online, topicManager, handleRosData]);

  return data;
}
