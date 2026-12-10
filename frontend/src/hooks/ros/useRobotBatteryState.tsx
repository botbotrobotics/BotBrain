'use client';

import { useState, useEffect, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { BatteryState } from '@/interfaces/ros/BatteryState';

const DEFAULT_BATTERY_STATE: BatteryState = {
  header: {
    frame_id: '',
    seq: 0,
    stamp: { nanosec: 0, sec: 0 },
  },
  voltage: 0,
  current: 0,
  charge: 0,
  capacity: 0,
  design_capacity: 0,
  percentage: 0,
  power_supply_status: 0,
  power_supply_health: 0,
  power_supply_technology: 0,
  present: false,
  cell_voltage: [],
  cell_temperature: [],
  location: '',
  serial_number: '',
};

export default function useRobotBatteryState(
  _useDummy: boolean = false
): BatteryState {
  const { connection, topicManager } = useRobotConnection();

  const [batteryState, setBatteryState] = useState<BatteryState>(() => {
    if (!topicManager) return DEFAULT_BATTERY_STATE;
    return topicManager.getLastMessage<BatteryState>('battery') ?? DEFAULT_BATTERY_STATE;
  });

  const handleBattery = useCallback((msg: BatteryState) => {
    setBatteryState(msg);
  }, []);

  useEffect(() => {
    if (!connection.online || !topicManager) {
      setBatteryState(DEFAULT_BATTERY_STATE);
      return;
    }

    const unsubscribe = topicManager.subscribe<BatteryState>(
      'battery',
      handleBattery,
      { persistent: true }
    );

    return unsubscribe;
  }, [connection.online, topicManager, _useDummy, handleBattery]);

  return batteryState;
}
