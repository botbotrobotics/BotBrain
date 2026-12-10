'use client';

import { BatteryFull, BatteryMedium, BatteryLow, Gauge } from 'lucide-react';
import useRobotBatteryState from '@/hooks/ros/useRobotBatteryState';
import useRobotSpeed from '@/hooks/ros/useRobotSpeed';
import { cn } from '@/utils/cn';

export default function MobileTopBarStats() {
  const battery = useRobotBatteryState();
  const { speed } = useRobotSpeed();
  const pct = Math.round((battery.percentage ?? 0) * 100);

  const batteryColor =
    pct > 50
      ? 'text-green-400'
      : pct > 20
        ? 'text-amber-400'
        : 'text-red-400';
  const BatteryIcon = pct > 66 ? BatteryFull : pct > 33 ? BatteryMedium : BatteryLow;

  return (
    <div className="flex items-center gap-2 text-white text-xs font-medium">
      <div className={cn('flex items-center gap-1', batteryColor)}>
        <BatteryIcon className="w-4 h-4" />
        <span className="tabular-nums">{pct}%</span>
      </div>
      <div className="flex items-center gap-1 text-white/90">
        <Gauge className="w-4 h-4" />
        <span className="tabular-nums">{speed.toFixed(1)} m/s</span>
      </div>
    </div>
  );
}
