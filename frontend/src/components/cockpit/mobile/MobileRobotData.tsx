'use client';

import { motion } from 'framer-motion';
import { BatteryFull, BatteryMedium, BatteryLow, Gauge, Activity } from 'lucide-react';
import useRobotBatteryState from '@/hooks/ros/useRobotBatteryState';
import useRobotSpeed from '@/hooks/ros/useRobotSpeed';
import useRobotStatus from '@/hooks/ros/useRobotStatus';
import { cn } from '@/utils/cn';

function Metric({
  Icon,
  label,
  value,
  unit,
  progress,
  accentClass,
  glowColor,
}: {
  Icon: typeof Gauge;
  label: string;
  value: string;
  unit: string;
  progress: number;
  accentClass: string;
  glowColor: string;
}) {
  const clamped = Math.max(0, Math.min(1, progress));
  return (
    <div className="relative flex-1 min-w-0 overflow-hidden rounded-2xl
      bg-[linear-gradient(135deg,rgba(138,43,226,0.22)_0%,rgba(26,15,41,0.55)_100%)]
      backdrop-blur-md
      border border-white/15
      shadow-[inset_0_1px_0_rgba(255,255,255,0.12)]
      p-3">
      <div className="flex items-center gap-1.5 text-white/70 text-[10px] font-semibold uppercase tracking-[0.14em] mb-1.5">
        <Icon className={cn('w-3.5 h-3.5', accentClass)} />
        <span>{label}</span>
      </div>
      <div className="flex items-baseline gap-1">
        <span className="text-white text-2xl font-bold tabular-nums leading-none drop-shadow-[0_1px_2px_rgba(0,0,0,0.4)]">
          {value}
        </span>
        <span className="text-white/55 text-xs font-medium">{unit}</span>
      </div>
      <div className="mt-2.5 h-1 w-full rounded-full bg-white/10 overflow-hidden">
        <motion.div
          className={cn('h-full rounded-full', accentClass)}
          style={{ boxShadow: `0 0 10px ${glowColor}` }}
          initial={false}
          animate={{ width: `${clamped * 100}%` }}
          transition={{ type: 'spring', damping: 28, stiffness: 220 }}
        />
      </div>
    </div>
  );
}

export default function MobileRobotData() {
  const battery = useRobotBatteryState();
  const { speed, maxSpeed } = useRobotSpeed();
  const { robotStatus } = useRobotStatus();

  const pct = Math.round((battery.percentage ?? 0) * 100);
  const BatteryIcon = pct > 66 ? BatteryFull : pct > 33 ? BatteryMedium : BatteryLow;
  const batteryAccent =
    pct > 50
      ? 'bg-emerald-400 text-emerald-300'
      : pct > 20
        ? 'bg-amber-400 text-amber-300'
        : 'bg-red-400 text-red-300';
  const batteryGlow =
    pct > 50
      ? 'rgba(52,211,153,0.55)'
      : pct > 20
        ? 'rgba(251,191,36,0.55)'
        : 'rgba(248,113,113,0.55)';

  const speedProgress = maxSpeed > 0 ? speed / maxSpeed : 0;

  const statusLabel = robotStatus
    ? robotStatus.charAt(0).toUpperCase() + robotStatus.slice(1)
    : '—';
  const isEmergency = robotStatus === 'emergency';

  return (
    <div className="relative">
      {/* Status pill */}
      <div className="flex items-center justify-between mb-2 px-1">
        <div className="flex items-center gap-2 text-white/60 text-[10px] font-semibold uppercase tracking-[0.18em]">
          <span>Robot</span>
        </div>
        <div
          className={cn(
            'flex items-center gap-1.5 h-6 px-2.5 rounded-full border text-[11px] font-semibold',
            isEmergency
              ? 'bg-red-500/20 border-red-400/40 text-red-200 shadow-[0_0_12px_rgba(239,68,68,0.35)]'
              : 'bg-emerald-500/15 border-emerald-400/30 text-emerald-200 shadow-[0_0_10px_rgba(52,211,153,0.25)]'
          )}
        >
          <Activity className="w-3 h-3" />
          <span>{statusLabel}</span>
        </div>
      </div>

      {/* Metrics row */}
      <div className="flex items-stretch gap-2">
        <Metric
          Icon={BatteryIcon}
          label="Battery"
          value={`${pct}`}
          unit="%"
          progress={pct / 100}
          accentClass={batteryAccent}
          glowColor={batteryGlow}
        />
        <Metric
          Icon={Gauge}
          label="Speed"
          value={speed.toFixed(1)}
          unit="m/s"
          progress={speedProgress}
          accentClass="bg-botbot-purple text-botbot-purple"
          glowColor="rgba(186,85,255,0.55)"
        />
      </div>
    </div>
  );
}
