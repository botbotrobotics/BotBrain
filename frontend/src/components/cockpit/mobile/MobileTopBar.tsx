'use client';

import { motion, AnimatePresence } from 'framer-motion';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { Wifi, WifiOff, Gamepad2 } from 'lucide-react';
import MobileTopBarStats from './MobileTopBarStats';
import MobileEmergencyButton from './MobileEmergencyButton';
import { StatusChip } from './MobileGlass';
import { cn } from '@/utils/cn';

export interface TopBarIndicators {
  rec: boolean;
}

export default function MobileTopBar({
  visible,
  joysticksVisible,
  onToggleJoysticks,
  variant = 'phone',
  indicators,
}: {
  visible: boolean;
  joysticksVisible: boolean;
  onToggleJoysticks: () => void;
  variant?: 'phone' | 'tablet';
  indicators?: TopBarIndicators;
}) {
  const { connection } = useRobotConnection();
  const online = connection.online;
  const isTablet = variant === 'tablet';

  return (
    <AnimatePresence>
      {visible && (
        <motion.div
          initial={{ opacity: 0, y: -10 }}
          animate={{ opacity: 1, y: 0 }}
          exit={{ opacity: 0, y: -10 }}
          transition={{ duration: 0.18 }}
          className={cn(
            'absolute z-30 flex items-center rounded-full isolate overflow-hidden',
            isTablet
              ? 'left-4 right-4 h-14 px-5 gap-3'
              : 'left-2 right-2 h-11 px-3 gap-2'
          )}
          style={{ top: `calc(env(safe-area-inset-top) + 8px)` }}
        >
          <div
            aria-hidden
            className="absolute inset-0 -z-10
              bg-[linear-gradient(135deg,rgba(138,43,226,0.32)_0%,rgba(26,15,41,0.75)_100%)]
              backdrop-blur-2xl backdrop-saturate-150
              border border-white/15
              shadow-[0_4px_24px_rgba(130,29,183,0.35),inset_0_1px_0_rgba(255,255,255,0.15)]
              rounded-full"
          />

          <MobileTopBarStats />

          <div
            className={cn(
              'flex items-center gap-1',
              isTablet ? 'text-sm' : 'text-xs',
              online ? 'text-emerald-300' : 'text-red-300'
            )}
            title={online ? 'Connected' : 'Disconnected'}
          >
            {online ? (
              <Wifi
                className={cn(
                  'drop-shadow-[0_0_6px_rgba(52,211,153,0.6)]',
                  isTablet ? 'w-5 h-5' : 'w-4 h-4'
                )}
              />
            ) : (
              <WifiOff className={isTablet ? 'w-5 h-5' : 'w-4 h-4'} />
            )}
          </div>

          <div className="flex-1" />

          {indicators?.rec && (
            <StatusChip tone="error" pulse>
              REC
            </StatusChip>
          )}

          <button
            onClick={onToggleJoysticks}
            aria-pressed={joysticksVisible}
            title={joysticksVisible ? 'Hide joysticks' : 'Show joysticks'}
            className={cn(
              'flex items-center gap-1 rounded-full border font-semibold transition-colors',
              isTablet ? 'h-9 px-3.5 text-[13px] gap-1.5' : 'h-7 px-2.5 text-[11px]',
              joysticksVisible
                ? 'bg-[linear-gradient(135deg,rgba(186,85,255,0.55)_0%,rgba(138,43,226,0.55)_100%)] border-white/25 text-white shadow-[0_0_12px_rgba(186,85,255,0.35),inset_0_1px_0_rgba(255,255,255,0.25)]'
                : 'bg-white/8 border-white/15 text-white/70'
            )}
          >
            <Gamepad2 className={isTablet ? 'w-4 h-4' : 'w-3.5 h-3.5'} />
            <span>Sticks</span>
          </button>

          <MobileEmergencyButton />
        </motion.div>
      )}
    </AnimatePresence>
  );
}
