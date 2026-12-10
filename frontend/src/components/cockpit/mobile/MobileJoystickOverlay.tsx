'use client';

import { X } from 'lucide-react';
import MobileTouchJoystick from './MobileTouchJoystick';
import useMobileTeleop from './useMobileTeleop';
import { useControlPermission } from '@/hooks/useControlPermission';

export default function MobileJoystickOverlay({
  chromeVisible,
  joysticksVisible,
  onHide,
  bottomOffset,
  variant = 'phone',
  onTap,
}: {
  chromeVisible: boolean;
  joysticksVisible: boolean;
  onHide: () => void;
  bottomOffset: number;
  variant?: 'phone' | 'tablet';
  onTap?: () => void;
}) {
  const { onLeftVector, onRightVector, onEngage, onRelease } =
    useMobileTeleop();
  const { canControl, isLoading: controlLoading } = useControlPermission();

  if (!chromeVisible || !joysticksVisible) return null;

  const isTablet = variant === 'tablet';
  const size = isTablet ? 'lg' : 'md';
  const disabled = !canControl && !controlLoading;

  return (
    <>
      <MobileTouchJoystick
        side="left"
        bottomOffset={bottomOffset}
        size={size}
        disabled={disabled}
        onVector={onLeftVector}
        onEngage={onEngage}
        onRelease={onRelease}
        onTap={onTap}
      />
      <MobileTouchJoystick
        side="right"
        bottomOffset={bottomOffset}
        size={size}
        disabled={disabled}
        onVector={onRightVector}
        onEngage={onEngage}
        onRelease={onRelease}
        onTap={onTap}
      />

      <button
        onClick={onHide}
        aria-label="Hide joysticks"
        className={`fixed left-1/2 -translate-x-1/2 z-[10000] rounded-full bg-black/70 text-white flex items-center gap-1 shadow-md active:scale-95 touch-manipulation ${
          isTablet ? 'px-3 py-1.5 text-sm' : 'px-2.5 py-1 text-xs'
        }`}
        style={{ bottom: `calc(${bottomOffset}px + min(45dvh, 340px) + 8px)` }}
      >
        <X className={isTablet ? 'w-4 h-4' : 'w-3.5 h-3.5'} />
        Sticks
      </button>
    </>
  );
}
