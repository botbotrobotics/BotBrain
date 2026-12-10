'use client';

import { useEffect, useRef, useState } from 'react';
import { Lock } from 'lucide-react';

// Radial dead zone with continuous rescale so output starts at 0 right past
// the threshold instead of jumping.
const DEAD_ZONE = 0.1;
const TAP_MS = 250;
const TAP_SLOP_PX = 8;

export interface TouchJoystickVector {
  /** Right-positive, -1..1 (screen space) */
  x: number;
  /** Down-positive, -1..1 (screen space) */
  y: number;
}

interface MobileTouchJoystickProps {
  side: 'left' | 'right';
  /** Distance in px between the viewport bottom and the zone bottom */
  bottomOffset: number;
  size?: 'md' | 'lg';
  disabled?: boolean;
  onVector: (v: TouchJoystickVector) => void;
  onEngage?: () => void;
  onRelease?: () => void;
  /** Quick touch with no drag — lets taps keep toggling the cockpit chrome */
  onTap?: () => void;
}

/**
 * Spawn-under-thumb virtual joystick. The whole bottom half-screen strip is
 * the touch zone: the stick base appears wherever the thumb lands, tracks a
 * single captured pointer, and springs back on release. Mobile cockpit only —
 * desktop keeps the nipplejs implementation in ui/joysticks.tsx.
 */
export default function MobileTouchJoystick({
  side,
  bottomOffset,
  size = 'md',
  disabled = false,
  onVector,
  onEngage,
  onRelease,
  onTap,
}: MobileTouchJoystickProps) {
  const zoneRef = useRef<HTMLDivElement>(null);
  const knobRef = useRef<HTMLDivElement>(null);
  const activePointer = useRef<number | null>(null);
  // Base-circle center in client coords while engaged
  const originRef = useRef({ x: 0, y: 0 });
  const downInfo = useRef({ t: 0, x: 0, y: 0, moved: false });

  const [engaged, setEngaged] = useState(false);
  const [baseCenter, setBaseCenter] = useState<{ x: number; y: number } | null>(
    null
  );
  const [basePx, setBasePx] = useState(size === 'lg' ? 160 : 120);

  const sideInset = size === 'lg' ? 48 : 32;
  const knobPx = Math.round(basePx * 0.45);
  const maxRadius = basePx / 2;

  useEffect(() => {
    const update = () =>
      setBasePx(
        Math.round(
          Math.min(
            Math.max(96, window.innerWidth * 0.24),
            size === 'lg' ? 176 : 160
          )
        )
      );
    update();
    window.addEventListener('resize', update);
    return () => window.removeEventListener('resize', update);
  }, [size]);

  const resetKnob = () => {
    if (knobRef.current) {
      knobRef.current.style.transform = 'translate(-50%, -50%)';
    }
  };

  const release = (pointerId: number, allowTap: boolean) => {
    if (activePointer.current !== pointerId) return;
    activePointer.current = null;
    resetKnob();
    setEngaged(false);
    setBaseCenter(null);
    onVector({ x: 0, y: 0 });
    onRelease?.();
    const d = downInfo.current;
    if (allowTap && !d.moved && performance.now() - d.t < TAP_MS) {
      onTap?.();
    }
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    if (disabled) return;
    if (activePointer.current !== null) return; // one pointer per zone
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    const zone = zoneRef.current;
    if (!zone) return;

    const rect = zone.getBoundingClientRect();
    const half = basePx / 2;
    // Spawn the base under the finger, clamped fully inside the zone
    const x = Math.min(Math.max(e.clientX - rect.left, half), rect.width - half);
    const y = Math.min(Math.max(e.clientY - rect.top, half), rect.height - half);

    activePointer.current = e.pointerId;
    originRef.current = { x: rect.left + x, y: rect.top + y };
    downInfo.current = {
      t: performance.now(),
      x: e.clientX,
      y: e.clientY,
      moved: false,
    };
    zone.setPointerCapture(e.pointerId);
    resetKnob();
    setBaseCenter({ x, y });
    setEngaged(true);
    navigator.vibrate?.(8);
    onEngage?.();
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    if (e.pointerId !== activePointer.current) return;

    if (
      Math.hypot(e.clientX - downInfo.current.x, e.clientY - downInfo.current.y) >
      TAP_SLOP_PX
    ) {
      downInfo.current.moved = true;
    }

    const dx = e.clientX - originRef.current.x;
    const dy = e.clientY - originRef.current.y;
    const dist = Math.hypot(dx, dy);
    const clamped = Math.min(dist, maxRadius);
    const angle = Math.atan2(dy, dx);
    const kx = Math.cos(angle) * clamped;
    const ky = Math.sin(angle) * clamped;

    if (knobRef.current) {
      knobRef.current.style.transform = `translate(calc(-50% + ${kx}px), calc(-50% + ${ky}px))`;
    }

    let m = clamped / maxRadius;
    m = m < DEAD_ZONE ? 0 : (m - DEAD_ZONE) / (1 - DEAD_ZONE);
    onVector({ x: Math.cos(angle) * m, y: Math.sin(angle) * m });
  };

  const handlePointerUp = (e: React.PointerEvent<HTMLDivElement>) =>
    release(e.pointerId, true);
  const handlePointerCancel = (e: React.PointerEvent<HTMLDivElement>) =>
    release(e.pointerId, false);

  // Base circle: ghosted at a rest anchor near the screen edge when idle,
  // brightened at the touch point while engaged.
  const basePosition: React.CSSProperties =
    engaged && baseCenter
      ? {
          left: baseCenter.x - basePx / 2,
          top: baseCenter.y - basePx / 2,
        }
      : {
          [side]: sideInset,
          bottom: 0,
        };

  return (
    <div
      ref={zoneRef}
      className="fixed z-[9999] select-none"
      style={{
        [side]: 0,
        bottom: bottomOffset,
        width: '50%',
        height: 'min(45dvh, 340px)',
        touchAction: 'none',
        pointerEvents: disabled ? 'none' : 'auto',
      }}
      onPointerDown={handlePointerDown}
      onPointerMove={handlePointerMove}
      onPointerUp={handlePointerUp}
      onPointerCancel={handlePointerCancel}
    >
      <div
        className={`absolute rounded-full backdrop-blur-md border border-white/10 transition-opacity duration-150 ${
          disabled
            ? 'opacity-50 bg-gray-500/30'
            : engaged
              ? 'opacity-90 bg-[#2D1A45]/50 dark:bg-purple-800/40 shadow-[0_0_18px_rgba(138,43,226,0.35)]'
              : 'opacity-60 bg-[#2D1A45]/30 dark:bg-purple-800/30'
        }`}
        style={{ width: basePx, height: basePx, ...basePosition }}
      >
        {disabled ? (
          <div className="absolute inset-0 flex items-center justify-center">
            <Lock className="w-8 h-8 text-gray-400" />
          </div>
        ) : (
          <div
            ref={knobRef}
            className="absolute left-1/2 top-1/2 rounded-full bg-[#B388FF] dark:bg-[#6b21a8] border-2 border-white/10 shadow-md"
            style={{
              width: knobPx,
              height: knobPx,
              transform: 'translate(-50%, -50%)',
              transition: engaged ? 'none' : 'transform 150ms ease-out',
            }}
          />
        )}
      </div>
    </div>
  );
}
