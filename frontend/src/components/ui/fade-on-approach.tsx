'use client';

import { useEffect, useRef, useState, type ReactNode } from 'react';

interface FadeOnApproachProps {
  children: ReactNode;
  /** Positioning and look of the box (e.g. `absolute top-3 left-3 bg-white …`). */
  className?: string;
  /** How close (px) the pointer gets before the box fades out. */
  padding?: number;
}

/**
 * Info box that floats over a map without getting in the way: it never takes
 * clicks (pointer-events-none, so they reach the map below) and fades out
 * while the pointer is near it, so the map under it can be seen too. It comes
 * back once the pointer moves away; for touch, when the finger lifts.
 *
 * Proximity is tracked on `window` because the box itself, being
 * pointer-events-none, never receives pointer events.
 */
export function FadeOnApproach({ children, className, padding = 28 }: FadeOnApproachProps) {
  const ref = useRef<HTMLDivElement>(null);
  const [near, setNear] = useState(false);

  useEffect(() => {
    const check = (e: PointerEvent) => {
      const el = ref.current;
      if (!el) return;
      const r = el.getBoundingClientRect();
      // Same value → React skips the re-render, so this is cheap per move.
      setNear(
        e.clientX > r.left - padding &&
          e.clientX < r.right + padding &&
          e.clientY > r.top - padding &&
          e.clientY < r.bottom + padding
      );
    };
    // A mouse keeps reporting its position; a finger does not after lifting.
    const release = (e: PointerEvent) => {
      if (e.pointerType !== 'mouse') setNear(false);
    };
    // The mouse left the page: nothing is near any more.
    const leave = () => setNear(false);

    window.addEventListener('pointermove', check, { passive: true });
    window.addEventListener('pointerdown', check, { passive: true });
    window.addEventListener('pointerup', release, { passive: true });
    window.addEventListener('pointercancel', release, { passive: true });
    document.documentElement.addEventListener('mouseleave', leave);
    return () => {
      window.removeEventListener('pointermove', check);
      window.removeEventListener('pointerdown', check);
      window.removeEventListener('pointerup', release);
      window.removeEventListener('pointercancel', release);
      document.documentElement.removeEventListener('mouseleave', leave);
    };
  }, [padding]);

  // Plain concatenation on purpose, not cn(): the caller's classes must reach
  // the DOM untouched. tailwind-merge reads `bg-opacity-90` as a background
  // color and dropped the `bg-white` next to it, stripping the map legend's box.
  return (
    <div
      ref={ref}
      className={`${className ?? ''} pointer-events-none transition-opacity duration-300 ${
        near ? 'opacity-0' : 'opacity-100'
      }`}
    >
      {children}
    </div>
  );
}
