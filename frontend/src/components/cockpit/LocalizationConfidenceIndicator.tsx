'use client';

import React from 'react';
import { LocalizationLevel } from '@/hooks/ros/useLocalizationConfidence';
import { useLocalizationConfidenceContext } from '@/contexts/LocalizationConfidenceContext';
import { cn } from '@/utils/cn';

const LEVEL_BARS: Record<LocalizationLevel, number> = {
  good: 3,
  fair: 2,
  poor: 1,
  stale: 0,
  unknown: 0,
};

const LEVEL_COLORS: Record<LocalizationLevel, string> = {
  good: 'bg-green-500',
  fair: 'bg-amber-500',
  poor: 'bg-red-500',
  stale: 'bg-gray-400/40',
  unknown: 'bg-gray-400/40',
};

const LEVEL_LABELS: Record<LocalizationLevel, string> = {
  good: 'Good',
  fair: 'Fair',
  poor: 'Poor',
  stale: 'Stale',
  unknown: 'Unknown',
};

const BAR_HEIGHTS = ['h-1.5', 'h-2.5', 'h-3.5'];

export function LocalizationBars({ level }: { level: LocalizationLevel }) {
  const litBars = LEVEL_BARS[level];
  const barColor = LEVEL_COLORS[level];

  return (
    <div className="flex items-end gap-0.5" aria-hidden="true">
      {BAR_HEIGHTS.map((height, i) => (
        <div
          key={i}
          className={`w-1 rounded-sm ${height} ${
            i < litBars ? barColor : 'bg-gray-400/40'
          }`}
        />
      ))}
    </div>
  );
}

/**
 * Localization health as signal bars, with σxy/σyaw on hover. `inline` drops
 * the standalone pill and label so it can sit inside a viewer toolbar, sized
 * like the toolbar's buttons.
 */
export default function LocalizationConfidenceIndicator({
  inline = false,
}: {
  inline?: boolean;
}) {
  const { level, sigmaXY, sigmaYaw, lastJump } = useLocalizationConfidenceContext();

  // Always rendered: 'unknown' (no covariance yet, or sentinel-only) shows
  // grey bars so operators can tell "no data" apart from a missing widget.
  const sigmaYawDeg = sigmaYaw !== null ? (sigmaYaw * 180) / Math.PI : null;

  const tooltip = [
    `Localization: ${LEVEL_LABELS[level]}`,
    sigmaXY !== null ? `σxy ${sigmaXY.toFixed(2)} m` : null,
    sigmaYawDeg !== null ? `σyaw ${sigmaYawDeg.toFixed(1)}°` : null,
  ]
    .filter(Boolean)
    .join(' · ');

  return (
    <div className={cn('relative group flex', inline ? 'items-center' : 'flex-col items-end gap-1')}>
      <div
        className={cn(
          'flex items-center',
          inline
            ? 'h-6 px-1.5 rounded-md'
            : 'gap-2 px-3 py-1 bg-white dark:bg-gray-800 rounded-lg shadow-sm border border-gray-300 dark:border-gray-700'
        )}
        title={tooltip}
        aria-label={`Localization: ${LEVEL_LABELS[level]}`}
      >
        <LocalizationBars level={level} />
        {!inline && (
          <span className="text-sm text-gray-700 dark:text-gray-300">Localization</span>
        )}
      </div>

      {/* Hover detail popover; inline it clears the toolbar's bottom edge */}
      <div
        className={cn(
          'hidden group-hover:block absolute right-0 top-full z-20 bg-white dark:bg-gray-800 rounded-lg px-3 py-2 shadow-md border border-gray-300 dark:border-gray-700 whitespace-nowrap',
          inline ? 'mt-2' : 'mt-1'
        )}
      >
        <div className="text-xs text-gray-700 dark:text-gray-300 space-y-0.5">
          <div className="font-medium">{LEVEL_LABELS[level]}</div>
          {sigmaXY !== null && <div>σxy: {sigmaXY.toFixed(2)} m</div>}
          {sigmaYawDeg !== null && <div>σyaw: {sigmaYawDeg.toFixed(1)}°</div>}
        </div>
      </div>

      {/* Transient relocalization-jump badge; the hook clears it after ~10 s.
          Inline it hangs below the toolbar instead of stretching it. */}
      {lastJump && (
        <div
          className={cn(
            'animate-pulse bg-amber-100 dark:bg-amber-900/60 rounded-lg px-3 py-1 shadow-sm border border-amber-400 dark:border-amber-600',
            inline && 'absolute right-0 top-full mt-2 z-10 whitespace-nowrap'
          )}
        >
          <span className="text-xs text-amber-700 dark:text-amber-300">
            Pose jumped {lastJump.distance.toFixed(1)} m
          </span>
        </div>
      )}
    </div>
  );
}
