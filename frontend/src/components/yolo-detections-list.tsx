'use client';

import { useMemo } from 'react';
import { cn } from '@/utils/cn';
import { useYoloDetections } from '@/hooks/ros/useYoloDetections';
import { useYoloControl } from '@/hooks/ros/useYoloControl';

interface YoloDetectionsListProps {
  className?: string;
}

function getConfidenceColor(value: number) {
  if (value >= 0.9) return 'bg-green-500';
  if (value >= 0.7) return 'bg-yellow-500';
  return 'bg-orange-500';
}

export default function YoloDetectionsList({ className }: YoloDetectionsListProps) {
  const { detections, isStale, hasReceived } = useYoloDetections();
  const { state, isConnected } = useYoloControl();

  const sorted = useMemo(
    () => [...detections].sort((a, b) => b.confidence - a.confidence),
    [detections]
  );

  const isLive = isConnected && !isStale;

  let emptyMessage: string | null = null;
  if (!isConnected) {
    emptyMessage = 'Robot offline';
  } else if (!state.inferenceOn) {
    emptyMessage = 'Inference is paused — no detections published';
  } else if (!hasReceived || isStale) {
    emptyMessage = 'Waiting for detections…';
  } else if (sorted.length === 0) {
    emptyMessage = 'No objects detected';
  }

  return (
    <div
      className={cn(
        'flex flex-col rounded-lg bg-gray-50 dark:bg-botbot-darkest/50 overflow-hidden',
        className
      )}
    >
      {/* Header */}
      <div className="flex-shrink-0 flex items-center justify-between px-3 py-2 border-b border-gray-200 dark:border-gray-700">
        <div className="flex items-center gap-2">
          <span
            className={cn(
              'w-2 h-2 rounded-full',
              isLive ? 'bg-green-500 animate-pulse' : 'bg-gray-400 dark:bg-gray-600'
            )}
          />
          <h4 className="text-sm font-medium text-gray-700 dark:text-gray-300">
            Live Detections
          </h4>
        </div>
        {!emptyMessage && (
          <span className="text-xs text-gray-500 dark:text-gray-400">
            {sorted.length} object{sorted.length === 1 ? '' : 's'}
          </span>
        )}
      </div>

      {/* Body */}
      <div className="flex-1 min-h-0 overflow-y-auto custom-scrollbar px-3 py-2">
        {emptyMessage ? (
          <p className="text-sm text-gray-500 dark:text-gray-400">{emptyMessage}</p>
        ) : (
          <ul className="space-y-1.5">
            {sorted.map((detection, index) => (
              <li
                key={
                  detection.trackId != null
                    ? `track-${detection.trackId}`
                    : `${detection.className}-${detection.objectId}-${index}`
                }
                className="flex items-center justify-between gap-2"
              >
                <span className="text-sm text-gray-700 dark:text-gray-300 capitalize truncate">
                  {detection.className}
                </span>
                <span className="flex items-center gap-1.5 flex-shrink-0">
                  {detection.trackId != null && (
                    <span className="px-1.5 py-0.5 rounded bg-purple-100 dark:bg-purple-900/30 text-purple-700 dark:text-purple-300 text-xs font-mono">
                      #{detection.trackId}
                    </span>
                  )}
                  <span
                    className={cn(
                      'px-1.5 py-0.5 rounded-full text-xs font-medium text-white',
                      getConfidenceColor(detection.confidence)
                    )}
                  >
                    {Math.round(detection.confidence * 100)}%
                  </span>
                </span>
              </li>
            ))}
          </ul>
        )}
      </div>
    </div>
  );
}
