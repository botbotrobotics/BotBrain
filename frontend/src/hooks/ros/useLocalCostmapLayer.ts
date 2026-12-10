'use client';

import { useEffect, useRef, useState } from 'react';
import useOccupancyGrid from './useOccupancyGrid';
import { OccupancyGrid } from '@/interfaces/ros/OccupancyGrid';

export interface LocalCostmapLayer {
  /** The costmap message the bitmap was made from. */
  costmap: OccupancyGrid;
  /**
   * The costmap rasterised with RViz2's costmap colors (blue to red by cost,
   * inscribed cyan, lethal purple, free transparent), already Y-flipped.
   */
  bitmap: ImageBitmap;
}

/**
 * Subscribes to /local_costmap/costmap while `enabled` and rasterises each
 * message off the main thread, in the colors RViz2 uses for costmaps.
 *
 * Returns null while disabled and until the first message is ready.
 */
export default function useLocalCostmapLayer(enabled: boolean): LocalCostmapLayer | null {
  const { occupancyGrid: costmap } = useOccupancyGrid({
    topicName: '/local_costmap/costmap',
    enabled,
  });
  const [layer, setLayer] = useState<LocalCostmapLayer | null>(null);
  const workerRef = useRef<Worker | null>(null);
  const requestIdRef = useRef(0);

  useEffect(() => {
    if (!enabled) {
      setLayer(null);
      return;
    }
    const worker = new Worker(new URL('../../workers/occupancy-grid.worker.ts', import.meta.url));
    workerRef.current = worker;
    return () => {
      worker.terminate();
      workerRef.current = null;
    };
  }, [enabled]);

  useEffect(() => {
    const worker = workerRef.current;
    if (!worker || !enabled || !costmap) return;

    const id = ++requestIdRef.current;
    const channel = new MessageChannel();
    channel.port1.onmessage = (e: MessageEvent<{ id: number; bitmap: ImageBitmap }>) => {
      channel.port1.close();
      // A newer message was sent while this one was rasterising
      if (e.data.id !== requestIdRef.current) {
        e.data.bitmap.close();
        return;
      }
      setLayer({ costmap, bitmap: e.data.bitmap });
    };
    worker.postMessage(
      {
        id,
        width: costmap.info.width,
        height: costmap.info.height,
        data: costmap.data,
        mode: 'costmap-rviz',
        responsePort: channel.port2,
      },
      [channel.port2]
    );
  }, [costmap, enabled]);

  // Free each bitmap once it has been replaced. This runs after the commit
  // that swapped it out, so no render loop can still be drawing it.
  useEffect(() => {
    return () => layer?.bitmap.close();
  }, [layer]);

  return layer;
}

/**
 * Map-frame position of the costmap's origin (its bottom-left corner).
 *
 * The local costmap is in the odom frame and centred on the robot, so it is
 * pinned to the robot's map pose rather than drawn at its own origin, as the
 * cockpit map does. Without a pose it falls back to the raw origin.
 */
export function localCostmapMapOrigin(
  costmap: OccupancyGrid,
  robotPose: { x: number; y: number } | null
): { x: number; y: number } {
  const { width, height, resolution, origin } = costmap.info;
  if (!robotPose) return { x: origin.position.x, y: origin.position.y };
  return {
    x: robotPose.x - (width * resolution) / 2,
    y: robotPose.y - (height * resolution) / 2,
  };
}
