'use client';

import { useState, useEffect, useRef, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { OccupancyGrid } from '@/interfaces/ros/OccupancyGrid';
import {
  MAX_REPUBLISH_ATTEMPTS,
  canRepublishTopic,
  requestMapRepublish,
} from '@/utils/ros/request-map-republish';
import * as ROSLIB from 'roslib';

interface UseOccupancyGridOptions {
  topicName?: string;
  enabled?: boolean;
  throttleMs?: number; // Throttle updates (default: 0 = no throttle)
  /**
   * How long to wait for map data before asking the map server to republish.
   * Set to 0 to disable the periodic trigger.
   */
  republishIntervalMs?: number;
}

export default function useOccupancyGrid(options?: UseOccupancyGridOptions) {
  const {
    topicName = '/map',
    enabled = true,
    throttleMs = 0,
    republishIntervalMs = 5000,
  } = options || {};
  const { connection } = useRobotConnection();

  const [occupancyGrid, setOccupancyGrid] = useState<OccupancyGrid | null>(null);
  const [isLoading, setIsLoading] = useState(true);
  const [error, setError] = useState<string | null>(null);
  const [retryCount, setRetryCount] = useState(0);
  const lastUpdateRef = useRef<number>(0);
  const hasReceivedDataRef = useRef(false);

  const canRequestRepublish =
    canRepublishTopic(topicName) && republishIntervalMs > 0;

  const requestRepublish = useCallback(() => {
    if (!connection.ros || !connection.online) return;
    if (!canRepublishTopic(topicName)) return;
    requestMapRepublish(connection.ros);
  }, [connection.ros, connection.online, topicName]);

  useEffect(() => {
    if (!connection.ros || !connection.online || !enabled) {
      setIsLoading(false);
      return;
    }

    setIsLoading(true);
    setError(null);
    hasReceivedDataRef.current = false;

    const topic = new ROSLIB.Topic({
      ros: connection.ros,
      name: topicName,
      messageType: 'nav_msgs/OccupancyGrid'
    });

    const handleMessage = (message: any) => {
      try {
        // Apply throttling if configured
        if (throttleMs > 0) {
          const now = Date.now();
          if (now - lastUpdateRef.current < throttleMs) {
            return; // Skip this update
          }
          lastUpdateRef.current = now;
        }

        setOccupancyGrid({
          header: message.header,
          info: message.info,
          data: message.data
        });
        hasReceivedDataRef.current = true;
        setIsLoading(false);
        setError(null);
      } catch (err) {
        console.error('Error processing OccupancyGrid message:', err);
        setError('Failed to process map data');
        setIsLoading(false);
      }
    };

    topic.subscribe(handleMessage);

    // Ask for a republish straight away — the map was almost certainly
    // published before this subscription existed.
    if (canRequestRepublish) {
      requestRepublish();
    }

    // Keep asking until the map arrives, then stop. Capped so a genuinely
    // absent map server is not polled indefinitely.
    let attempts = 0;
    const republishInterval = canRequestRepublish
      ? setInterval(() => {
          if (hasReceivedDataRef.current || attempts >= MAX_REPUBLISH_ATTEMPTS) {
            clearInterval(republishInterval);
            return;
          }
          attempts += 1;
          requestRepublish();
        }, republishIntervalMs)
      : undefined;

    const timeout = setTimeout(() => {
      if (!hasReceivedDataRef.current) {
        setError(`No map data received from ${topicName}`);
        setIsLoading(false);
      }
    }, 15000);

    return () => {
      topic.unsubscribe();
      clearTimeout(timeout);
      if (republishInterval) clearInterval(republishInterval);
    };
  }, [
    connection.ros,
    connection.online,
    topicName,
    enabled,
    retryCount,
    throttleMs,
    canRequestRepublish,
    republishIntervalMs,
    requestRepublish,
  ]);

  // Manual refresh: ask the map server to republish and re-subscribe.
  const retry = useCallback(() => {
    setError(null);
    setIsLoading(true);
    requestRepublish();
    setRetryCount((prev) => prev + 1);
  }, [requestRepublish]);

  return { occupancyGrid, isLoading, error, retry, requestRepublish };
}