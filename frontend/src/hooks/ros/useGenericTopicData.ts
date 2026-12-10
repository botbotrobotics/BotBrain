'use client';

import { useState, useEffect, useCallback, useRef } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

export interface DataPoint {
  timestamp: number;
  value: number;
}

export type SeriesData = Map<string, DataPoint[]>;

interface UseGenericTopicDataOptions {
  topicName: string | null;
  messageType: string | null;
  fieldPaths: string[];
  maxPoints?: number;
}

/**
 * Extract a value from a nested object using a dot-separated path.
 * Supports array indexing: "position[0]" or "position.0"
 */
function extractValue(obj: any, path: string): number | number[] | null {
  if (!obj || !path) return null;

  const parts = path.replace(/\[(\d+)\]/g, '.$1').split('.');
  let current = obj;

  for (const part of parts) {
    if (current == null) return null;
    current = current[part];
  }

  if (current == null) return null;

  // If the result is an array of numbers, return it as-is
  if (Array.isArray(current)) {
    const nums = current.filter((v) => typeof v === 'number' && isFinite(v));
    return nums.length > 0 ? nums : null;
  }

  if (typeof current === 'boolean') return current ? 1 : 0;
  if (typeof current === 'number' && isFinite(current)) return current;

  const parsed = parseFloat(current);
  return isFinite(parsed) ? parsed : null;
}

export default function useGenericTopicData({
  topicName,
  messageType,
  fieldPaths,
  maxPoints = 60,
}: UseGenericTopicDataOptions): SeriesData {
  const [series, setSeries] = useState<SeriesData>(new Map());
  const { connection, topicManager } = useRobotConnection();
  const seriesRef = useRef<SeriesData>(new Map());
  const rafRef = useRef<number | null>(null);
  const pendingRef = useRef(false);

  // Flush pending data to state via rAF
  const scheduleUpdate = useCallback(() => {
    if (pendingRef.current) return;
    pendingRef.current = true;
    rafRef.current = requestAnimationFrame(() => {
      setSeries(new Map(seriesRef.current));
      pendingRef.current = false;
    });
  }, []);

  const handleMessage = useCallback(
    (message: any) => {
      const now = Date.now();
      const current = seriesRef.current;

      for (const path of fieldPaths) {
        const extracted = extractValue(message, path);
        if (extracted == null) continue;

        if (Array.isArray(extracted)) {
          // Array field — create a sub-series for each element
          for (let i = 0; i < extracted.length; i++) {
            const key = `${path}[${i}]`;
            const existing = current.get(key) || [];
            const updated = [...existing, { timestamp: now, value: extracted[i] }];
            if (updated.length > maxPoints) {
              current.set(key, updated.slice(updated.length - maxPoints));
            } else {
              current.set(key, updated);
            }
          }
        } else {
          // Scalar field
          const existing = current.get(path) || [];
          const updated = [...existing, { timestamp: now, value: extracted }];
          if (updated.length > maxPoints) {
            current.set(path, updated.slice(updated.length - maxPoints));
          } else {
            current.set(path, updated);
          }
        }
      }

      scheduleUpdate();
    },
    [fieldPaths, maxPoints, scheduleUpdate]
  );

  useEffect(() => {
    if (!topicName || !messageType || !connection.online || !topicManager || fieldPaths.length === 0) {
      return;
    }

    // Clear old data when topic/fields change
    seriesRef.current = new Map();
    setSeries(new Map());

    // Use a unique key for TopicManager based on the raw topic name
    const topicKey = `chart_${topicName}`;

    const unsubscribe = topicManager.subscribe(
      topicKey as any,
      handleMessage,
      {
        customTopic: topicName,
        customMessageType: messageType,
      }
    );

    return () => {
      unsubscribe();
      if (rafRef.current) cancelAnimationFrame(rafRef.current);
    };
  }, [topicName, messageType, fieldPaths, connection.online, topicManager, handleMessage]);

  return series;
}
