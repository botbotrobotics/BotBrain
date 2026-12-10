'use client';

import { useEffect, useRef, useState } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { YoloDetection, YoloDetectionsMessageRaw } from '@/types/YoloControl';

// The topic runs at ~10 Hz with tracking off; cap list re-renders well below that.
const RENDER_INTERVAL_MS = 150;

function parseDetectionsMessage(data: unknown): YoloDetection[] | null {
  if (typeof data !== 'string' || !data) return null;

  let raw: YoloDetectionsMessageRaw;
  try {
    raw = JSON.parse(data);
  } catch {
    console.warn('Ignoring malformed /yolo/detections payload');
    return null;
  }

  const objects = Array.isArray(raw?.detected_objects) ? raw.detected_objects : [];
  return objects.map((obj) => {
    const objectId = parseInt(obj.object_id, 10);
    const confidence = parseFloat(obj.confidence);
    return {
      objectId: isNaN(objectId) ? -1 : objectId,
      className: typeof obj.object === 'string' ? obj.object : 'unknown',
      confidence: isNaN(confidence) ? 0 : confidence,
      trackId: typeof obj.track_id === 'number' ? obj.track_id : null,
    };
  });
}

export interface UseYoloDetectionsResult {
  /** Latest parsed detections (throttled to ~7 fps). */
  detections: YoloDetection[];
  /** Timestamp of the last rendered message. */
  lastMessageAt: number | null;
  /** No message received within `staleMs` (inference off, node down, …). */
  isStale: boolean;
  /** Whether any message arrived since (re)subscribing. */
  hasReceived: boolean;
}

export function useYoloDetections(options?: {
  enabled?: boolean;
  staleMs?: number;
}): UseYoloDetectionsResult {
  const { enabled = true, staleMs = 5000 } = options ?? {};
  const { connection, topicManager } = useRobotConnection();

  const [detections, setDetections] = useState<YoloDetection[]>([]);
  const [lastMessageAt, setLastMessageAt] = useState<number | null>(null);
  const [isStale, setIsStale] = useState(true);
  const lastRenderRef = useRef(0);
  const lastMessageAtRef = useRef<number | null>(null);

  useEffect(() => {
    if (!enabled || !connection.online || !topicManager) {
      setDetections([]);
      setLastMessageAt(null);
      lastMessageAtRef.current = null;
      setIsStale(true);
      return;
    }

    const unsubscribe = topicManager.subscribe(
      'yolo_detections' as any,
      (message: { data?: string }) => {
        const now = Date.now();
        lastMessageAtRef.current = now;
        if (now - lastRenderRef.current < RENDER_INTERVAL_MS) return;

        const parsed = parseDetectionsMessage(message?.data);
        if (!parsed) return;
        lastRenderRef.current = now;
        setDetections(parsed);
        setLastMessageAt(now);
        setIsStale(false);
      },
      {
        customTopic: '/yolo/detections',
        customMessageType: 'std_msgs/msg/String',
      }
    );

    return unsubscribe;
  }, [enabled, connection.online, topicManager]);

  // Staleness ticker — uses the ref so throttled (unrendered) messages still
  // count as freshness.
  useEffect(() => {
    if (!enabled) return;
    const id = setInterval(() => {
      const last = lastMessageAtRef.current;
      setIsStale(last == null || Date.now() - last > staleMs);
    }, 1000);
    return () => clearInterval(id);
  }, [enabled, staleMs]);

  return {
    detections,
    lastMessageAt,
    isStale,
    hasReceived: lastMessageAt != null,
  };
}
