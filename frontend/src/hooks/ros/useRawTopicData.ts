'use client';

import { useState, useEffect, useCallback, useRef } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

interface UseRawTopicDataOptions {
  topicName: string | null;
  messageType: string | null;
  /** Number of messages to keep in history. 0 = latest only. */
  historySize?: number;
  /** Max frames per second (throttle). Default 30. */
  maxFps?: number;
}

interface UseRawTopicDataResult {
  latest: any | null;
  history: any[];
}

export default function useRawTopicData({
  topicName,
  messageType,
  historySize = 0,
  maxFps = 30,
}: UseRawTopicDataOptions): UseRawTopicDataResult {
  const [latest, setLatest] = useState<any>(null);
  const [history, setHistory] = useState<any[]>([]);
  const { connection, topicManager } = useRobotConnection();

  const lastUpdateRef = useRef(0);
  const minInterval = 1000 / maxFps;
  const historyRef = useRef<any[]>([]);

  const handleMessage = useCallback(
    (message: any) => {
      const now = Date.now();
      if (now - lastUpdateRef.current < minInterval) return;
      lastUpdateRef.current = now;

      setLatest(message);

      if (historySize > 0) {
        const stamped = { ...message, _receivedAt: now };
        historyRef.current = [...historyRef.current.slice(-(historySize - 1)), stamped];
        setHistory([...historyRef.current]);
      }
    },
    [historySize, minInterval]
  );

  useEffect(() => {
    if (!topicName || !messageType || !connection.online || !topicManager) {
      return;
    }

    // Reset on topic change
    setLatest(null);
    setHistory([]);
    historyRef.current = [];

    const topicKey = `raw_${topicName}`;
    const unsubscribe = topicManager.subscribe(
      topicKey as any,
      handleMessage,
      {
        customTopic: topicName,
        customMessageType: messageType,
      }
    );

    return unsubscribe;
  }, [topicName, messageType, connection.online, topicManager, handleMessage]);

  return { latest, history };
}
