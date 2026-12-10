'use client';

import { useState, useEffect, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { topicsMessages } from '@/utils/ros/topics-and-services';
import { SubscribeOptions } from '@/utils/ros/TopicManager';

/**
 * Generic hook for subscribing to a ROS topic via the shared TopicManager.
 * Provides reference-counted subscriptions and instant rendering from cached messages.
 *
 * @param topicKey - Key from topicsMessages or a custom topic string
 * @param options - Subscribe options (persistent, highFrequency, customTopic)
 * @returns The latest message, or null if not yet received
 */
export default function useRosTopic<T>(
  topicKey: keyof typeof topicsMessages | string,
  options: SubscribeOptions & { enabled?: boolean } = {}
): T | null {
  const { connection, topicManager } = useRobotConnection();
  const enabled = options.enabled ?? true;

  // Initialize with cached message if available
  const [message, setMessage] = useState<T | null>(() => {
    if (!topicManager) return null;
    return topicManager.getLastMessage<T>(topicKey, options.customTopic);
  });

  const handleMessage = useCallback((msg: T) => {
    setMessage(msg);
  }, []);

  useEffect(() => {
    if (!enabled || !connection.online || !topicManager) {
      return;
    }

    // Check for cached message on (re)subscribe
    const cached = topicManager.getLastMessage<T>(topicKey, options.customTopic);
    if (cached !== null) {
      setMessage(cached);
    }

    const unsubscribe = topicManager.subscribe<T>(
      topicKey,
      handleMessage,
      options
    );

    return unsubscribe;
  }, [enabled, connection.online, topicManager, topicKey, options.customTopic, options.persistent, options.highFrequency, handleMessage]);

  return message;
}
