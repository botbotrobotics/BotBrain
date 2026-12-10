'use client';

import { useState, useEffect, useCallback, useRef } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

export interface RosTopicInfo {
  name: string;
  type: string;
}

interface UseRosTopicsResult {
  topics: RosTopicInfo[];
  loading: boolean;
  refresh: () => void;
}

const FILTERED_PREFIXES = ['/rosapi', '/rosout', '/parameter_events', '/robot_description'];

export default function useRosTopics(): UseRosTopicsResult {
  const [topics, setTopics] = useState<RosTopicInfo[]>([]);
  const [loading, setLoading] = useState(false);
  const { connection } = useRobotConnection();
  const fetchedRef = useRef(false);

  const fetchTopics = useCallback(() => {
    if (!connection.ros || !connection.online) return;

    setLoading(true);
    connection.ros.getTopics(
      (result: { topics: string[]; types: string[] }) => {
        const discovered: RosTopicInfo[] = [];
        for (let i = 0; i < result.topics.length; i++) {
          const name = result.topics[i];
          if (FILTERED_PREFIXES.some((p) => name.startsWith(p))) continue;
          discovered.push({ name, type: result.types[i] });
        }
        discovered.sort((a, b) => a.name.localeCompare(b.name));
        setTopics(discovered);
        setLoading(false);
        fetchedRef.current = true;
      },
      (error: string) => {
        console.warn('[useRosTopics] Failed to fetch topics:', error);
        setLoading(false);
      }
    );
  }, [connection.ros, connection.online]);

  useEffect(() => {
    if (connection.online && !fetchedRef.current) {
      fetchTopics();
    }
    if (!connection.online) {
      fetchedRef.current = false;
    }
  }, [connection.online, fetchTopics]);

  return { topics, loading, refresh: fetchTopics };
}
