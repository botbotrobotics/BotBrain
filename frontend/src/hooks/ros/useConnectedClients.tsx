'use client';

import { useCallback, useEffect, useState } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

export interface ConnectedClientInfo {
  ip_address: string;
  connection_time: {
    sec: number;
    nanosec: number;
  };
}

interface ConnectedClientsMsg {
  clients: ConnectedClientInfo[];
}

interface Int32Msg {
  data: number;
}

export interface ConnectedClientsState {
  clients: ConnectedClientInfo[];
  count: number;
}

export default function useConnectedClients(): ConnectedClientsState {
  const { connection, topicManager } = useRobotConnection();
  const [clients, setClients] = useState<ConnectedClientInfo[]>([]);
  const [count, setCount] = useState<number>(0);

  const handleClients = useCallback((msg: ConnectedClientsMsg) => {
    setClients(Array.isArray(msg?.clients) ? msg.clients : []);
  }, []);

  const handleCount = useCallback((msg: Int32Msg) => {
    setCount(typeof msg?.data === 'number' ? msg.data : 0);
  }, []);

  useEffect(() => {
    if (!connection.online || !topicManager) {
      setClients([]);
      setCount(0);
      return;
    }

    const unsubClients = topicManager.subscribe<ConnectedClientsMsg>(
      '/connected_clients',
      handleClients,
      {
        customTopic: '/connected_clients',
        customMessageType: 'rosbridge_msgs/ConnectedClients',
      }
    );

    const unsubCount = topicManager.subscribe<Int32Msg>(
      '/client_count',
      handleCount,
      {
        customTopic: '/client_count',
        customMessageType: 'std_msgs/Int32',
      }
    );

    return () => {
      unsubClients();
      unsubCount();
    };
  }, [connection.online, topicManager, handleClients, handleCount]);

  return { clients, count };
}
