'use client';

import * as ROSLIB from 'roslib';
import React, {
  createContext,
  useState,
  useContext,
  ReactNode,
  useEffect,
  useRef,
  useCallback,
} from 'react';
import { Database } from '@/types/database.types';
import { createRosConnection } from '@/utils/ros/create-ros';

type Robot = Database['public']['Tables']['robots']['Row'];

export type MultiRobotConnectionStatus = 'idle' | 'connecting' | 'connected' | 'error';

export interface MultiRobotConnection {
  /** Absent while 'connecting' (the socket is created asynchronously) and after a drop. */
  ros?: ROSLIB.Ros;
  status: MultiRobotConnectionStatus;
  robot: Robot;
}

const MAX_CONNECTIONS = 6;
const KEEP_ALIVE_INTERVAL_MS = 10000;
const CONNECTION_TIMEOUT_MS = 20000;
const MAX_RECONNECT_DELAY_MS = 15_000;

interface MultiRobotContextType {
  connections: Map<string, MultiRobotConnection>;
  connectRobot: (robot: Robot) => Promise<void>;
  disconnectRobot: (robotId: string) => void;
  disconnectAll: () => void;
  getConnection: (robotId: string) => MultiRobotConnection | undefined;
  connectedRobots: Robot[];
  controlledRobotId: string | null;
  setControlledRobotId: (robotId: string | null) => void;
}

const MultiRobotContext = createContext<MultiRobotContextType | undefined>(undefined);

export const MultiRobotProvider: React.FC<{ children: ReactNode }> = ({ children }) => {
  const [connections, setConnections] = useState<Map<string, MultiRobotConnection>>(new Map());
  const [controlledRobotId, setControlledRobotId] = useState<string | null>(null);
  const keepAliveIntervalsRef = useRef<Map<string, NodeJS.Timeout>>(new Map());
  const manualDisconnectsRef = useRef<Set<string>>(new Set());
  // The socket currently considered live per robot; close events from
  // superseded sockets are ignored.
  const activeRosByIdRef = useRef<Map<string, ROSLIB.Ros>>(new Map());
  // Per-robot reconnect backoff state (one pending timer per robot).
  const reconnectRef = useRef<Map<string, { attempts: number; timer: NodeJS.Timeout | null }>>(
    new Map()
  );
  // True after unmount — in-flight work must abandon instead of reconnecting.
  const disposedRef = useRef(false);
  // Always-fresh connectRobot for timers/close handlers, which would otherwise
  // capture a render-old closure with a stale `connections` snapshot.
  const connectRobotRef = useRef<(robot: Robot) => Promise<void>>(async () => {});

  const updateConnection = useCallback((robotId: string, update: Partial<MultiRobotConnection>) => {
    setConnections((prev) => {
      const next = new Map(prev);
      const existing = next.get(robotId);
      if (existing) {
        next.set(robotId, { ...existing, ...update });
      }
      return next;
    });
  }, []);

  const removeConnection = useCallback((robotId: string) => {
    setConnections((prev) => {
      const next = new Map(prev);
      next.delete(robotId);
      return next;
    });
  }, []);

  const startKeepAlive = useCallback((robotId: string, ros: ROSLIB.Ros) => {
    // Clear any existing interval
    const existing = keepAliveIntervalsRef.current.get(robotId);
    if (existing) clearInterval(existing);

    const interval = setInterval(() => {
      if (ros && ros.isConnected) {
        try {
          const pingService = new ROSLIB.Service({
            ros,
            name: '/rosapi/get_time',
            serviceType: 'rosapi/GetTime',
          });
          pingService.callService(
            {},
            () => {},
            () => {
              if (ros.isConnected) {
                ros.close();
              }
            }
          );
        } catch {
          // Ignore ping errors
        }
      } else {
        clearInterval(interval);
        keepAliveIntervalsRef.current.delete(robotId);
      }
    }, KEEP_ALIVE_INTERVAL_MS);

    keepAliveIntervalsRef.current.set(robotId, interval);
  }, []);

  const stopKeepAlive = useCallback((robotId: string) => {
    const interval = keepAliveIntervalsRef.current.get(robotId);
    if (interval) {
      clearInterval(interval);
      keepAliveIntervalsRef.current.delete(robotId);
    }
  }, []);

  const cancelReconnect = useCallback((robotId: string) => {
    const state = reconnectRef.current.get(robotId);
    if (state?.timer) clearTimeout(state.timer);
    reconnectRef.current.delete(robotId);
  }, []);

  // Capped exponential backoff (1s, 2s, 4s, 8s, 15s cap), one pending attempt
  // per robot, unbounded — mirrors RobotConnectionContext. Every retry goes
  // through connectRobotRef → createRosConnection; a failure just feeds the
  // next backoff step.
  const scheduleRobotReconnect = useCallback((robot: Robot) => {
    const state = reconnectRef.current.get(robot.id) ?? { attempts: 0, timer: null };
    if (state.timer) return;
    const delay = Math.min(1000 * 2 ** state.attempts, MAX_RECONNECT_DELAY_MS);
    state.attempts += 1;
    console.log(`[MultiRobot] Reconnecting to ${robot.name} in ${delay}ms (attempt ${state.attempts})`);
    state.timer = setTimeout(() => {
      state.timer = null;
      if (disposedRef.current || manualDisconnectsRef.current.has(robot.id)) return;
      connectRobotRef.current(robot).catch(() => {
        scheduleRobotReconnect(robot);
      });
    }, delay);
    reconnectRef.current.set(robot.id, state);
  }, []);

  const connectRobot = useCallback(async (robot: Robot) => {
    // Check if already connected
    const existing = connections.get(robot.id);
    if (existing && existing.status === 'connected') {
      return;
    }

    // Check max connections
    const connectedCount = Array.from(connections.values()).filter(
      (c) => c.status === 'connected' || c.status === 'connecting'
    ).length;
    if (connectedCount >= MAX_CONNECTIONS) {
      throw new Error(`Maximum of ${MAX_CONNECTIONS} simultaneous connections reached`);
    }

    // A manual connect supersedes a scheduled retry; clear the manual flag
    const pendingRetry = reconnectRef.current.get(robot.id);
    if (pendingRetry?.timer) {
      clearTimeout(pendingRetry.timer);
      pendingRetry.timer = null;
    }
    manualDisconnectsRef.current.delete(robot.id);

    // Placeholder row while the socket is being set up.
    setConnections((prev) => {
      const next = new Map(prev);
      next.set(robot.id, { status: 'connecting', robot });
      return next;
    });

    try {
      // Resolves once connected; closes its socket on every failure path.
      const ros = await createRosConnection(robot, { timeoutMs: CONNECTION_TIMEOUT_MS });

      // Disconnected/unmounted while connecting → abandon
      if (disposedRef.current || manualDisconnectsRef.current.has(robot.id)) {
        try { ros.close(); } catch { /* ignore */ }
        removeConnection(robot.id);
        return;
      }

      activeRosByIdRef.current.set(robot.id, ros);
      reconnectRef.current.set(robot.id, { attempts: 0, timer: null });

      // Successfully connected
      setConnections((prev) => {
        const next = new Map(prev);
        next.set(robot.id, { ros, status: 'connected', robot });
        return next;
      });

      startKeepAlive(robot.id, ros);

      // Setup disconnect listener with auto-reconnect
      ros.on('close', () => {
        // Ignore close events from sockets a newer connect superseded
        if (activeRosByIdRef.current.get(robot.id) !== ros) return;
        activeRosByIdRef.current.delete(robot.id);
        stopKeepAlive(robot.id);

        if (disposedRef.current || manualDisconnectsRef.current.has(robot.id)) {
          removeConnection(robot.id);
          manualDisconnectsRef.current.delete(robot.id);
          return;
        }

        updateConnection(robot.id, { status: 'idle', ros: undefined });
        console.log(`[MultiRobot] Connection lost to ${robot.name}, scheduling reconnect...`);
        scheduleRobotReconnect(robot);
      });
    } catch (error) {
      console.error(`[MultiRobot] Failed to connect to ${robot.name}:`, error);
      const attempts = reconnectRef.current.get(robot.id)?.attempts ?? 0;
      if (attempts > 0) {
        // Mid-retry-cycle failure: keep the row visible instead of silently
        // dropping the robot (the old behavior after its single flat retry).
        updateConnection(robot.id, { status: 'error', ros: undefined });
      } else {
        removeConnection(robot.id);
      }
      throw error;
    }
  }, [connections, startKeepAlive, stopKeepAlive, updateConnection, removeConnection, scheduleRobotReconnect]);

  // Keep the ref pointing at the freshest closure (no dep array on purpose).
  useEffect(() => {
    connectRobotRef.current = connectRobot;
  });

  const disconnectRobot = useCallback((robotId: string) => {
    manualDisconnectsRef.current.add(robotId);
    cancelReconnect(robotId);
    stopKeepAlive(robotId);

    const activeRos = activeRosByIdRef.current.get(robotId);
    if (activeRos?.isConnected) {
      activeRos.close(); // close handler removes the row
    } else {
      activeRosByIdRef.current.delete(robotId);
      manualDisconnectsRef.current.delete(robotId);
      removeConnection(robotId);
    }
  }, [cancelReconnect, stopKeepAlive, removeConnection]);

  const disconnectAll = useCallback(() => {
    connections.forEach((_conn, robotId) => {
      manualDisconnectsRef.current.add(robotId);
      cancelReconnect(robotId);
      stopKeepAlive(robotId);
      const activeRos = activeRosByIdRef.current.get(robotId);
      if (activeRos?.isConnected) {
        activeRos.close();
      }
      activeRosByIdRef.current.delete(robotId);
    });
    setConnections(new Map());
  }, [connections, cancelReconnect, stopKeepAlive]);

  const getConnection = useCallback((robotId: string) => {
    return connections.get(robotId);
  }, [connections]);

  const connectedRobots = Array.from(connections.values())
    .filter((c) => c.status === 'connected')
    .map((c) => c.robot);

  // Auto-clear controlledRobotId when the controlled robot disconnects
  useEffect(() => {
    if (controlledRobotId) {
      const conn = connections.get(controlledRobotId);
      if (!conn || conn.status !== 'connected') {
        setControlledRobotId(null);
      }
    }
  }, [controlledRobotId, connections]);

  // Cleanup on unmount. Ref-based on purpose: the old implementation closed
  // over the initial (empty) `connections` Map and so never closed anything.
  useEffect(() => {
    // StrictMode dev double-mount runs cleanup once before the real lifetime —
    // reactivate on (re)mount or reconnects would stay permanently disabled.
    disposedRef.current = false;
    return () => {
      disposedRef.current = true;
      reconnectRef.current.forEach((state) => {
        if (state.timer) clearTimeout(state.timer);
      });
      reconnectRef.current.clear();
      keepAliveIntervalsRef.current.forEach((interval) => clearInterval(interval));
      keepAliveIntervalsRef.current.clear();
      activeRosByIdRef.current.forEach((ros) => {
        try { ros.close(); } catch { /* ignore */ }
      });
      activeRosByIdRef.current.clear();
    };
  }, []);

  return (
    <MultiRobotContext.Provider
      value={{
        connections,
        connectRobot,
        disconnectRobot,
        disconnectAll,
        getConnection,
        connectedRobots,
        controlledRobotId,
        setControlledRobotId,
      }}
    >
      {children}
    </MultiRobotContext.Provider>
  );
};

export function useMultiRobot() {
  const context = useContext(MultiRobotContext);
  if (!context) {
    throw new Error('useMultiRobot must be used within a MultiRobotProvider');
  }
  return context;
}
