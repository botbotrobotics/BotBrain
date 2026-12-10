'use client';

import * as ROSLIB from 'roslib';
import RobotConnectionData from '@/interfaces/RobotConnectionData';
import React, {
  createContext,
  useState,
  useContext,
  ReactNode,
  useEffect,
  useMemo,
  useRef,
} from 'react';
import { Database } from '@/types/database.types';
import { auditLogger } from '@/utils/audit-logger';
import { TopicManager } from '@/utils/ros/TopicManager';
import { createRosConnection } from '@/utils/ros/create-ros';
import { LOCAL_USER_ID } from '@/utils/local-user';

type Robot = Database['public']['Tables']['robots']['Row'];

export type ConnectionStatus = 'idle' | 'connecting' | 'connected' | 'error';

export interface RobotContextType {
  connection: RobotConnectionData;
  connectionStatus: ConnectionStatus;
  lastError: string | null;
  topicManager: TopicManager | null;
  updateRobot: (newData: Partial<RobotConnectionData>) => void;
  connectToRobot: (ipAddress: string, timeoutMs?: number) => Promise<void>;
  connectToRobotWithInfo: (robot: Robot, timeoutMs?: number) => Promise<void>;
  disconnectRobot: () => void;
}

export const RobotConnectionContext = createContext<RobotContextType | undefined>(
  undefined
);

// --- Split contexts for future narrow subscriptions ---------------------------
// The unified RobotConnectionContext above is retained as a compatibility shim,
// but new consumers should prefer `useRobotConnectivity()` or `useRobotResources()`
// to avoid re-rendering on unrelated slices of state.

interface RobotConnectivityValue {
  connection: RobotConnectionData;
  connectionStatus: ConnectionStatus;
  lastError: string | null;
}

interface RobotResourcesValue {
  topicManager: TopicManager | null;
  updateRobot: (newData: Partial<RobotConnectionData>) => void;
  connectToRobot: (ipAddress: string, timeoutMs?: number) => Promise<void>;
  connectToRobotWithInfo: (robot: Robot, timeoutMs?: number) => Promise<void>;
  disconnectRobot: () => void;
}

const RobotConnectivityContext = createContext<RobotConnectivityValue | undefined>(undefined);
const RobotResourcesContext = createContext<RobotResourcesValue | undefined>(undefined);

export const RobotConnectionProvider: React.FC<{ children: ReactNode }> = ({
  children,
}) => {
  const [connection, setRobot] = useState<RobotConnectionData>({
    ros: undefined,
    online: false,
    connectedRobot: null,
  });
  const [connectionStatus, setConnectionStatus] =
    useState<ConnectionStatus>('idle');
  const [lastError, setLastError] = useState<string | null>(null);
  
  // Track if disconnection was manual
  const isManualDisconnectRef = useRef(false);

  // Refs to avoid stale closures in ros.on('close') handler
  const connectedRobotRef = useRef<Robot | null>(null);
  const lastIpRef = useRef<string>('');
  const lastTimeoutRef = useRef<number | undefined>(undefined);

  // Reconnect backoff + keep-alive lifecycle
  const reconnectAttemptsRef = useRef(0);
  const reconnectTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const keepAliveIntervalRef = useRef<ReturnType<typeof setInterval> | null>(null);
  // The socket the app currently considers live; close events from superseded
  // sockets (e.g. after switching robots) are ignored.
  const activeRosRef = useRef<ROSLIB.Ros | null>(null);
  // Monotonic id per connect/disconnect. An in-flight attempt whose generation
  // no longer matches was superseded (new connect or disconnect happened while
  // it awaited) and must abandon without touching UI state.
  const connectGenerationRef = useRef(0);

  // Shared topic subscription manager
  const topicManagerRef = useRef<TopicManager | null>(null);

  const updateRobot = (newData: Partial<RobotConnectionData>) => {
    setRobot((prev) => ({ ...prev, ...newData }));
  };

  const MAX_RECONNECT_DELAY_MS = 15_000;

  // Schedules an auto-reconnect with exponential backoff (1s, 2s, 4s, 8s, 15s
  // cap). One pending attempt at a time; a failed attempt schedules the next,
  // a successful connect resets the counter. Unbounded on purpose: the robot
  // may come back at any time and the dashboard should find it.
  const scheduleReconnect = () => {
    if (reconnectTimerRef.current) return;
    const attempt = reconnectAttemptsRef.current;
    const delay = Math.min(1000 * 2 ** attempt, MAX_RECONNECT_DELAY_MS);
    reconnectAttemptsRef.current = attempt + 1;
    console.log(`Trying to reconnect in ${delay}ms (attempt ${attempt + 1})...`);
    reconnectTimerRef.current = setTimeout(() => {
      reconnectTimerRef.current = null;
      // The user may have disconnected (or started a manual connect, which
      // cancels this timer) during the delay window.
      if (isManualDisconnectRef.current) return;
      const savedRobot = connectedRobotRef.current;
      const savedTimeout = lastTimeoutRef.current;
      const attemptPromise = savedRobot
        ? connectToRobotWithInfo(savedRobot, savedTimeout)
        : connectToRobot(lastIpRef.current, savedTimeout);
      attemptPromise.catch((error) => {
        console.log('Automatic reconnection failed', error);
        scheduleReconnect();
      });
    }, delay);
  };

  /**
   * Core connect path shared by connectToRobot (address) and
   * connectToRobotWithInfo (robot object).
   *
   * Resolves true when this attempt won and connected; false when it was
   * superseded mid-flight (a newer connect/disconnect owns UI state);
   * rejects on failure.
   */
  const connectCore = async (target: Robot | string, timeoutMs?: number): Promise<boolean> => {
    const generation = ++connectGenerationRef.current;
    const isSuperseded = () => connectGenerationRef.current !== generation;
    try {
      setConnectionStatus('connecting');
      setLastError(null);
      // Don't reset the flag here - wait until after connection

      // This connect supersedes any scheduled auto-reconnect
      if (reconnectTimerRef.current) {
        clearTimeout(reconnectTimerRef.current);
        reconnectTimerRef.current = null;
      }

      // If no timeout specified, try to get from user settings or use default
      let connectionTimeout = timeoutMs;
      if (!connectionTimeout) {
        try {
          // Import the shared Supabase client
          const { createSupabaseClient } = await import('@/utils/supabase-client');
          const supabase = createSupabaseClient();

          // Get user profile with timeout setting
          const { data: profile } = await supabase
            .from('user_profiles')
            .select('connection_timeout')
            .eq('user_id', LOCAL_USER_ID)
            .single() as { data: { connection_timeout: number | null } | null };

          if (profile?.connection_timeout) {
            connectionTimeout = profile.connection_timeout;
          }
        } catch (error) {
          console.log('Could not load user timeout preference:', error);
        }
      }

      // Default to 20 seconds if still not set
      if (!connectionTimeout) {
        connectionTimeout = 20000;
      }

      if (isSuperseded()) return false;

      // Disconnect existing connection if any (via the ref — the `connection`
      // closure is stale when this runs from a reconnect timer)
      const existingRos = activeRosRef.current;
      if (existingRos && existingRos.isConnected) {
        // Set manual disconnect flag to prevent auto-reconnect
        isManualDisconnectRef.current = true;
        existingRos.close();
      }

      // Opens the socket and resolves once connected. Any failure rejects and
      // feeds the same backoff.
      console.log(`Using connection timeout: ${connectionTimeout}ms`);
      const ros = await createRosConnection(target, { timeoutMs: connectionTimeout });

      if (isSuperseded()) {
        // A newer connect/disconnect won while we were connecting.
        try { ros.close(); } catch { /* ignore */ }
        return false;
      }

      // Successfully connected - now reset the manual disconnect flag
      console.log('Connected to ROS via websocket!');
      isManualDisconnectRef.current = false;
      reconnectAttemptsRef.current = 0;
      activeRosRef.current = ros;
      lastIpRef.current = typeof target === 'string' ? target : target.address;
      lastTimeoutRef.current = connectionTimeout;
      updateRobot({ ros, online: true });
      setConnectionStatus('connected');

      // Initialize or reattach TopicManager
      if (topicManagerRef.current) {
        topicManagerRef.current.setRos(ros);
      } else {
        topicManagerRef.current = new TopicManager(ros);
      }

      // Setup disconnect listener with auto-reconnect
      // Uses refs to avoid stale closure over connection state
      ros.on('close', () => {
        // Ignore close events from sockets this connection superseded
        // (e.g. switching robots), or they would resurrect a reconnect
        // to the old robot and tear down the new keep-alive.
        if (activeRosRef.current !== ros) return;

        console.log('Connection closed.');
        if (keepAliveIntervalRef.current) {
          clearInterval(keepAliveIntervalRef.current);
          keepAliveIntervalRef.current = null;
        }
        updateRobot({ online: false });
        setConnectionStatus('idle');

        // Only attempt to reconnect if it wasn't a manual disconnect
        if (!isManualDisconnectRef.current) {
          scheduleReconnect();
        } else {
          console.log('Manual disconnect - not reconnecting');
          isManualDisconnectRef.current = false;
        }
      });

      // Add keep-alive ping to maintain connection. Only one interval may
      // live at a time — during reconnect churn old ones could briefly stack.
      if (keepAliveIntervalRef.current) {
        clearInterval(keepAliveIntervalRef.current);
      }
      const keepAliveInterval = setInterval(() => {
        if (ros && ros.isConnected) {
          // Send a simple service call to keep the connection alive
          try {
            const pingService = new ROSLIB.Service({
              ros: ros,
              name: '/rosapi/get_time',
              serviceType: 'rosapi/GetTime',
            });

            pingService.callService(
              {},
              () => {},
              (error) => {
                console.log('Ping error, connection may be unstable', error);
                // Clear and reinitialize connection if ping fails
                if (ros.isConnected) {
                  ros.close();
                }
              }
            );
          } catch {
            // Ignore errors on ping
          }
        } else {
          clearInterval(keepAliveInterval);
          // Only null the ref if it still points at this interval — a newer
          // connection may have installed its own by now.
          if (keepAliveIntervalRef.current === keepAliveInterval) {
            keepAliveIntervalRef.current = null;
          }
        }
      }, 10000); // Send ping every 10 seconds instead of 30
      keepAliveIntervalRef.current = keepAliveInterval;
      return true;
    } catch (error) {
      console.log('Error connecting to ROS');
      console.error(error);
      // Reset manual disconnect flag on error too
      isManualDisconnectRef.current = false;
      // A superseded attempt must not clobber the winning attempt's UI state.
      if (!isSuperseded()) {
        updateRobot({ online: false });
        setConnectionStatus('error');
        setLastError(
          error instanceof Error ? error.message : 'Unknown connection error'
        );
      }

      // Don't auto-retry on manual connection attempts
      throw error;
    }
  };

  /**
   * Connects to the robot with the given IP address (manual/LAN path).
   * @param ipAddress The IP address to connect to
   * @param timeoutMs The connection timeout in milliseconds (optional)
   */
  const connectToRobot = async (ipAddress: string, timeoutMs?: number): Promise<void> => {
    await connectCore(ipAddress, timeoutMs);
  };

  /**
   * Initialize the ROS connection - try to connect to favorite robot
   */
  const initializeRosConnection = async () => {
    // Check if we should auto-connect to a favorite robot
    const supabaseUrl = process.env.NEXT_PUBLIC_SUPABASE_URL;
    const supabaseAnonKey = process.env.NEXT_PUBLIC_SUPABASE_ANON_KEY;
    
    if (!supabaseUrl || !supabaseAnonKey) {
      console.log('Supabase not configured, skipping auto-connect');
      return;
    }

    try {
      // Import the shared Supabase client
      const { createSupabaseClient } = await import('@/utils/supabase-client');
      const supabase = createSupabaseClient();
      
      // Check for saved robot ID in localStorage
      const savedRobotId = localStorage.getItem('connectedRobotId');
      
      // Query for favorite robot or saved robot
      let robot: Robot | null = null;

      if (savedRobotId) {
        // Try to connect to the last connected robot
        const { data } = await supabase
          .from('robots')
          .select('*')
          .eq('user_id', LOCAL_USER_ID)
          .eq('id', savedRobotId)
          .maybeSingle() as { data: Robot | null };

        robot = data;
      } else {
        // Otherwise, connect to favorite robot
        const { data } = await supabase
          .from('robots')
          .select('*')
          .eq('user_id', LOCAL_USER_ID)
          .eq('is_favorite', true)
          .maybeSingle() as { data: Robot | null };

        robot = data;
      }

      if (!robot) {
        console.log('No favorite/saved robot found');
        return;
      }

      // Try to connect to the robot
      console.log(`Attempting to auto-connect to ${robot.name}`);
      await connectToRobotWithInfo(robot);
    } catch (error) {
      console.log('Auto-connect failed:', error);
      // Don't throw, just log - this is a best-effort auto-connect
    }
  };

  /**
   * Connects to a robot with full robot information
   * @param robot The robot object containing all details
   * @param timeoutMs The connection timeout in milliseconds (optional)
   */
  const connectToRobotWithInfo = async (robot: Robot, timeoutMs?: number): Promise<void> => {
    try {
      // First connect to the robot
      const won = await connectCore(robot, timeoutMs);
      if (!won) return; // superseded mid-flight — the newer attempt owns state

      // If successful, update the connected robot info
      connectedRobotRef.current = robot;
      updateRobot({ connectedRobot: robot });
      
      // Save the robot ID to local storage for persistence
      if (typeof window !== 'undefined') {
        localStorage.setItem('connectedRobotId', robot.id);
      }
      
      // Log successful connection
      await auditLogger.logRobotConnect(robot.id, robot.name, robot.address);
    } catch (error) {
      // Log failed connection
      await auditLogger.logRobotConnectionFailed(
        robot.address, 
        error instanceof Error ? error.message : 'Unknown error'
      );
      
      // If connection fails, clear any connected robot info
      updateRobot({ connectedRobot: null });
      if (typeof window !== 'undefined') {
        localStorage.removeItem('connectedRobotId');
      }
      throw error;
    }
  };

  /**
   * Disconnects from the current robot
   */
  const disconnectRobot = () => {
    // Set manual disconnect flag before closing
    isManualDisconnectRef.current = true;
    // Abort any in-flight connect attempt
    connectGenerationRef.current++;

    // Cancel any scheduled auto-reconnect and the keep-alive ping
    if (reconnectTimerRef.current) {
      clearTimeout(reconnectTimerRef.current);
      reconnectTimerRef.current = null;
    }
    if (keepAliveIntervalRef.current) {
      clearInterval(keepAliveIntervalRef.current);
      keepAliveIntervalRef.current = null;
    }
    reconnectAttemptsRef.current = 0;
    activeRosRef.current = null;

    // Log disconnection
    if (connection.connectedRobot) {
      auditLogger.logRobotDisconnect(connection.connectedRobot.id, connection.connectedRobot.name);
    }
    
    // Clean up TopicManager
    if (topicManagerRef.current) {
      topicManagerRef.current.destroy();
      topicManagerRef.current = null;
    }

    if (connection.ros && connection.ros.isConnected) {
      connection.ros.close();
    }
    connectedRobotRef.current = null;
    updateRobot({ ros: undefined, online: false, connectedRobot: null });
    setConnectionStatus('idle');
    if (typeof window !== 'undefined') {
      localStorage.removeItem('connectedRobotId');
    }
  };

  useEffect(() => {
    // Wait a bit for auth to initialize
    const timer = setTimeout(() => {
      initializeRosConnection();
    }, 1000);

    return () => clearTimeout(timer);
  }, []);

  // Narrow slice A: things that change often (connect / disconnect / reconnect).
  const connectivityValue = useMemo<RobotConnectivityValue>(
    () => ({ connection, connectionStatus, lastError }),
    [connection, connectionStatus, lastError],
  );

  // Narrow slice B: stable callbacks + TopicManager. Only changes when the
  // topicManager instance itself is replaced, which is once per connect/disconnect.
  const resourcesValue = useMemo<RobotResourcesValue>(
    () => ({
      topicManager: topicManagerRef.current,
      updateRobot,
      connectToRobot,
      connectToRobotWithInfo,
      disconnectRobot,
    }),
    // topicManagerRef.current is referenced via `connection` transitions, and the
    // callbacks are defined in-component without useCallback — so this memo is
    // invalidated together with the connectivity slice for now. Migrating the
    // callbacks to useCallback (future work) would let this value stay stable
    // across reconnects too.
    [connection, connectionStatus, lastError],
  );

  // Compatibility value: legacy useRobotConnection() consumers continue to work
  // without changes. New code should use useRobotConnectivity / useRobotResources.
  const legacyValue = useMemo(
    () => ({ ...connectivityValue, ...resourcesValue }),
    [connectivityValue, resourcesValue],
  );

  return (
    <RobotConnectionContext.Provider value={legacyValue}>
      <RobotConnectivityContext.Provider value={connectivityValue}>
        <RobotResourcesContext.Provider value={resourcesValue}>
          {children}
        </RobotResourcesContext.Provider>
      </RobotConnectivityContext.Provider>
    </RobotConnectionContext.Provider>
  );
};

export const useRobotConnection = () => {
  const context = useContext(RobotConnectionContext);
  if (!context) {
    throw new Error(
      'useRobotConnection must be used within a RobotConnectionProvider'
    );
  }
  return context;
};

/**
 * Narrow hook for consumers that only need connectivity state (online, status, errors).
 * Prefer this over `useRobotConnection()` to avoid re-rendering on topicManager
 * or callback changes.
 */
export const useRobotConnectivity = () => {
  const ctx = useContext(RobotConnectivityContext);
  if (!ctx) {
    throw new Error('useRobotConnectivity must be used within a RobotConnectionProvider');
  }
  return ctx;
};

/**
 * Narrow hook for consumers that only need the TopicManager or connect/disconnect
 * callbacks. Changes only on reconnect events.
 */
export const useRobotResources = () => {
  const ctx = useContext(RobotResourcesContext);
  if (!ctx) {
    throw new Error('useRobotResources must be used within a RobotConnectionProvider');
  }
  return ctx;
};
