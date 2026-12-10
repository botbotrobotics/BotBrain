'use client';

import { useState, useCallback, useRef, useEffect } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { CommandMeta, useRobotActiveCommand } from '@/contexts/ActiveCommandContext';
import * as ROSLIB from 'roslib';

// ============ Nav2 Message Types ============

interface PoseStamped {
  header: {
    stamp: { sec: number; nanosec: number };
    frame_id: string;
  };
  pose: {
    position: { x: number; y: number; z: number };
    orientation: { x: number; y: number; z: number; w: number };
  };
}

// FollowWaypoints action goal
interface FollowWaypointsGoal {
  poses: PoseStamped[];
}

// FollowWaypoints action feedback
interface FollowWaypointsFeedback {
  current_waypoint: number;
}

// WaypointStatus from nav2_msgs (newer Nav2 versions)
interface WaypointStatus {
  waypoint_index: number;
  waypoint_pose: PoseStamped;
  waypoint_status: number; // 0 = success, others = failure
  error_code: number;
  error_msg: string;
}

// FollowWaypoints action result
// Note: In older Nav2 versions, missed_waypoints was int32[]
// In newer versions (Rolling/Jazzy), it's WaypointStatus[]
interface FollowWaypointsResult {
  // Can be either number[] (old) or WaypointStatus[] (new)
  missed_waypoints: number[] | WaypointStatus[];
  error_code?: number;
  error_msg?: string;
}

// Error codes from Nav2
export enum FollowWaypointsErrorCode {
  NONE = 0,
  UNKNOWN = 600,
  TASK_EXECUTOR_FAILED = 601,
  NO_VALID_WAYPOINTS = 602,
  STOP_ON_MISSED_WAYPOINT = 603,
}

// ============ Hook Input/Output Types ============

export interface Waypoint {
  x: number;
  y: number;
  theta: number;
  id?: string;
}

export interface NavigationConfig {
  /** Whether to abort route if a single waypoint fails. Default: false */
  stopOnFailure: boolean;
}

export type NavigationStatus =
  | 'idle'
  | 'ready'
  | 'navigating'
  | 'completed'
  | 'cancelled'
  | 'failed';

export interface NavigationProgress {
  currentWaypointIndex: number;
  totalWaypoints: number;
  missedWaypoints: number[];
  startTime: number | null;
  elapsedTime: number;
}

export interface NavigationError {
  code: FollowWaypointsErrorCode;
  message: string;
  failedWaypointIndices: number[];
}

/** Per-call tuning for single-goal navigation (navigateToPoint). */
export interface NavigateOptions {
  /** Success radius around the goal (m). Clamped to at least the default 0.6. */
  arrivalRadiusM?: number;
  /** Hard cap on the wait (ms). Default 300s. */
  timeoutMs?: number;
  /** Fail early when the distance to the goal hasn't improved for this long
   * (ms) — catches silently-rejected goals. 0 disables. Default 90s. */
  noProgressTimeoutMs?: number;
}

// Result type for Promise-based navigation
export interface NavigationResult {
  success: boolean;
  missedWaypoints: number[];
  error?: NavigationError;
  /** Distance (m) from the robot to the goal when the result resolved.
   * Lets callers treat a near-miss as "close enough" (e.g. patrol). */
  finalDistanceM?: number;
}

/** A route's entry in the active command. A route sent to a single place
 * can show as going there. */
export interface RouteCommandMeta extends CommandMeta {
  kind?: 'route' | 'place';
}

export interface UseFollowWaypointsReturn {
  // Actions
  startNavigation: (waypoints: Waypoint[], config?: Partial<NavigationConfig>, meta?: RouteCommandMeta) => boolean;
  cancelNavigation: () => boolean;
  /** Promise-based navigation - awaits until navigation completes, fails, or is cancelled */
  navigateAsync: (
    waypoints: Waypoint[],
    config?: Partial<NavigationConfig>,
    meta?: RouteCommandMeta
  ) => Promise<NavigationResult>;

  // State
  status: NavigationStatus;
  progress: NavigationProgress;
  error: NavigationError | null;

  // Connection info
  isConnected: boolean;
  isActionServerAvailable: boolean;
}

// ============ Constants ============

const DEFAULT_CONFIG: NavigationConfig = {
  stopOnFailure: false,
};

const FOLLOW_WAYPOINTS_ACTION = '/follow_waypoints';
const FOLLOW_WAYPOINTS_ACTION_TYPE = 'nav2_msgs/action/FollowWaypoints';

// ============ Helper Functions ============

/**
 * Convert yaw angle (theta) to quaternion orientation.
 */
function yawToQuaternion(theta: number): { x: number; y: number; z: number; w: number } {
  return {
    x: 0,
    y: 0,
    z: Math.sin(theta / 2),
    w: Math.cos(theta / 2),
  };
}

// ============ Main Hook ============

/**
 * Hook for waypoint navigation using Nav2's FollowWaypoints action server.
 *
 * This implementation uses the ROS2 Action API (roslib 2.x) which:
 * - Takes all waypoints at once
 * - Nav2 handles sequencing server-side
 * - Provides feedback on current waypoint index
 * - Returns list of missed waypoints in the result
 *
 * @example
 * ```tsx
 * const { startNavigation, cancelNavigation, status, progress } = useFollowWaypoints();
 *
 * startNavigation([
 *   { x: 1.0, y: 2.0, theta: 0 },
 *   { x: 3.0, y: 4.0, theta: Math.PI / 2 },
 * ]);
 * ```
 */
export default function useFollowWaypoints(): UseFollowWaypointsReturn {
  const { connection } = useRobotConnection();

  // State
  const [status, setStatus] = useState<NavigationStatus>('idle');
  const [progress, setProgress] = useState<NavigationProgress>({
    currentWaypointIndex: 0,
    totalWaypoints: 0,
    missedWaypoints: [],
    startTime: null,
    elapsedTime: 0,
  });
  const [error, setError] = useState<NavigationError | null>(null);
  const [isConnected, setIsConnected] = useState(false);
  const [isActionServerAvailable, setIsActionServerAvailable] = useState(false);

  // Refs for managing navigation state
  // Using roslib 2.x Action class for ROS2 action support
  const actionRef = useRef<ROSLIB.Action<FollowWaypointsGoal, FollowWaypointsFeedback, FollowWaypointsResult> | null>(null);
  const currentGoalIdRef = useRef<string | null>(null);
  const timerRef = useRef<NodeJS.Timeout | null>(null);
  const navigationStartTimeRef = useRef<number | null>(null);
  const isCancelledRef = useRef(false);
  const totalWaypointsRef = useRef<number>(0);

  const activeCommand = useRobotActiveCommand();
  const startCommand = activeCommand?.startCommand;
  const clearCommand = activeCommand?.clearCommand;
  const isCurrentCommand = activeCommand?.isCurrentCommand;
  const commandTokenRef = useRef<number | null>(null);
  // Counts the starts, so a goal a newer start replaced stops touching state
  const runRef = useRef(0);

  // Ref to store Promise callbacks for navigateAsync
  const navigationPromiseRef = useRef<{
    resolve: (result: NavigationResult) => void;
    reject: (error: NavigationError) => void;
  } | null>(null);

  // Initialize action when connection changes
  useEffect(() => {
    if (!connection.ros || !connection.online) {
      setIsConnected(false);
      setIsActionServerAvailable(false);
      setStatus(prev => prev === 'ready' ? 'idle' : prev);
      actionRef.current = null;
      return;
    }

    try {
      // Create ROS2 Action client for FollowWaypoints (roslib 2.x API)
      actionRef.current = new ROSLIB.Action({
        ros: connection.ros,
        name: FOLLOW_WAYPOINTS_ACTION,
        actionType: FOLLOW_WAYPOINTS_ACTION_TYPE,
      });

      console.log('[FollowWaypoints] ROS2 Action client initialized for', FOLLOW_WAYPOINTS_ACTION);
      setIsConnected(true);
      setIsActionServerAvailable(true);
      setStatus(prev => prev === 'idle' ? 'ready' : prev);

    } catch (err) {
      console.error('[FollowWaypoints] Failed to initialize action client:', err);
      setIsConnected(false);
      setIsActionServerAvailable(false);
    }

    return () => {
      // Leave a running goal alone: the robot keeps driving the route and any
      // screen can still cancel it through the active command
      currentGoalIdRef.current = null;
    };
  }, [connection.ros, connection.online]);

  // Elapsed time updater
  useEffect(() => {
    if (status === 'navigating' && navigationStartTimeRef.current) {
      timerRef.current = setInterval(() => {
        setProgress(prev => ({
          ...prev,
          elapsedTime: Math.floor((Date.now() - (navigationStartTimeRef.current || Date.now())) / 1000),
        }));
      }, 1000);
    }

    return () => {
      if (timerRef.current) {
        clearInterval(timerRef.current);
        timerRef.current = null;
      }
    };
  }, [status]);

  // Settles the promise of navigateAsync as cancelled. A route dropped before
  // it was sent never gets a result from the robot to do it.
  const resolveCancelled = useCallback(() => {
    if (!navigationPromiseRef.current) return;
    navigationPromiseRef.current.resolve({
      success: false,
      missedWaypoints: [],
      error: {
        code: FollowWaypointsErrorCode.TASK_EXECUTOR_FAILED,
        message: 'Navigation cancelled',
        failedWaypointIndices: [],
      },
    });
    navigationPromiseRef.current = null;
  }, []);

  // Start navigation through waypoints
  const startNavigation = useCallback((
    waypoints: Waypoint[],
    config: Partial<NavigationConfig> = {},
    meta?: RouteCommandMeta
  ): boolean => {
    if (!isConnected || !actionRef.current) {
      console.error('[FollowWaypoints] Cannot start: not connected or action client not available');
      setError({
        code: FollowWaypointsErrorCode.UNKNOWN,
        message: 'Not connected to robot or action server not available',
        failedWaypointIndices: [],
      });
      return false;
    }

    if (waypoints.length === 0) {
      console.error('[FollowWaypoints] Cannot start: no waypoints provided');
      setError({
        code: FollowWaypointsErrorCode.NO_VALID_WAYPOINTS,
        message: 'No waypoints provided',
        failedWaypointIndices: [],
      });
      return false;
    }

    // A goal still running is replaced. With the active command the robot
    // drops it before the new one is sent; inside a multi-robot bridge it is
    // cancelled here as before.
    if (!startCommand && currentGoalIdRef.current && actionRef.current) {
      try {
        actionRef.current.cancelGoal(currentGoalIdRef.current);
      } catch (e) {
        // Ignore
      }
    }
    // Its callbacks go quiet from here on: its cancel or result is not this
    // goal's
    const run = ++runRef.current;
    const isReplaced = () => runRef.current !== run;
    currentGoalIdRef.current = null;

    // Reset state
    isCancelledRef.current = false;
    navigationStartTimeRef.current = Date.now();
    totalWaypointsRef.current = waypoints.length;

    console.log('[FollowWaypoints] Starting navigation');
    console.log('[FollowWaypoints] Waypoints:', waypoints.length);
    console.log('[FollowWaypoints] Config:', { ...DEFAULT_CONFIG, ...config });

    setError(null);
    setProgress({
      currentWaypointIndex: 0,
      totalWaypoints: waypoints.length,
      missedWaypoints: [],
      startTime: Date.now(),
      elapsedTime: 0,
    });
    setStatus('navigating');

    // Convert waypoints to PoseStamped array
    const poses: PoseStamped[] = waypoints.map(wp => ({
      header: {
        stamp: { sec: 0, nanosec: 0 },
        frame_id: 'map',
      },
      pose: {
        position: { x: wp.x, y: wp.y, z: 0.0 },
        orientation: yawToQuaternion(wp.theta),
      },
    }));

    // Create the goal message
    const goalMessage: FollowWaypointsGoal = {
      poses: poses,
    };

    // This goal's entry in the active command, set once the goal is sent
    const goalCommand: { token: number | null } = { token: null };

    // Ends this goal's command, also when the screen that sent it has closed
    const endGoalCommand = () => {
      if (goalCommand.token === null) return;
      clearCommand?.(goalCommand.token);
      if (commandTokenRef.current === goalCommand.token) commandTokenRef.current = null;
      goalCommand.token = null;
    };

    // Result callback - called when action completes successfully
    const resultCallback = (result: FollowWaypointsResult) => {
      // Its command ended before the result: cancelled from anywhere, or a
      // newer command took over. A cancel on the way to the last waypoint
      // ends the route as succeeded with that waypoint missed, so that is no
      // completion either.
      const commandEnded =
        goalCommand.token !== null && !!isCurrentCommand && !isCurrentCommand(goalCommand.token);
      endGoalCommand();
      if (isReplaced()) return;
      if (isCancelledRef.current || commandEnded) {
        console.log('[FollowWaypoints] Goal was cancelled, ignoring result');
        isCancelledRef.current = true;
        setStatus(prev => (prev === 'navigating' ? 'cancelled' : prev));
        resolveCancelled();
        currentGoalIdRef.current = null;
        return;
      }

      console.log('[FollowWaypoints] Navigation completed');
      console.log('[FollowWaypoints] Full result:', JSON.stringify(result, null, 2));
      console.log('[FollowWaypoints] Result error_code:', result.error_code);
      console.log('[FollowWaypoints] Result error_msg:', result.error_msg);
      console.log('[FollowWaypoints] Raw missed_waypoints type:', typeof result.missed_waypoints);
      console.log('[FollowWaypoints] Raw missed_waypoints:', result.missed_waypoints);

      // Parse missed_waypoints - handle both old (int32[]) and new (WaypointStatus[]) formats
      // Also handle edge cases where rosbridge might send unexpected formats
      let missedIndices: number[] = [];
      const rawMissedWaypoints = result.missed_waypoints;

      if (rawMissedWaypoints && Array.isArray(rawMissedWaypoints) && rawMissedWaypoints.length > 0) {
        // Check if it's the new WaypointStatus[] format or old number[] format
        const firstItem = rawMissedWaypoints[0];
        console.log('[FollowWaypoints] First missed_waypoint item type:', typeof firstItem);
        console.log('[FollowWaypoints] First missed_waypoint item:', firstItem);

        if (typeof firstItem === 'object' && firstItem !== null && 'waypoint_index' in firstItem) {
          // New format: WaypointStatus[]
          console.log('[FollowWaypoints] Using new WaypointStatus[] format');
          const waypointStatuses = rawMissedWaypoints as WaypointStatus[];
          missedIndices = waypointStatuses.map(ws => ws.waypoint_index);

          // Log detailed error info for each missed waypoint
          waypointStatuses.forEach(ws => {
            console.log(`[FollowWaypoints] Missed waypoint ${ws.waypoint_index}: error_code=${ws.error_code}, error_msg="${ws.error_msg}"`);
          });
        } else if (typeof firstItem === 'number') {
          // Old format: number[]
          console.log('[FollowWaypoints] Using old int32[] format');
          missedIndices = rawMissedWaypoints as number[];
        } else {
          // Unknown format - try to extract what we can
          console.warn('[FollowWaypoints] Unknown missed_waypoints format, attempting to parse');
          missedIndices = rawMissedWaypoints.map((item: unknown, idx: number) => {
            if (typeof item === 'number') return item;
            if (typeof item === 'object' && item !== null && 'waypoint_index' in item) {
              return (item as WaypointStatus).waypoint_index;
            }
            console.warn(`[FollowWaypoints] Could not parse missed_waypoint at index ${idx}:`, item);
            return idx; // Fallback to index
          });
        }
      }

      console.log('[FollowWaypoints] Parsed missed waypoint indices:', missedIndices);

      setProgress(prev => ({
        ...prev,
        currentWaypointIndex: totalWaypointsRef.current,
        missedWaypoints: missedIndices,
      }));

      let navigationError: NavigationError | undefined;
      if (missedIndices.length > 0) {
        const errorMessage = result.error_msg
          ? `${result.error_msg} (${missedIndices.length} missed waypoint(s))`
          : `Completed with ${missedIndices.length} missed waypoint(s)`;
        navigationError = {
          code: result.error_code || FollowWaypointsErrorCode.TASK_EXECUTOR_FAILED,
          message: errorMessage,
          failedWaypointIndices: missedIndices,
        };
        setError(navigationError);
      }

      // Resolve the promise if it exists
      if (navigationPromiseRef.current) {
        navigationPromiseRef.current.resolve({
          success: missedIndices.length === 0,
          missedWaypoints: missedIndices,
          error: navigationError,
        });
        navigationPromiseRef.current = null;
      }

      // Mark as completed regardless of missed waypoints
      setStatus('completed');
      currentGoalIdRef.current = null;
    };

    // Feedback callback - called during action execution
    const feedbackCallback = (feedback: FollowWaypointsFeedback) => {
      if (isReplaced() || isCancelledRef.current) return;

      console.log(`[FollowWaypoints] Feedback: current_waypoint = ${feedback.current_waypoint}`);

      setProgress(prev => ({
        ...prev,
        currentWaypointIndex: feedback.current_waypoint,
      }));
    };

    // Failed callback - called when action fails or is cancelled
    const failedCallback = (errorMsg: string) => {
      endGoalCommand();
      if (isReplaced()) return;
      const failedError: NavigationError = {
        code: FollowWaypointsErrorCode.TASK_EXECUTOR_FAILED,
        message: errorMsg || 'Navigation failed',
        failedWaypointIndices: [],
      };

      if (isCancelledRef.current) {
        console.log('[FollowWaypoints] Goal was cancelled');
        setStatus('cancelled');

        // Resolve promise with cancelled status (not reject, since cancellation is expected)
        if (navigationPromiseRef.current) {
          navigationPromiseRef.current.resolve({
            success: false,
            missedWaypoints: [],
            error: { ...failedError, message: 'Navigation cancelled' },
          });
          navigationPromiseRef.current = null;
        }
      } else {
        console.error('[FollowWaypoints] Action failed:', errorMsg);
        setStatus('failed');
        setError(failedError);

        // Reject the promise on failure
        if (navigationPromiseRef.current) {
          navigationPromiseRef.current.reject(failedError);
          navigationPromiseRef.current = null;
        }
      }
      currentGoalIdRef.current = null;
    };

    // Send the goal using roslib 2.x API
    const send = (): boolean => {
      console.log('[FollowWaypoints] Sending goal to', FOLLOW_WAYPOINTS_ACTION);
      const goalId = actionRef.current?.sendGoal(
        goalMessage,
        resultCallback,
        feedbackCallback,
        failedCallback
      );

      if (!goalId) {
        console.error('[FollowWaypoints] Failed to send goal');
        const sendError: NavigationError = {
          code: FollowWaypointsErrorCode.UNKNOWN,
          message: 'Failed to send goal to action server',
          failedWaypointIndices: [],
        };
        setStatus('failed');
        setError(sendError);
        // A send held for the previous command's cancel fails after
        // navigateAsync returned, so its promise learns here
        if (navigationPromiseRef.current && !isReplaced()) {
          navigationPromiseRef.current.reject(sendError);
          navigationPromiseRef.current = null;
        }
        return false;
      }

      currentGoalIdRef.current = goalId;
      console.log('[FollowWaypoints] Goal sent with ID:', goalId);
      return true;
    };

    if (!startCommand) return send();

    // Sent once the robot has dropped whatever it was running
    const token = startCommand(meta?.kind ?? 'route', meta, send);
    if (token === null) return false;
    goalCommand.token = token;
    commandTokenRef.current = token;
    return true;
  }, [isConnected, startCommand, clearCommand, isCurrentCommand, resolveCancelled]);

  // Promise-based navigation - awaits until navigation completes
  const navigateAsync = useCallback((
    waypoints: Waypoint[],
    config: Partial<NavigationConfig> = {},
    meta?: RouteCommandMeta
  ): Promise<NavigationResult> => {
    return new Promise((resolve, reject) => {
      // Pre-check connection state to provide accurate error messages
      // (avoids stale closure issue with error state)
      if (!isConnected || !actionRef.current) {
        console.error('[FollowWaypoints] navigateAsync: Not connected or action client not available');
        reject({
          code: FollowWaypointsErrorCode.UNKNOWN,
          message: 'Not connected to robot or action server not available',
          failedWaypointIndices: [],
        });
        return;
      }

      if (!waypoints || waypoints.length === 0) {
        console.error('[FollowWaypoints] navigateAsync: No waypoints provided');
        reject({
          code: FollowWaypointsErrorCode.NO_VALID_WAYPOINTS,
          message: 'No waypoints provided',
          failedWaypointIndices: [],
        });
        return;
      }

      // Store the promise callbacks
      navigationPromiseRef.current = { resolve, reject };

      // Start navigation
      const started = startNavigation(waypoints, config, meta);

      if (!started) {
        // Navigation failed to start - reject immediately
        navigationPromiseRef.current = null;
        reject({
          code: FollowWaypointsErrorCode.UNKNOWN,
          message: 'Failed to start navigation',
          failedWaypointIndices: [],
        });
      }
      // If started successfully, the promise will be resolved/rejected
      // by the resultCallback or failedCallback
    });
  }, [startNavigation, isConnected]);

  // Cancel navigation, through the robot's Nav2 cancel service only:
  // cancelling FollowWaypoints straight through its action can lock the
  // waypoint follower
  const cancelNavigation = useCallback((): boolean => {
    console.log('[FollowWaypoints] Cancel requested');

    isCancelledRef.current = true;

    // Clear timer
    if (timerRef.current) {
      clearInterval(timerRef.current);
      timerRef.current = null;
    }

    const goalId = currentGoalIdRef.current;
    currentGoalIdRef.current = null;
    setStatus('cancelled');
    resolveCancelled();

    if (activeCommand) {
      // Stops whatever the robot runs, wherever it was sent from, and a route
      // still waiting to be sent
      commandTokenRef.current = null;
      return activeCommand.cancel();
    }

    if (!connection.ros) {
      console.warn('[FollowWaypoints] Cannot call cancel service: no ROS connection');
      return false;
    }

    try {
      const cancelService = new ROSLIB.Service({
        ros: connection.ros,
        name: '/cancel_nav2_goal',
        serviceType: 'std_srvs/Trigger'
      });
      cancelService.callService({}, (result) => {
        console.log('[FollowWaypoints] Nav2 cancel service response:', result);
      }, (error) => {
        // A robot without that service: cancel the goal itself
        if (/does not exist/i.test(String(error)) && goalId && actionRef.current) {
          console.warn('[FollowWaypoints] No Nav2 cancel service on this robot, cancelling the goal directly');
          try {
            actionRef.current.cancelGoal(goalId);
          } catch (e) {
            console.error('[FollowWaypoints] Error cancelling goal:', e);
          }
          return;
        }
        console.error('[FollowWaypoints] Nav2 cancel service error:', error);
      });
    } catch (e) {
      console.error('[FollowWaypoints] Failed to call cancel service:', e);
      return false;
    }

    console.log('[FollowWaypoints] Navigation cancelled');

    return true;
  }, [connection.ros, activeCommand, resolveCancelled]);

  // Our route ended elsewhere: cancelled from another screen, replaced by a
  // newer command, finished per the robot without a result reaching us, or
  // dropped before it was sent
  useEffect(() => {
    const token = commandTokenRef.current;
    if (token === null || !activeCommand || activeCommand.isCurrentCommand(token)) return;
    commandTokenRef.current = null;
    isCancelledRef.current = true;
    setStatus(prev => (prev === 'navigating' ? 'cancelled' : prev));
    if (!currentGoalIdRef.current) resolveCancelled();
  }, [activeCommand, resolveCancelled]);

  // Cleanup on unmount. A running goal is left to the robot: the route goes on
  // and the command bar offers to cancel it while this screen is closed.
  useEffect(() => {
    return () => {
      isCancelledRef.current = true;

      if (timerRef.current) {
        clearInterval(timerRef.current);
      }

      // Resolve any pending promise on unmount
      if (navigationPromiseRef.current) {
        navigationPromiseRef.current.resolve({
          success: false,
          missedWaypoints: [],
          error: {
            code: FollowWaypointsErrorCode.UNKNOWN,
            message: 'Component unmounted during navigation',
            failedWaypointIndices: [],
          },
        });
        navigationPromiseRef.current = null;
      }
    };
  }, []);

  return {
    startNavigation,
    cancelNavigation,
    navigateAsync,
    status,
    progress,
    error,
    isConnected,
    isActionServerAvailable,
  };
}
