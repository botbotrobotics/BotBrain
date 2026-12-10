'use client';

import { useState, useCallback, useRef, useEffect } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { CommandMeta, useRobotActiveCommand } from '@/contexts/ActiveCommandContext';
import * as ROSLIB from 'roslib';
import type { PathPose } from '@/utils/pathGeometry';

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

/** nav2_msgs/action/FollowPath goal. */
interface FollowPathGoal {
  path: {
    header: {
      stamp: { sec: number; nanosec: number };
      frame_id: string;
    };
    poses: PoseStamped[];
  };
  controller_id: string;
  goal_checker_id: string;
}

interface FollowPathFeedback {
  distance_to_goal: number;
  speed: number;
}

/** The result is std_msgs/Empty -- reaching the callback at all is the news. */
interface FollowPathResult {
  result?: Record<string, never>;
}

// ============ Hook Input/Output Types ============

export type FollowPathStatus =
  | 'idle'
  | 'ready'
  | 'following'
  | 'completed'
  | 'cancelled'
  | 'failed';

export interface FollowPathProgress {
  /** Metres left along the path, straight from the controller's feedback. */
  distanceToGoal: number;
  /** Current speed (m/s) reported by the controller. */
  speed: number;
  startTime: number | null;
  elapsedTime: number;
}

export interface FollowPathOptions {
  /** Frame the path is expressed in. Default 'map'. */
  frameId?: string;
  /** Named controller plugin; empty string uses the server's default. */
  controllerId?: string;
  /** Named goal checker plugin; empty string uses the server's default. */
  goalCheckerId?: string;
  /** Screen and path that sent the goal, for the app-wide active command. */
  meta?: CommandMeta;
}

export interface UseFollowPathReturn {
  followPath: (poses: PathPose[], options?: FollowPathOptions) => boolean;
  cancelPath: () => boolean;

  status: FollowPathStatus;
  progress: FollowPathProgress;
  error: string | null;

  isFollowing: boolean;
  isConnected: boolean;
  isActionServerAvailable: boolean;
}

// ============ Constants ============

const FOLLOW_PATH_ACTION = '/follow_path';
const FOLLOW_PATH_ACTION_TYPE = 'nav2_msgs/action/FollowPath';

const IDLE_PROGRESS: FollowPathProgress = {
  distanceToGoal: 0,
  speed: 0,
  startTime: null,
  elapsedTime: 0,
};

// ============ Helper Functions ============

/** Convert yaw angle (theta) to quaternion orientation. */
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
 * Hook for following a pre-drawn path using Nav2's FollowPath action.
 *
 * FollowPath is served by controller_server directly, so the path is executed
 * as given: no global planner runs, and nothing re-routes the robot around the
 * shape the operator drew. The local costmap still applies -- the controller
 * will slow or fail rather than drive through a newly seen obstacle -- but it
 * will not plan its own way around one.
 *
 * Poses must already be dense and oriented along the direction of travel; see
 * `buildFollowPathPoses` in src/utils/pathGeometry.ts.
 *
 * @example
 * ```tsx
 * const { followPath, cancelPath, status, progress } = useFollowPath();
 * followPath(buildFollowPathPoses(path.points));
 * ```
 */
export default function useFollowPath(): UseFollowPathReturn {
  const { connection } = useRobotConnection();

  const [status, setStatus] = useState<FollowPathStatus>('idle');
  const [progress, setProgress] = useState<FollowPathProgress>(IDLE_PROGRESS);
  const [error, setError] = useState<string | null>(null);
  const [isConnected, setIsConnected] = useState(false);
  const [isActionServerAvailable, setIsActionServerAvailable] = useState(false);

  const actionRef = useRef<ROSLIB.Action<FollowPathGoal, FollowPathFeedback, FollowPathResult> | null>(null);
  const startTimeRef = useRef<number | null>(null);
  const timerRef = useRef<NodeJS.Timeout | null>(null);

  // The goal in flight. Each sendGoal gets its own object and its callbacks
  // close over it, so a late callback from a goal that has since been replaced
  // or cancelled can be recognised and ignored rather than overwriting the
  // status of the goal that replaced it.
  const activeGoalRef = useRef<{ id: string | null; cancelled: boolean } | null>(null);

  const activeCommand = useRobotActiveCommand();
  const startCommand = activeCommand?.startCommand;
  const clearCommand = activeCommand?.clearCommand;
  const commandTokenRef = useRef<number | null>(null);

  // Initialize the action client when the connection changes
  useEffect(() => {
    if (!connection.ros || !connection.online) {
      setIsConnected(false);
      setIsActionServerAvailable(false);
      setStatus(prev => (prev === 'ready' ? 'idle' : prev));
      actionRef.current = null;
      return;
    }

    try {
      actionRef.current = new ROSLIB.Action({
        ros: connection.ros,
        name: FOLLOW_PATH_ACTION,
        actionType: FOLLOW_PATH_ACTION_TYPE,
      });

      console.log('[FollowPath] ROS2 Action client initialized for', FOLLOW_PATH_ACTION);
      setIsConnected(true);
      setIsActionServerAvailable(true);
      setStatus(prev => (prev === 'idle' ? 'ready' : prev));
    } catch (err) {
      console.error('[FollowPath] Failed to initialize action client:', err);
      setIsConnected(false);
      setIsActionServerAvailable(false);
    }

    return () => {
      // Leave a running goal alone: the robot finishes the path and the
      // command bar offers to cancel it while its page is closed
      activeGoalRef.current = null;
    };
  }, [connection.ros, connection.online]);

  // Elapsed time updater
  useEffect(() => {
    if (status === 'following' && startTimeRef.current) {
      timerRef.current = setInterval(() => {
        setProgress(prev => ({
          ...prev,
          elapsedTime: Math.floor((Date.now() - (startTimeRef.current || Date.now())) / 1000),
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

  const followPath = useCallback((poses: PathPose[], options: FollowPathOptions = {}): boolean => {
    if (!isConnected || !actionRef.current) {
      console.error('[FollowPath] Cannot start: not connected or action client not available');
      setError('Not connected to robot or FollowPath action server not available');
      setStatus('failed');
      return false;
    }

    if (poses.length < 2) {
      console.error('[FollowPath] Cannot start: a path needs at least two poses');
      setError('Path is too short to follow');
      setStatus('failed');
      return false;
    }

    // Retire any goal still running before replacing it. Marking it cancelled
    // first means its callbacks stay quiet instead of reporting a failure
    // against the goal about to take its place. With the active command the
    // robot drops it before the new one is sent; inside a multi-robot bridge
    // it is cancelled here.
    const previous = activeGoalRef.current;
    if (previous) {
      previous.cancelled = true;
      if (previous.id && !startCommand) {
        try {
          actionRef.current.cancelGoal(previous.id);
        } catch {
          // Ignore
        }
      }
      activeGoalRef.current = null;
    }

    const frameId = options.frameId ?? 'map';
    // Stamp 0 means "latest available transform" to tf2, which is what we want
    // for a path drawn minutes ago -- the same convention useFollowWaypoints
    // uses for its goals.
    const stamp = { sec: 0, nanosec: 0 };

    const goalMessage: FollowPathGoal = {
      path: {
        header: { stamp, frame_id: frameId },
        poses: poses.map(pose => ({
          header: { stamp, frame_id: frameId },
          pose: {
            position: { x: pose.x, y: pose.y, z: 0.0 },
            orientation: yawToQuaternion(pose.theta),
          },
        })),
      },
      controller_id: options.controllerId ?? '',
      goal_checker_id: options.goalCheckerId ?? '',
    };

    const goal: { id: string | null; cancelled: boolean } = { id: null, cancelled: false };
    activeGoalRef.current = goal;
    // True once this goal has been cancelled or replaced by a newer one.
    const isStale = () => goal.cancelled || activeGoalRef.current !== goal;

    // This goal's entry in the active command, set once the goal is sent
    const goalCommand: { token: number | null } = { token: null };

    // Ends this goal's command, also when the page that sent it has closed
    const endGoalCommand = () => {
      if (goalCommand.token === null) return;
      clearCommand?.(goalCommand.token);
      if (commandTokenRef.current === goalCommand.token) commandTokenRef.current = null;
      goalCommand.token = null;
    };

    startTimeRef.current = Date.now();
    setError(null);
    setProgress({ ...IDLE_PROGRESS, startTime: Date.now() });
    setStatus('following');

    console.log(`[FollowPath] Sending goal: ${poses.length} poses in frame ${frameId}`);

    const resultCallback = () => {
      endGoalCommand();
      if (isStale()) {
        console.log('[FollowPath] Ignoring result from a cancelled or replaced goal');
        return;
      }
      console.log('[FollowPath] Path completed');
      setStatus('completed');
      setProgress(prev => ({ ...prev, distanceToGoal: 0, speed: 0 }));
      activeGoalRef.current = null;
    };

    const feedbackCallback = (feedback: FollowPathFeedback) => {
      if (isStale()) return;
      setProgress(prev => ({
        ...prev,
        distanceToGoal: feedback.distance_to_goal ?? prev.distanceToGoal,
        speed: feedback.speed ?? prev.speed,
      }));
    };

    const failedCallback = (errorMsg: string) => {
      endGoalCommand();
      if (isStale()) {
        console.log('[FollowPath] Ignoring failure from a cancelled or replaced goal');
        return;
      }
      console.error('[FollowPath] Action failed:', errorMsg);
      setError(errorMsg || 'Path following failed');
      setStatus('failed');
      setProgress(prev => ({ ...prev, speed: 0 }));
      activeGoalRef.current = null;
    };

    const send = (): boolean => {
      const goalId = actionRef.current?.sendGoal(
        goalMessage,
        resultCallback,
        feedbackCallback,
        failedCallback
      );

      if (!goalId) {
        console.error('[FollowPath] Failed to send goal');
        if (activeGoalRef.current === goal) activeGoalRef.current = null;
        setError('Failed to send goal to FollowPath action server');
        setStatus('failed');
        return false;
      }

      goal.id = goalId;
      console.log('[FollowPath] Goal sent with ID:', goalId);
      return true;
    };

    if (!startCommand) return send();

    // Sent once the robot has dropped whatever it was running
    const token = startCommand('path', options.meta, send);
    if (token === null) return false;
    goalCommand.token = token;
    commandTokenRef.current = token;
    return true;
  }, [isConnected, startCommand, clearCommand]);

  // Our path ended elsewhere: cancelled from another screen, replaced by a
  // newer command, or finished per the robot without a result reaching us
  useEffect(() => {
    const token = commandTokenRef.current;
    if (token === null || !activeCommand || activeCommand.isCurrentCommand(token)) return;
    commandTokenRef.current = null;
    const goal = activeGoalRef.current;
    if (goal) goal.cancelled = true;
    activeGoalRef.current = null;
    setStatus(prev => (prev === 'following' ? 'cancelled' : prev));
  }, [activeCommand]);

  const cancelPath = useCallback((): boolean => {
    const goal = activeGoalRef.current;

    if (activeCommand) {
      // Stops whatever the robot runs, wherever it was sent from. This also
      // covers a path sent before its page was reopened, which this hook no
      // longer knows the goal of.
      if (goal) goal.cancelled = true;
      activeGoalRef.current = null;
      commandTokenRef.current = null;
      setStatus(prev => (prev === 'following' ? 'cancelled' : prev));
      setProgress(prev => ({ ...prev, speed: 0 }));
      return activeCommand.cancel();
    }

    if (!goal?.id || !actionRef.current) {
      // Nothing running -- treat it as already stopped rather than an error,
      // so a Stop button is always safe to press.
      setStatus(prev => (prev === 'following' ? 'cancelled' : prev));
      return false;
    }

    goal.cancelled = true;

    try {
      actionRef.current.cancelGoal(goal.id);
      console.log('[FollowPath] Cancel sent for goal:', goal.id);
    } catch (err) {
      console.error('[FollowPath] Failed to cancel goal:', err);
      return false;
    }

    activeGoalRef.current = null;
    setStatus('cancelled');
    setProgress(prev => ({ ...prev, speed: 0 }));
    return true;
  }, [activeCommand]);

  return {
    followPath,
    cancelPath,
    status,
    progress,
    error,
    isFollowing: status === 'following',
    isConnected,
    isActionServerAvailable,
  };
}
