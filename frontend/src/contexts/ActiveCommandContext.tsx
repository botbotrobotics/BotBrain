'use client';

import { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState, ReactNode } from 'react';
import * as ROSLIB from 'roslib';
import { useRobotConnection } from './RobotConnectionContext';
import { useRoleSafe } from './RoleContext';
import { useActiveWaypoint } from './ActiveWaypointContext';
import { useNotifications } from './NotificationsContext';
import { useLanguage } from './LanguageContext';
import { getRosTopic, TopicMsgType } from '@/utils/ros/topics-and-services';
import { getRosMsgType } from '@/utils/ros/messages';
import { auditLogger } from '@/utils/audit-logger';

/**
 * The movement command the robot is running (go to point, place, waypoint
 * route or path), kept above the pages so it outlives the screen that sent it.
 * Screens use it to show their Stop again when the operator comes back, and
 * the command bar offers a cancel button while that screen is closed.
 *
 * Whether the robot is still moving comes from the Nav2 action status topics,
 * so it also survives a page reload.
 */

export type CommandKind = 'goal' | 'place' | 'route' | 'path';

export interface CommandTarget {
  x: number;
  y: number;
  theta: number;
}

export interface CommandMeta {
  /** Screen that sent the command, as registered with useCommandScreen */
  origin?: string;
  /** Item the command belongs to, e.g. the place or route id */
  id?: string;
  /** Name shown to the operator, e.g. the place name */
  label?: string;
  /** Goal pose, so a map can draw it again after remounting */
  target?: CommandTarget;
}

export interface ActiveCommand {
  kind: CommandKind;
  origin: string | null;
  id: string | null;
  label: string | null;
  target: CommandTarget | null;
  /** null when the robot reports a goal that no screen here sent (page
   * reload, another device, the robot itself) */
  token: number | null;
}

interface ActiveCommandContextType {
  /** Robot connection the command belongs to; null while offline */
  ros: ROSLIB.Ros | null;
  command: ActiveCommand | null;
  isActive: boolean;
  /** Whether the screen that sent the command is mounted */
  isOriginVisible: boolean;
  isOwnedBy: (origin: string, id?: string) => boolean;
  registerCommand: (kind: CommandKind, meta?: CommandMeta) => number;
  /**
   * Registers a command and sends it through `send` once the robot has
   * dropped whatever it was running, so the new goal never lands on top of
   * the old one; with nothing running it goes out right away. `send` is
   * skipped if the command is cancelled or replaced meanwhile, or if the robot
   * doesn't confirm the cancel; it returns whether the goal went out, and
   * false ends the command. Returns the command's token, or null when it was
   * sent right away and the send failed.
   */
  startCommand: (kind: CommandKind, meta: CommandMeta | undefined, send: () => boolean) => number | null;
  /** Clears the command only if it is still the one `token` registered */
  clearCommand: (token: number) => void;
  isCurrentCommand: (token: number) => boolean;
  /** Cancels whatever the robot is running, from any screen */
  cancel: () => boolean;
  /** Whether the last command sent from `origin` was cancelled or replaced
   * by another screen's, rather than finished */
  wasCancelled: (origin: string) => boolean;
  registerScreen: (origin: string) => () => void;
}

const NAV_ACTIONS = ['navigate_to_pose', 'follow_waypoints', 'follow_path'] as const;
type NavAction = (typeof NAV_ACTIONS)[number];
type ActionActivity = Record<NavAction, boolean>;

const IDLE_ACTIONS: ActionActivity = {
  navigate_to_pose: false,
  follow_waypoints: false,
  follow_path: false,
};

// action_msgs/msg/GoalStatus values of a goal that is still running
const RUNNING_GOAL_STATUSES = [1, 2, 3]; // ACCEPTED, EXECUTING, CANCELING

// The robot can show no running goal for a moment while one goal replaces
// another, so only drop the command once it stays idle this long
const IDLE_GRACE_MS = 1500;

// A goal the robot never reports running was rejected
const REJECT_TIMEOUT_MS = 10000;

// After a cancel or finish, ignore the robot's goals this long while it winds
// down, so the cancel button doesn't flash back. If it is still moving after
// that, the cancel didn't take and the button returns.
const WIND_DOWN_MS = 5000;

// How long a new command waits for the robot to confirm it dropped the
// previous one. Past that, the new command is not sent.
const CLEAR_TIMEOUT_MS = 5000;

interface GoalStatusArray {
  status_list?: { status: number }[];
}

/** Calls a service; resolves with its response, rejects with its error */
function callService(ros: ROSLIB.Ros, name: string, serviceType: string, request: object = {}): Promise<unknown> {
  return new Promise((resolve, reject) => {
    const service = new ROSLIB.Service({ ros, name, serviceType });
    service.callService(request, resolve, reject);
  });
}

// rosbridge's error for a service the robot doesn't have
const isMissingService = (error: unknown) => /does not exist/i.test(String(error));

/**
 * Cancels every goal of a Nav2 action straight through it: an all-zero goal
 * id and stamp means all. Resolves with whether the robot accepted it.
 */
function cancelAllActionGoals(ros: ROSLIB.Ros, action: NavAction): Promise<boolean> {
  return callService(ros, `/${action}/_action/cancel_goal`, 'action_msgs/srv/CancelGoal', {
    goal_info: { goal_id: { uuid: new Array(16).fill(0) }, stamp: { sec: 0, nanosec: 0 } },
  }).then(
    () => true,
    (error) => {
      console.warn(`[ActiveCommand] ${action} cancel failed:`, error);
      return false;
    }
  );
}

const ActiveCommandContext = createContext<ActiveCommandContextType | null>(null);

// Default values when no provider is present
const defaultValue: ActiveCommandContextType = {
  ros: null,
  command: null,
  isActive: false,
  isOriginVisible: false,
  isOwnedBy: () => false,
  registerCommand: () => 0,
  startCommand: (_kind, _meta, send) => (send() ? 0 : null),
  clearCommand: () => {},
  isCurrentCommand: () => false,
  cancel: () => false,
  wasCancelled: () => false,
  registerScreen: () => () => {},
};

export function ActiveCommandProvider({ children }: { children: ReactNode }) {
  const { connection } = useRobotConnection();
  const { hasControlPermission } = useRoleSafe();
  const { clearRoute } = useActiveWaypoint();
  const { dispatch: notify } = useNotifications();
  const { t } = useLanguage();

  const ros = connection.online && connection.ros ? connection.ros : null;

  // ── Robot side: which Nav2 actions have a running goal ──────────────────
  const [actions, setActions] = useState<ActionActivity>(IDLE_ACTIONS);
  const actionsRef = useRef(actions);
  actionsRef.current = actions;
  const statusHeardRef = useRef(false);

  useEffect(() => {
    setActions(IDLE_ACTIONS);
    statusHeardRef.current = false;
    if (!ros) return;

    const topics = NAV_ACTIONS.map((action) => {
      const topic = new ROSLIB.Topic({
        ros,
        name: `/${action}/_action/status`,
        messageType: 'action_msgs/msg/GoalStatusArray',
        throttle_rate: 0,
        queue_size: 1,
      });
      topic.subscribe((msg: unknown) => {
        statusHeardRef.current = true;
        const statuses = (msg as GoalStatusArray).status_list ?? [];
        const running = statuses.some((s) => RUNNING_GOAL_STATUSES.includes(s.status));
        setActions((prev) => (prev[action] === running ? prev : { ...prev, [action]: running }));
      });
      return topic;
    });

    return () => topics.forEach((topic) => topic.unsubscribe());
  }, [ros]);

  const robotActive = actions.navigate_to_pose || actions.follow_waypoints || actions.follow_path;
  const robotActiveRef = useRef(robotActive);
  robotActiveRef.current = robotActive;

  // ── Front side: the command a screen sent ───────────────────────────────
  const [stored, setStored] = useState<ActiveCommand | null>(null);
  const storedRef = useRef<ActiveCommand | null>(null);
  const tokenCounterRef = useRef(0);
  // Set once the robot reports the stored command running
  const confirmedRef = useRef(false);
  const [windingDown, setWindingDown] = useState(false);
  // Origins whose last command was cancelled or replaced, so they don't report
  // it as done
  const cancelledOriginsRef = useRef(new Set<string>());
  // Command registered but not sent yet, while the robot drops the one before
  // it. The goals the robot runs meanwhile are the previous command's.
  const [pendingToken, setPendingToken] = useState<number | null>(null);

  const setCommand = useCallback((next: ActiveCommand | null) => {
    const prev = storedRef.current;
    storedRef.current = next;
    setStored(next);
    // A route's map overlay outlives the tab that started it, so end it here
    // unless another route takes over
    if (prev?.kind === 'route' && next?.kind !== 'route') clearRoute();
  }, [clearRoute]);

  const registerCommand = useCallback((kind: CommandKind, meta: CommandMeta = {}) => {
    const token = ++tokenCounterRef.current;
    confirmedRef.current = false;
    const replaced = storedRef.current?.origin;
    if (replaced && replaced !== meta.origin) cancelledOriginsRef.current.add(replaced);
    if (meta.origin) cancelledOriginsRef.current.delete(meta.origin);
    setCommand({
      kind,
      origin: meta.origin ?? null,
      id: meta.id ?? null,
      label: meta.label ?? null,
      target: meta.target ?? null,
      token,
    });
    return token;
  }, [setCommand]);

  // Also hides a goal no screen here sent, while the robot stops
  const endCommand = useCallback(() => {
    setCommand(null);
    if (robotActiveRef.current) setWindingDown(true);
  }, [setCommand]);

  const clearCommand = useCallback((token: number) => {
    if (storedRef.current?.token === token) endCommand();
  }, [endCommand]);

  const isCurrentCommand = useCallback(
    (token: number) => storedRef.current?.token === token,
    []
  );

  // The command belongs to the robot it was sent to
  useEffect(() => {
    if (storedRef.current) setCommand(null);
  }, [ros, setCommand]);

  // Follow the robot: confirm the command once it runs, drop it once the
  // robot stays idle (arrived, failed, or stopped elsewhere)
  useEffect(() => {
    if (!stored || (stored.token !== null && stored.token === pendingToken)) return;
    if (robotActive) {
      confirmedRef.current = true;
      return;
    }
    if (!confirmedRef.current) return;
    const timer = setTimeout(() => {
      if (!robotActiveRef.current) setCommand(null);
    }, IDLE_GRACE_MS);
    return () => clearTimeout(timer);
  }, [stored, robotActive, pendingToken, setCommand]);

  // A goal the robot never runs was rejected. Without status topics there is
  // nothing to go by, so the command stays until cancelled or finished.
  // Counted from the send, not from a wait for the previous command.
  useEffect(() => {
    if (!stored?.token || stored.token === pendingToken) return;
    const token = stored.token;
    const timer = setTimeout(() => {
      if (!confirmedRef.current && statusHeardRef.current && storedRef.current?.token === token) {
        setCommand(null);
      }
    }, REJECT_TIMEOUT_MS);
    return () => clearTimeout(timer);
  }, [stored?.token, pendingToken, setCommand]);

  useEffect(() => {
    if (!windingDown) return;
    if (!robotActive) {
      setWindingDown(false);
      return;
    }
    const timer = setTimeout(() => setWindingDown(false), WIND_DOWN_MS);
    return () => clearTimeout(timer);
  }, [windingDown, robotActive]);

  // A goal no screen here sent.
  const reported = useMemo<ActiveCommand | null>(() => {
    if (stored || !robotActive || windingDown) return null;
    return {
      kind: actions.follow_waypoints ? 'route' : actions.navigate_to_pose ? 'goal' : 'path',
      origin: null,
      id: null,
      label: null,
      target: null,
      token: null,
    };
  }, [stored, robotActive, windingDown, actions]);

  const command = stored ?? reported;

  // ── Screens that are open, to know when the origin's own Stop shows ─────
  const [screens, setScreens] = useState<Record<string, number>>({});

  const registerScreen = useCallback((origin: string) => {
    setScreens((prev) => ({ ...prev, [origin]: (prev[origin] ?? 0) + 1 }));
    return () => {
      setScreens((prev) => {
        const next = { ...prev };
        const count = (next[origin] ?? 1) - 1;
        if (count > 0) next[origin] = count;
        else delete next[origin];
        return next;
      });
    };
  }, []);

  const isOriginVisible = !!command?.origin && !!screens[command.origin];

  const isOwnedBy = useCallback(
    (origin: string, id?: string) =>
      !!command && command.origin === origin && (id === undefined || command.id === id),
    [command]
  );

  // ── Cancel ──────────────────────────────────────────────────────────────
  const cancelTopic = useMemo(() => {
    if (!ros) return null;
    return new ROSLIB.Topic({
      ros,
      name: getRosTopic('cancelGoal'),
      messageType: getRosMsgType(TopicMsgType.cancelGoal),
    });
  }, [ros]);

  /**
   * Has the robot drop what it runs, through its Nav2 cancel service only:
   * cancelling FollowWaypoints straight through its action can lock the
   * waypoint follower. The actions are cancelled directly only on a robot
   * without that service, and for FollowPath, which the service doesn't
   * cover, on a path of its own. `kind` is the command being dropped.
   * Resolves once the robot answered, with whether every cancel went through.
   */
  const cancelOnRobot = useCallback((kind: CommandKind | undefined): Promise<boolean> => {
    if (!ros) return Promise.resolve(false);

    const running = actionsRef.current;
    // Navigation drives FollowPath underneath and stops it itself
    const cancelPath =
      !running.navigate_to_pose &&
      !running.follow_waypoints &&
      (running.follow_path || kind === 'path');

    const nav2Cancel = callService(ros, '/cancel_nav2_goal', 'std_srvs/Trigger').then(
      (result) => {
        console.log('[ActiveCommand] Nav2 cancel service response:', result);
        return true;
      },
      (error) => {
        if (!isMissingService(error)) {
          console.error('[ActiveCommand] Nav2 cancel service error:', error);
          return false;
        }
        console.warn('[ActiveCommand] No Nav2 cancel service on this robot, cancelling the actions directly');
        return Promise.all([
          cancelAllActionGoals(ros, 'navigate_to_pose'),
          cancelAllActionGoals(ros, 'follow_waypoints'),
        ]).then((results) => results.every(Boolean));
      }
    );
    const pathCancel = cancelPath ? cancelAllActionGoals(ros, 'follow_path') : Promise.resolve(true);

    return Promise.all([nav2Cancel, pathCancel]).then((results) => results.every(Boolean));
  }, [ros]);

  const cancel = useCallback((): boolean => {
    if (!hasControlPermission()) {
      console.warn('[ActiveCommand] Control permission denied. Cannot cancel navigation.');
      return false;
    }
    if (!ros) {
      console.warn('[ActiveCommand] Cannot cancel: no ROS connection');
      return false;
    }

    try {
      void cancelOnRobot(storedRef.current?.kind);
      cancelTopic?.publish({ data: true });
    } catch (error) {
      console.error('[ActiveCommand] Failed to cancel navigation:', error);
      return false;
    }

    auditLogger.logNavigationCancelled(
      connection.connectedRobot?.id,
      connection.connectedRobot?.name,
      'User cancelled'
    );

    const origin = storedRef.current?.origin;
    if (origin) cancelledOriginsRef.current.add(origin);
    // Also drops a command still waiting to be sent
    endCommand();
    return true;
  }, [hasControlPermission, ros, cancelOnRobot, cancelTopic, connection.connectedRobot, endCommand]);

  const startCommand = useCallback((
    kind: CommandKind,
    meta: CommandMeta | undefined,
    send: () => boolean
  ): number | null => {
    const previousKind = storedRef.current?.kind;
    const busy = storedRef.current !== null || robotActiveRef.current;
    const token = registerCommand(kind, meta);

    if (!ros || !busy) {
      if (send()) return token;
      clearCommand(token);
      return null;
    }

    // Something runs: the new goal waits for the robot to answer the cancel
    setPendingToken(token);
    let timer: ReturnType<typeof setTimeout> | undefined;
    const timeout = new Promise<boolean>((resolve) => {
      timer = setTimeout(() => resolve(false), CLEAR_TIMEOUT_MS);
    });

    void Promise.race([cancelOnRobot(previousKind), timeout]).then((cleared) => {
      clearTimeout(timer);
      setPendingToken((prev) => (prev === token ? null : prev));
      // Cancelled or replaced while waiting
      if (storedRef.current?.token !== token) return;

      if (!cleared) {
        console.warn('[ActiveCommand] The robot did not confirm cancelling the previous command; the new one is not sent');
        notify({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('robotControls', 'commandNotSent'),
            message: t('robotControls', 'previousCommandNotCancelled'),
          },
        });
        // Not winding down: the robot may still run the previous command,
        // and the command bar should keep offering its cancel
        setCommand(null);
        return;
      }

      if (!send()) endCommand();
    });

    return token;
  }, [ros, registerCommand, clearCommand, cancelOnRobot, notify, t, setCommand, endCommand]);

  const wasCancelled = useCallback(
    (origin: string) => cancelledOriginsRef.current.has(origin),
    []
  );

  const value = useMemo<ActiveCommandContextType>(() => ({
    ros,
    command,
    isActive: command !== null,
    isOriginVisible,
    isOwnedBy,
    registerCommand,
    startCommand,
    clearCommand,
    isCurrentCommand,
    cancel,
    wasCancelled,
    registerScreen,
  }), [ros, command, isOriginVisible, isOwnedBy, registerCommand, startCommand, clearCommand, isCurrentCommand, cancel, wasCancelled, registerScreen]);

  return (
    <ActiveCommandContext.Provider value={value}>
      {children}
    </ActiveCommandContext.Provider>
  );
}

export function useActiveCommand() {
  return useContext(ActiveCommandContext) ?? defaultValue;
}

/**
 * The active command, for navigation hooks: null unless the hook talks to the
 * same robot as the app-wide connection. Inside a multi-robot bridge the hooks
 * keep their own state and must never cancel the main robot.
 */
export function useRobotActiveCommand(): ActiveCommandContextType | null {
  const context = useContext(ActiveCommandContext);
  const { connection } = useRobotConnection();
  if (!context?.ros || context.ros !== connection.ros) return null;
  return context;
}

/** Marks a screen that sends commands as open while it is mounted */
export function useCommandScreen(origin: string, enabled = true) {
  const { registerScreen } = useActiveCommand();
  useEffect(() => (enabled ? registerScreen(origin) : undefined), [registerScreen, origin, enabled]);
}
