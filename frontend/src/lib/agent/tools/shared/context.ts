import type React from 'react';
import type * as ROSLIB from 'roslib';
import type { TopicManager } from '@/utils/ros/TopicManager';
import { RobotActionType } from '@/types/RobotActionTypes';
import { Place } from '@/services/places';
import type { NavigationResult, NavigateOptions } from '@/hooks/ros/useFollowWaypoints';
import type { JetsonDiagnosticsData } from '@/types/JetsonDiagnostics';
import type { BatteryState } from '@/interfaces/ros/BatteryState';
import type { WaypointRouteWithWaypoints } from '@/services/waypoints';
import type { ScratchpadStore } from '../../scratchpad';
import type { Go2PostureName } from '../../go2-modes';
import type { SpatialMemoryService } from '@/services/spatial-memory';

export type ScriptEvent =
  | { type: 'start'; code: string; description: string }
  | { type: 'log'; line: string }
  | { type: 'end' };

export interface Go2StateSnapshot {
  mode: number;
  posture: Go2PostureName;
  bodyHeight: number;
  speed: number;
  movementReady: boolean;
}

export interface AgentToolContext {
  robotActions: Record<string, RobotActionType>;
  /** Action names disabled by the active robot profile (safety) — tools must refuse them. */
  hiddenActions?: string[];
  dispatchAction: (options: any) => void;
  navigateToPoint: (
    x: number,
    y: number,
    theta?: number,
    opts?: NavigateOptions
  ) => Promise<NavigationResult>;
  navigateWaypoints: (
    waypoints: Array<{ x: number; y: number; theta: number }>
  ) => Promise<NavigationResult>;
  cancelNavigation: () => void;
  getCurrentPose: () => { x: number; y: number; theta: number } | null;
  getDiagnostics: () => JetsonDiagnosticsData | null;
  getBatteryState: () => BatteryState | null;
  getWaypointRoutes: () => Promise<WaypointRouteWithWaypoints[]>;
  callCaption: () => Promise<any>;
  callQuery: (question: string, reasoning: boolean) => Promise<any>;
  callDetect: (description: string) => Promise<any>;
  places: Place[];
  isOnline: boolean;
  abortRef: React.MutableRefObject<AbortController | null>;
  askUser?: (opts: { question: string; suggestions?: string[] }) => Promise<string>;
  onScriptEvent?: (event: ScriptEvent) => void;
  /**
   * Live progress line for the currently running tool-call chip (e.g.
   * run_subtask's "attempt 1/2 — running go to place" / "verifying: …").
   * Each call overwrites the previous line; cleared when the tool ends.
   */
  onToolProgress?: (text: string) => void;
  scratchpad?: ScratchpadStore;
  planMission?: (goal: string, constraints?: string[]) => Promise<string>;

  // --- Live robot state for the [state] block ---
  /** Go2-only: live sport mode state. Returns null on non-Go2 or before first message. */
  getGo2State: () => Go2StateSnapshot | null;
  /** Returns null if unknown. */
  isEmergencyStopped: () => boolean | null;
  /** Returns null if unknown. */
  isAntiCollisionOn: () => boolean | null;
  /** Returns null if unknown. */
  isLightOn: () => boolean | null;

  /**
   * Optimistic-state hook called by tool handlers after a successful state-change
   * action so the next [state] block reflects the new value even before the robot
   * republishes its state topic. Unknown fields remain unchanged.
   */
  markState?: (patch: {
    estop?: boolean;
    antiCollision?: boolean;
    light?: boolean;
  }) => void;

  /**
   * Latest front-camera frame as base64 (JPEG/PNG). Returns null if no frame
   * has arrived yet (robot offline, no camera, or topic mismatch). Used by the
   * Gemini ER 1.6 vision tools and the vision-grounded control tools.
   */
  getFrontCameraFrame: () =>
    | { base64: string; mimeType: string; width: number; height: number }
    | null;

  /**
   * Google AI Studio API key for the new Gemini ER tools and the web-search
   * proxy. Falls back to an empty string when no key is configured.
   */
  geminiApiKey: string;

  /** Currently selected agent model id (e.g. 'gemini-robotics-er-2-preview'). */
  activeModel: string;

  /** Spatial memory service instance for recall/save/list/forget tools. */
  spatialMemoryService?: SpatialMemoryService;
  /** Current robot ID for tagging spatial memories. */
  robotId?: string;

  // --- Low-level ROS handles for perception utilities (null when offline) ---
  /** Topic manager for on-demand subscriptions (RGBD snapshots, TF, sensors). */
  topicManager?: TopicManager | null;
  /** Raw roslib connection for one-shot service calls (is_path_valid, rosapi). */
  ros?: ROSLIB.Ros | null;

  /**
   * Latest back-camera frame, same shape as getFrontCameraFrame. Returns null
   * when the robot has no rear camera or no frame has arrived.
   */
  getBackCameraFrame?: () =>
    | { base64: string; mimeType: string; width: number; height: number }
    | null;

  /** Resolved perception topic/service names from the active robot profile. */
  perceptionTopics?: {
    rgbdFront?: string;
    rgbdBack?: string;
    backCamera?: string;
    gasSensor?: string;
    envSensor?: string;
    motorTemp?: string;
    isPathValidService?: string;
  };

  /**
   * Mission progress sink for the chat UI (native ER loop). Called by the
   * set_mission_plan / update_subtask tools; no-op on other providers.
   */
  onMissionEvent?: (event: import('../../er/types').ErMissionEvent) => void;

  /** Standing-watch manager for long-horizon missions (arm_watch/disarm_watch). */
  watchers?: import('../../er/watchers').WatcherManager;

  /**
   * True when a user message or watch event is waiting for the agent. Long
   * local loops (patrol_coverage, explore, wait) MUST poll this between
   * waypoints and yield early so the agent can react promptly.
   */
  hasPendingAgentEvents?: () => boolean;
}
