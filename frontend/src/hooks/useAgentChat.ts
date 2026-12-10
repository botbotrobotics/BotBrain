'use client';
import { useState, useCallback, useRef, useMemo } from 'react';
import { ChatAnthropic } from '@langchain/anthropic';
import { ChatOpenAI } from '@langchain/openai';
import { HumanMessage, AIMessage, SystemMessage, ToolMessage, BaseMessage, } from '@langchain/core/messages';
import type { Runnable } from '@langchain/core/runnables';
import { getConfig } from '@/utils/config';
import useRobotCamera from '@/hooks/ros/useRobotCamera';
import type { Image as RosImage } from '@/interfaces/ros/Image';
import { createAgentTools, AgentToolContext, ScriptEvent, READ_ONLY_TOOL_NAMES, ALL_TOOL_DEFS, } from '@/lib/agent/tools';
import { runErAgentTurn } from '@/lib/agent/er/loop';
import { anthropicThinking, normalizeGeminiErModel } from '@/lib/agent/models';
import { WatcherManager } from '@/lib/agent/er/watchers';
import { callER } from '@/lib/agent/tools/vision/gemini-er-call';
import { imageToFrame } from '@/lib/agent/tools/vision/frame-encode';
import { downscaleFrame } from '@/lib/agent/er/frame';
import { createErChainState, type ErUiEvent, type ErMissionEvent, type ErChainState, } from '@/lib/agent/er/types';
import { createScratchpadStore, ScratchpadStore } from '@/lib/agent/scratchpad';
import { buildStaticPrompt, buildStateBlock } from '@/lib/agent/system-prompt';
import useRobotActions from '@/hooks/ros/useRobotActions';
import useRobotActionDispatcher from '@/hooks/ros/useRobotActionDispatcher';
import useNav2Goal from '@/hooks/ros/useNav2Goal';
import type { NavigationResult, NavigateOptions } from '@/hooks/ros/useFollowWaypoints';
import { auditLogger } from '@/utils/audit-logger';
import { LOCAL_USER_ID } from '@/utils/local-user';
import useMapPose from '@/hooks/ros/useMapPose';
import useMoondreamServices from '@/hooks/ros/useMoondreamServices';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useRobotProfile } from '@/contexts/RobotProfileContext';
import { placesService, Place } from '@/services/places';
import { waypointsService } from '@/services/waypoints';
import { useRosJetsonDiagnostics } from '@/hooks/ros/useRosJetsonDiagnostics';
import useRobotBatteryState from '@/hooks/ros/useRobotBatteryState';
import useUnitreeGo2Position from '@/hooks/ros/useUnitreeGo2Position';
import { useRobotCustomModeContext } from '@/contexts/RobotCustomModesContext';
import useRobotStatus from '@/hooks/ros/useRobotStatus';
import { go2ModeToPosture, isGo2MovementReady } from '@/lib/agent/go2-modes';
import { parseToolResult, formatLastError } from '@/lib/agent/tools/shared/result';
import { summarizeToolCall } from '@/lib/agent/tools/shared/summary';
import { createSupabaseClient } from '@/utils/supabase-client';
import { useEffect } from 'react';
import useVisionMemory from '@/hooks/useVisionMemory';
import { spatialMemoryService } from '@/services/spatial-memory';
export interface AgentMessage {
    id: string;
    role: 'user' | 'assistant' | 'tool';
    content: string;
    toolCall?: {
        name: string;
        status: 'running' | 'done' | 'error';
        /** Human-readable args summary shown next to the name (e.g. `"kitchen"`). */
        detail?: string;
        /** Live progress line while running (e.g. run_subtask attempt/verify). */
        progress?: string;
        scriptCode?: string;
        scriptDescription?: string;
        scriptLogs?: string[];
    };
    timestamp: Date;
    injected?: boolean;
    /** Mission progress card data (native Gemini ER loop only). */
    mission?: {
        subtasks: Array<{
            label: string;
            status: 'pending' | 'running' | 'passed' | 'failed' | 'skipped';
            note?: string;
        }>;
        frameThumb?: string;
        points?: Array<{
            xNorm: number;
            yNorm: number;
            label: string;
        }>;
    };
}
export interface PendingQuestion {
    question: string;
    suggestions?: string[];
}
const MAX_ITERATIONS = 60;
const MAX_TOKENS = 8192;
const THINKING_BUDGET = 2000;
const ANTHROPIC_BETA_HEADER = 'prompt-caching-2024-07-31';
export default function useAgentChat() {
    const [messages, setMessages] = useState<AgentMessage[]>([]);
    const [isLoading, setIsLoading] = useState(false);
    const [error, setError] = useState<string | null>(null);
    const [currentToolCall, setCurrentToolCall] = useState<string | null>(null);
    // ROS hooks
    const robotActions = useRobotActions();
    const dispatchAction = useRobotActionDispatcher();
    const { publishGoal, cancelNavigation: cancelWaypointNav } = useNav2Goal();
    const { callCaption, callQuery, callDetect } = useMoondreamServices();
    const mapPose = useMapPose();
    const { diagnosticsData } = useRosJetsonDiagnostics();
    const batteryState = useRobotBatteryState();
    const { connection, topicManager } = useRobotConnection();
    const { currentProfile } = useRobotProfile();
    // Live robot state used to build richer [state] blocks.
    const isGo2Robot = /go2/i.test(currentProfile?.id || '');
    const { sportState: go2SportState } = useUnitreeGo2Position({ enabled: isGo2Robot });
    const { light: lightState, antiCollision: antiCollisionState } = useRobotCustomModeContext();
    const { robotStatus } = useRobotStatus();
    // Optimistic state patch — updated synchronously by tool handlers after a
    // successful mutation so the next [state] block reflects the new value even
    // before the robot republishes the corresponding topic. Keyed by field name.
    const optimisticStateRef = useRef<{
        estop?: boolean;
        antiCollision?: boolean;
        light?: boolean;
    }>({});
    // Places
    const [places, setPlaces] = useState<Place[]>([]);
    const placesLoaded = useRef(false);
    useEffect(() => {
        if (placesLoaded.current)
            return;
        placesLoaded.current = true;
        placesService.getPlaces().then(setPlaces).catch(console.error);
    }, []);
    // User-defined agent instructions (loaded once from Supabase)
    const userInstructionsRef = useRef<string | null>(null);
    const userInstructionsLoaded = useRef(false);
    useEffect(() => {
        if (userInstructionsLoaded.current)
            return;
        userInstructionsLoaded.current = true;
        const supabase = createSupabaseClient();
        supabase
            .from('user_profiles')
            .select('agent_instructions')
            .eq('user_id', LOCAL_USER_ID)
            .single()
            .then(({ data }) => {
            userInstructionsRef.current = (data as any)?.agent_instructions ?? null;
        });
    }, []);
    // Cached reference data for the [state] block — loaded once and refreshed
    // at the start of each user turn. Kept in refs so stream callbacks stay stable.
    const cachedRouteNamesRef = useRef<string[]>([]);
    // Conversation history for LangChain
    const chatHistoryRef = useRef<BaseMessage[]>([]);
    // Interaction-chain state for the native ER loop. History lives server-side
    // (Interactions API); this only tracks the chain id, unanswered calls after
    // an abort, and a lightweight transcript for chain restarts.
    const erChainRef = useRef<ErChainState>(createErChainState());
    // Message id of the current mission progress card, so mission events upsert
    // a single card instead of appending new ones.
    const missionMsgIdRef = useRef<string | null>(null);
    // Indirection so toolContext (declared before the handler) can dispatch
    // mission events from the set_mission_plan / update_subtask tools.
    const handleMissionEventRef = useRef<(e: ErMissionEvent) => void>(() => { });
    // ── Standing watches (arm_watch/disarm_watch) ──────────────────────────
    // Late-bound refs so the manager (created once) always sees fresh state.
    const toolContextRef = useRef<AgentToolContext | null>(null);
    const sendMessageRef = useRef<((text: string) => void) | null>(null);
    const connectionRosRef = useRef<any>(null);
    connectionRosRef.current = connection.ros ?? null;
    const watcherManagerRef = useRef<WatcherManager | null>(null);
    if (!watcherManagerRef.current) {
        watcherManagerRef.current = new WatcherManager({
            getRos: () => connectionRosRef.current,
            checkVisionCondition: async (condition: string) => {
                const ctx = toolContextRef.current;
                if (!ctx?.geminiApiKey)
                    return null;
                const frame = ctx.getFrontCameraFrame();
                if (!frame)
                    return null;
                const prompt = `You are a vigilant watch for a robot. Condition to check on this live camera frame: "${condition}".
Answer in two lines:
1. One short sentence of evidence describing what you see relevant to the condition.
2. Exactly "FINAL ANSWER: yes" if the condition is CLEARLY true right now, else "FINAL ANSWER: no". When in doubt, answer no.`;
                const { text } = await callER(ctx, prompt, frame, {
                    thinkingLevel: 'minimal',
                });
                const match = text.match(/FINAL ANSWER:\s*(yes|no)/i);
                if (!match)
                    return null;
                return {
                    yes: match[1].toLowerCase() === 'yes',
                    evidence: text.replace(/FINAL ANSWER:\s*(yes|no)/i, '').trim(),
                };
            },
            onEvent: (text: string) => {
                // Show the event in chat either way.
                setMessages((prev) => [
                    ...prev,
                    {
                        id: `${Date.now()}-watch-${Math.random().toString(36).slice(2, 8)}`,
                        role: 'assistant',
                        content: `⚡ ${text}`,
                        timestamp: new Date(),
                    },
                ]);
                if (isLoadingRef.current) {
                    // Mid-mission: same channel as injected user messages — drained
                    // between iterations, defers queued writes, ends wait/patrol early.
                    injectedQueueRef.current.push(text);
                    setInjectedPendingCount(injectedQueueRef.current.length);
                }
                else {
                    // Idle: wake the agent with a fresh turn.
                    sendMessageRef.current?.(text);
                }
            },
        });
    }
    // Mission scratchpad — persistent across turns in the conversation
    const scratchpadRef = useRef<ScratchpadStore>(createScratchpadStore());
    // Last structured error hint to surface in the next [state] block
    const lastErrorRef = useRef<string | null>(null);
    // Abort controller for stopping
    const abortRef = useRef<AbortController | null>(null);
    const isLoadingRef = useRef(false);
    const injectedQueueRef = useRef<string[]>([]);
    const [injectedPendingCount, setInjectedPendingCount] = useState(0);
    // Pending clarifying question (from ask_user tool)
    const [pendingQuestion, setPendingQuestion] = useState<PendingQuestion | null>(null);
    const pendingQuestionResolverRef = useRef<((answer: string) => void) | null>(null);
    // Tracks the assistant message id whose tool call is currently executing, so
    // script events (logs, code) can be attached to the right message.
    const currentToolMsgIdRef = useRef<string | null>(null);
    const askUser = useCallback(({ question, suggestions }: {
        question: string;
        suggestions?: string[];
    }) => new Promise<string>((resolve, reject) => {
        pendingQuestionResolverRef.current = (answer: string) => {
            pendingQuestionResolverRef.current = null;
            setPendingQuestion(null);
            resolve(answer);
        };
        setPendingQuestion({ question, suggestions });
        const signal = abortRef.current?.signal;
        if (signal) {
            const onAbort = () => {
                pendingQuestionResolverRef.current = null;
                setPendingQuestion(null);
                reject(new Error('Cancelled'));
            };
            signal.addEventListener('abort', onAbort, { once: true });
        }
    }), []);
    const answerPendingQuestion = useCallback((answer: string) => {
        pendingQuestionResolverRef.current?.(answer);
    }, []);
    const onScriptEvent = useCallback((event: ScriptEvent) => {
        const id = currentToolMsgIdRef.current;
        if (!id)
            return;
        setMessages((prev) => prev.map((m) => {
            if (m.id !== id || !m.toolCall)
                return m;
            if (event.type === 'start') {
                return {
                    ...m,
                    toolCall: {
                        ...m.toolCall,
                        scriptCode: event.code,
                        scriptDescription: event.description,
                        scriptLogs: [],
                    },
                };
            }
            if (event.type === 'log') {
                return {
                    ...m,
                    toolCall: {
                        ...m.toolCall,
                        scriptLogs: [...(m.toolCall.scriptLogs || []), event.line],
                    },
                };
            }
            return m;
        }));
    }, []);
    // Live progress line for the currently running tool-call chip (run_subtask
    // attempt/verify phases etc.). Keyed by currentToolMsgIdRef like
    // onScriptEvent — safe because only serially-executed write tools emit it.
    const onToolProgress = useCallback((text: string) => {
        const id = currentToolMsgIdRef.current;
        if (!id)
            return;
        setMessages((prev) => prev.map((m) => m.id === id && m.toolCall
            ? { ...m, toolCall: { ...m.toolCall, progress: text } }
            : m));
    }, []);
    // Check if configured
    const provider = getConfig('agentProvider');
    const apiKey = provider === 'openai'
        ? getConfig('openaiApiKey')
        : provider === 'gemini'
            ? getConfig('geminiApiKey')
            : getConfig('anthropicApiKey');
    const model = getConfig('agentModel');
    // Defer `isConfigured` behind a mounted flag: `getConfig` reads localStorage,
    // so SSR sees the empty default while the client's first render sees the
    // stored key — which otherwise causes a hydration mismatch in consumers.
    const [mounted, setMounted] = useState(false);
    useEffect(() => {
        setMounted(true);
    }, []);
    const isConfigured = mounted && !!apiKey;
    // The gemini provider only offers Robotics-ER models (see GEMINI_MODELS), so
    // ALL gemini traffic goes through the native ER loop — the LangChain path
    // below never runs for gemini.
    const usingGeminiEr = provider === 'gemini';
    // Camera feeds — used by Gemini ER 1.6 to ground spatial reasoning on the
    // live image and by the vision-grounded control tools. The back camera is
    // optional (profile-driven) and powers rear-view perception + search sweeps.
    const frontCameraTopic = (currentProfile as any)?.topics?.camera as string | undefined;
    const backCameraTopic = currentProfile?.topics?.backCamera;
    const frontCameraImage = useRobotCamera(false, 'camera', frontCameraTopic);
    // When the profile has no back camera, piggyback on the front topic (the
    // subscription is refcounted/deduped) — getBackCameraFrame guards on the
    // profile field so consumers never mistake it for a real rear view.
    const backCameraImage = useRobotCamera(false, 'camera', backCameraTopic ?? frontCameraTopic);
    const frontCameraImageRef = useRef<RosImage>(frontCameraImage);
    frontCameraImageRef.current = frontCameraImage;
    const backCameraImageRef = useRef<RosImage>(backCameraImage);
    backCameraImageRef.current = backCameraImage;
    const getFrontCameraFrame = useCallback(() => imageToFrame(frontCameraImageRef.current), []);
    const getBackCameraFrame = useCallback(() => (backCameraTopic ? imageToFrame(backCameraImageRef.current) : null), [backCameraTopic]);
    // Navigation hard-timeout (5 minutes). On timeout we do NOT cancel the
    // underlying goal — canceling a nav that's about to succeed is exactly the
    // failure mode we want to avoid. The action server is allowed to keep going;
    // we just stop waiting. The agent will read the next [state] block and
    // decide what to do.
    const NAV_TIMEOUT_MS = 300000;
    // Arrival threshold for the pose-based watchdog. If the robot pose stays
    // within this radius of the goal for a short dwell, we treat it as arrived
    // even if the action server's result callback never fires.
    const ARRIVAL_RADIUS_M = 0.6;
    const ARRIVAL_DWELL_MS = 2000;
    // No-progress watchdog: Nav2 rejections (goal inside an inflated obstacle)
    // never reach the frontend — the robot just doesn't move. If the distance
    // to the goal hasn't improved by PROGRESS_EPSILON_M for this long, fail
    // early instead of burning the full hard timeout.
    const NAV_STALL_MS = 90000;
    const PROGRESS_EPSILON_M = 0.15;
    // Watches the map pose and resolves successfully once the robot is within
    // the arrival radius of the target for ARRIVAL_DWELL_MS, or fails once no
    // progress has been made for stallMs. Used as a backstop against stuck
    // action-server result callbacks and silent goal rejections.
    const mapPoseForArrivalRef = useRef(mapPose);
    mapPoseForArrivalRef.current = mapPose;
    const awaitPoseArrival = useCallback((x: number, y: number, signal: AbortSignal, arrivalRadiusM: number, stallMs: number): Promise<NavigationResult> => new Promise<NavigationResult>((resolve) => {
        let withinSince: number | null = null;
        let bestDist = Infinity;
        let lastProgressAt = Date.now();
        let lastPos: {
            x: number;
            y: number;
        } | null = null;
        const check = () => {
            if (signal.aborted) {
                clearInterval(interval);
                return; // the nav promise handles aborts
            }
            const p = mapPoseForArrivalRef.current;
            if (p) {
                const dx = p.x - x;
                const dy = p.y - y;
                const dist = Math.hypot(dx, dy);
                if (dist < bestDist - PROGRESS_EPSILON_M) {
                    bestDist = dist;
                    lastProgressAt = Date.now();
                }
                else if (bestDist === Infinity) {
                    bestDist = dist;
                }
                // A physically moving robot is never "stalled" — Nav2 detours can
                // hold or grow the straight-line distance for minutes while
                // driving a perfectly valid path around obstacles.
                if (!lastPos ||
                    Math.hypot(p.x - lastPos.x, p.y - lastPos.y) >= PROGRESS_EPSILON_M) {
                    lastPos = { x: p.x, y: p.y };
                    lastProgressAt = Date.now();
                }
                if (dist <= arrivalRadiusM) {
                    if (withinSince === null)
                        withinSince = Date.now();
                    else if (Date.now() - withinSince >= ARRIVAL_DWELL_MS) {
                        clearInterval(interval);
                        resolve({
                            success: true,
                            missedWaypoints: [],
                            finalDistanceM: dist,
                        });
                    }
                }
                else {
                    withinSince = null;
                    if (stallMs > 0 && Date.now() - lastProgressAt >= stallMs) {
                        clearInterval(interval);
                        resolve({
                            success: false,
                            missedWaypoints: [0],
                            finalDistanceM: dist,
                            error: {
                                code: 0,
                                message: `Navigation made no progress for ${Math.round(stallMs / 1000)}s — the goal was likely rejected by the planner (too close to an obstacle) or the path is blocked`,
                                failedWaypointIndices: [0],
                            },
                        });
                    }
                }
            }
        };
        const interval = setInterval(check, 500);
        signal.addEventListener('abort', () => clearInterval(interval), { once: true });
    }), []);
    // Publish a single /goal_pose (same path as map view click-to-go and the
    // places panel — this is what Nav2's NavigateToPose actually listens on).
    // Completion is detected by the pose-arrival watchdog; a no-progress stall
    // fails early; the hard timeout caps the wait.
    const navigateToPoint = useCallback(async (x: number, y: number, theta: number = 0, opts?: NavigateOptions): Promise<NavigationResult> => {
        auditLogger.logNavigationGoalSet({ x, y, theta }, connection.connectedRobot?.id, connection.connectedRobot?.name);
        const published = publishGoal(x, y, theta);
        if (!published) {
            return {
                success: false,
                missedWaypoints: [0],
                error: {
                    code: 0,
                    message: 'Failed to publish goal — robot not connected or no control permission',
                    failedWaypointIndices: [0],
                },
            };
        }
        const arrivalRadiusM = Math.max(opts?.arrivalRadiusM ?? ARRIVAL_RADIUS_M, ARRIVAL_RADIUS_M);
        const timeoutMs = opts?.timeoutMs ?? NAV_TIMEOUT_MS;
        const stallMs = opts?.noProgressTimeoutMs ?? NAV_STALL_MS;
        const poseWatchController = new AbortController();
        const poseArrivalPromise = awaitPoseArrival(x, y, poseWatchController.signal, arrivalRadiusM, stallMs);
        const timeoutPromise = new Promise<NavigationResult>((resolve) => setTimeout(() => {
            poseWatchController.abort();
            const p = mapPoseForArrivalRef.current;
            resolve({
                success: false,
                missedWaypoints: [0],
                finalDistanceM: p ? Math.hypot(p.x - x, p.y - y) : undefined,
                error: {
                    code: 0,
                    message: `Navigation timed out after ${timeoutMs / 1000}s without reaching the goal`,
                    failedWaypointIndices: [0],
                },
            });
        }, timeoutMs));
        const result = await Promise.race([poseArrivalPromise, timeoutPromise]);
        poseWatchController.abort();
        // A stall means the robot has been stationary for the whole window —
        // cancel the goal so it doesn't wander off after we report failure.
        // (Hard timeouts deliberately do NOT cancel; see the comment above.)
        if (!result.success && result.error?.message.includes('no progress')) {
            cancelWaypointNav();
        }
        return result;
    }, [publishGoal, connection.connectedRobot, awaitPoseArrival, cancelWaypointNav]);
    // Provide current pose as a stable getter (reads latest ref value at call time)
    const mapPoseRef = useRef(mapPose);
    mapPoseRef.current = mapPose;
    const getCurrentPose = useCallback(() => {
        const p = mapPoseRef.current;
        if (!p)
            return null;
        return { x: p.x, y: p.y, theta: p.theta };
    }, []);
    // ─── Vision spatial memory ────────────────────────────────────────────
    const openaiApiKey = provider === 'openai' ? apiKey : getConfig('openaiApiKey');
    const geminiApiKeyResolved = provider === 'gemini' ? apiKey : getConfig('geminiApiKey');
    const visionMemory = useVisionMemory({
        getFrontCameraFrame,
        getCurrentPose,
        geminiApiKey: geminiApiKeyResolved,
        openaiApiKey: openaiApiKey || '',
        robotId: connection.connectedRobot?.id || 'unknown',
    });
    // Provide diagnostics as a stable getter
    const diagnosticsRef = useRef(diagnosticsData);
    diagnosticsRef.current = diagnosticsData;
    const getDiagnostics = useCallback(() => diagnosticsRef.current, []);
    const batteryStateRef = useRef(batteryState);
    batteryStateRef.current = batteryState;
    const getBatteryState = useCallback(() => batteryStateRef.current, []);
    // Live-state refs — mirrors of hook state so the getters can be stable.
    const go2SportStateRef = useRef(go2SportState);
    go2SportStateRef.current = go2SportState;
    const lightStateRef = useRef(lightState);
    lightStateRef.current = lightState;
    const antiCollisionStateRef = useRef(antiCollisionState);
    antiCollisionStateRef.current = antiCollisionState;
    const robotStatusRef = useRef(robotStatus);
    robotStatusRef.current = robotStatus;
    const getGo2State = useCallback(() => {
        const s = go2SportStateRef.current;
        if (!s)
            return null;
        return {
            mode: s.mode,
            posture: go2ModeToPosture(s.mode),
            bodyHeight: s.bodyHeight,
            speed: s.speed,
            movementReady: isGo2MovementReady(s.mode),
        };
    }, []);
    const isEmergencyStopped = useCallback((): boolean | null => {
        if (optimisticStateRef.current.estop !== undefined) {
            return optimisticStateRef.current.estop;
        }
        const status = robotStatusRef.current;
        if (!status)
            return null;
        return status === 'emergency';
    }, []);
    const isAntiCollisionOn = useCallback((): boolean | null => {
        if (optimisticStateRef.current.antiCollision !== undefined) {
            return optimisticStateRef.current.antiCollision;
        }
        return antiCollisionStateRef.current;
    }, []);
    const isLightOn = useCallback((): boolean | null => {
        if (optimisticStateRef.current.light !== undefined) {
            return optimisticStateRef.current.light;
        }
        return lightStateRef.current;
    }, []);
    const markState = useCallback((patch: {
        estop?: boolean;
        antiCollision?: boolean;
        light?: boolean;
    }) => {
        optimisticStateRef.current = { ...optimisticStateRef.current, ...patch };
    }, []);
    // Route navigation — sequential single-goal publishes on /goal_pose,
    // awaiting pose-arrival per waypoint before publishing the next.
    const ROUTE_TIMEOUT_MS = 300000;
    const navigateWaypoints = useCallback(async (waypoints: Array<{
        x: number;
        y: number;
        theta: number;
    }>): Promise<NavigationResult> => {
        if (waypoints.length === 0) {
            return {
                success: false,
                missedWaypoints: [],
                error: { code: 0, message: 'No waypoints provided', failedWaypointIndices: [] },
            };
        }
        const routeDeadline = Date.now() + ROUTE_TIMEOUT_MS;
        const missed: number[] = [];
        for (let i = 0; i < waypoints.length; i++) {
            const wp = waypoints[i];
            const remaining = routeDeadline - Date.now();
            if (remaining <= 0) {
                return {
                    success: false,
                    missedWaypoints: missed.concat(waypoints.slice(i).map((_, k) => i + k)),
                    error: {
                        code: 0,
                        message: 'Route navigation timed out after 5 minutes',
                        failedWaypointIndices: [i],
                    },
                };
            }
            const ok = publishGoal(wp.x, wp.y, wp.theta);
            if (!ok) {
                return {
                    success: false,
                    missedWaypoints: missed.concat([i]),
                    error: {
                        code: 0,
                        message: `Failed to publish waypoint ${i + 1}/${waypoints.length}`,
                        failedWaypointIndices: [i],
                    },
                };
            }
            const controller = new AbortController();
            const arrival = awaitPoseArrival(wp.x, wp.y, controller.signal, ARRIVAL_RADIUS_M, NAV_STALL_MS);
            const timeout = new Promise<NavigationResult>((resolve) => setTimeout(() => {
                controller.abort();
                resolve({
                    success: false,
                    missedWaypoints: [i],
                    error: {
                        code: 0,
                        message: `Timed out reaching waypoint ${i + 1}/${waypoints.length}`,
                        failedWaypointIndices: [i],
                    },
                });
            }, remaining));
            const result = await Promise.race([arrival, timeout]);
            if (!result.success) {
                cancelWaypointNav();
                return {
                    ...result,
                    missedWaypoints: missed.concat(result.missedWaypoints),
                };
            }
        }
        return { success: true, missedWaypoints: [] };
    }, [publishGoal, cancelWaypointNav, awaitPoseArrival]);
    // Planner — calls a fresh ChatAnthropic with thinking budget and tool_choice:none
    const planMission = useCallback(async (goal: string, constraints?: string[]): Promise<string> => {
        if (provider !== 'anthropic' || !apiKey) {
            throw new Error('Planner only available on the Anthropic provider.');
        }
        const plannerModel = model || 'claude-sonnet-5';
        const llm = new ChatAnthropic({
            model: plannerModel,
            maxTokens: 4096,
            apiKey,
            clientOptions: {
                baseURL: `${window.location.origin}/api/agent/proxy`,
                dangerouslyAllowBrowser: true,
                defaultHeaders: { 'anthropic-beta': ANTHROPIC_BETA_HEADER },
            },
            thinking: anthropicThinking(plannerModel, 2000),
        });
        const constraintLines = constraints?.length
            ? `\nConstraints:\n${constraints.map((c) => `- ${c}`).join('\n')}`
            : '';
        const prompt = `You are planning a robot mission. Break the goal into a short numbered list (max 10 steps) of concrete tool-call-level actions. Each step should be one sentence. No explanation, no prose, just the numbered list.

Goal: ${goal}${constraintLines}`;
        const res = await llm.invoke([new HumanMessage(prompt)]);
        const text = typeof res.content === 'string'
            ? res.content
            : (res.content as any[])
                .filter((c: any) => c.type === 'text')
                .map((c: any) => c.text)
                .join('\n');
        return text.trim();
    }, [apiKey, model, provider]);
    // Create tool context
    const toolContext: AgentToolContext = useMemo(() => ({
        robotActions,
        hiddenActions: currentProfile?.hiddenActions,
        dispatchAction,
        navigateToPoint,
        navigateWaypoints,
        cancelNavigation: cancelWaypointNav,
        getCurrentPose,
        getDiagnostics,
        getBatteryState,
        getWaypointRoutes: () => waypointsService.getWaypointRoutes(),
        callCaption,
        callQuery,
        callDetect,
        places,
        isOnline: connection.online,
        abortRef: abortRef,
        askUser,
        onScriptEvent,
        onToolProgress,
        scratchpad: scratchpadRef.current,
        planMission,
        getGo2State,
        isEmergencyStopped,
        isAntiCollisionOn,
        isLightOn,
        markState,
        getFrontCameraFrame,
        getBackCameraFrame,
        geminiApiKey: provider === 'gemini' ? apiKey : getConfig('geminiApiKey'),
        activeModel: model,
        spatialMemoryService,
        robotId: connection.connectedRobot?.id || 'unknown',
        topicManager,
        ros: connection.ros ?? null,
        perceptionTopics: {
            rgbdFront: currentProfile?.topics?.rgbdFront,
            rgbdBack: currentProfile?.topics?.rgbdBack,
            backCamera: currentProfile?.topics?.backCamera,
            gasSensor: currentProfile?.topics?.gasSensor,
            envSensor: currentProfile?.topics?.envSensor,
            motorTemp: currentProfile?.topics?.motorTemp,
            isPathValidService: currentProfile?.services?.isPathValid,
        },
        onMissionEvent: (e) => handleMissionEventRef.current(e),
        watchers: watcherManagerRef.current ?? undefined,
        hasPendingAgentEvents: () => injectedQueueRef.current.length > 0,
    }), [
        robotActions,
        dispatchAction,
        navigateToPoint,
        navigateWaypoints,
        cancelWaypointNav,
        getCurrentPose,
        getDiagnostics,
        getBatteryState,
        callCaption,
        callQuery,
        callDetect,
        places,
        connection.online,
        askUser,
        onScriptEvent,
        onToolProgress,
        planMission,
        getGo2State,
        isEmergencyStopped,
        isAntiCollisionOn,
        isLightOn,
        markState,
        getFrontCameraFrame,
        getBackCameraFrame,
        apiKey,
        provider,
        model,
        connection.connectedRobot?.id,
        topicManager,
        connection.ros,
        currentProfile,
    ]);
    toolContextRef.current = toolContext;
    // Create tools
    const tools = useMemo(() => createAgentTools(toolContext), [toolContext]);
    // ── Native ER loop UI plumbing ──────────────────────────────────────────
    // Mission events upsert a single progress-card message per turn.
    const handleMissionEvent = useCallback((event: ErMissionEvent) => {
        setMessages((prev) => {
            const id = missionMsgIdRef.current;
            const idx = id ? prev.findIndex((m) => m.id === id) : -1;
            if (event.type === 'plan') {
                const newMsg: AgentMessage = {
                    id: `${Date.now()}-mission-${Math.random().toString(36).slice(2, 6)}`,
                    role: 'assistant',
                    content: '',
                    timestamp: new Date(),
                    mission: {
                        subtasks: event.subtasks.map((label) => ({
                            label,
                            status: 'pending' as const,
                        })),
                    },
                };
                missionMsgIdRef.current = newMsg.id;
                return [...prev, newMsg];
            }
            if (idx === -1) {
                if (event.type === 'frame') {
                    const newMsg: AgentMessage = {
                        id: `${Date.now()}-mission-${Math.random().toString(36).slice(2, 6)}`,
                        role: 'assistant',
                        content: '',
                        timestamp: new Date(),
                        mission: {
                            subtasks: [],
                            frameThumb: event.thumbDataUrl,
                            points: event.points,
                        },
                    };
                    missionMsgIdRef.current = newMsg.id;
                    return [...prev, newMsg];
                }
                return prev;
            }
            return prev.map((m, i) => {
                if (i !== idx || !m.mission)
                    return m;
                if (event.type === 'subtask_status') {
                    const subtasks = m.mission.subtasks.map((s, si) => si === event.index
                        ? { ...s, status: event.status, note: event.note ?? s.note }
                        : s);
                    return { ...m, mission: { ...m.mission, subtasks } };
                }
                if (event.type === 'frame') {
                    return {
                        ...m,
                        mission: {
                            ...m.mission,
                            frameThumb: event.thumbDataUrl,
                            points: event.points,
                        },
                    };
                }
                return m;
            });
        });
    }, []);
    handleMissionEventRef.current = handleMissionEvent;
    const handleErUiEvent = useCallback((e: ErUiEvent) => {
        switch (e.type) {
            case 'assistant_text':
                setMessages((prev) => [
                    ...prev,
                    {
                        id: e.msgId,
                        role: 'assistant',
                        content: e.text,
                        timestamp: new Date(),
                    },
                ]);
                break;
            case 'tool_start':
                currentToolMsgIdRef.current = e.msgId;
                setCurrentToolCall(e.name);
                setMessages((prev) => [
                    ...prev,
                    {
                        id: e.msgId,
                        role: 'assistant',
                        content: '',
                        timestamp: new Date(),
                        toolCall: {
                            name: e.name,
                            status: 'running' as const,
                            detail: e.detail,
                        },
                    },
                ]);
                break;
            case 'tool_end':
                if (currentToolMsgIdRef.current === e.msgId) {
                    currentToolMsgIdRef.current = null;
                }
                setCurrentToolCall(null);
                setMessages((prev) => prev.map((m) => m.id === e.msgId && m.toolCall
                    ? {
                        ...m,
                        toolCall: {
                            ...m.toolCall,
                            status: e.ok ? ('done' as const) : ('error' as const),
                            progress: undefined,
                        },
                    }
                    : m));
                break;
            case 'status':
                setCurrentToolCall(e.text);
                break;
            case 'mission':
                handleMissionEvent(e.event);
                break;
        }
    }, [handleMissionEvent]);
    // Send message
    const sendMessage = useCallback(async (text: string) => {
        if (!apiKey || !text.trim())
            return;
        // If the agent is mid-turn (and not waiting on ask_user), queue this
        // message as a live context injection instead of starting a new turn.
        // The running loop will drain the queue at its next iteration boundary.
        if (isLoadingRef.current) {
            // Hard-stop shortcut: a bare "stop"-like message must act NOW, not
            // wait for a long-running tool (e.g. a 5-minute waypoint route) to
            // finish before the loop reads the injection queue. Mirror the Stop
            // button: abort the turn, cancel navigation, halt the robot.
            const isHardStop = /^(stop|halt|abort|cancel|freeze)[\s.!]*$/i.test(text.trim());
            if (isHardStop) {
                setMessages((prev) => [
                    ...prev,
                    {
                        id: `${Date.now()}-stop-${Math.random().toString(36).slice(2, 8)}`,
                        role: 'user',
                        content: text,
                        timestamp: new Date(),
                    },
                    {
                        id: `${Date.now()}-stopack-${Math.random().toString(36).slice(2, 8)}`,
                        role: 'assistant',
                        content: '⏹ Stopped — mission aborted, navigation cancelled, robot halted.',
                        timestamp: new Date(),
                    },
                ]);
                abortRef.current?.abort();
                watcherManagerRef.current?.disarmAll();
                try {
                    cancelWaypointNav();
                }
                catch { }
                try {
                    dispatchAction({ typeKey: 'mode', request: { mode: 'stop_move' } });
                }
                catch { }
                return;
            }
            injectedQueueRef.current.push(text);
            setInjectedPendingCount(injectedQueueRef.current.length);
            setMessages((prev) => [
                ...prev,
                {
                    id: `${Date.now()}-inj-${Math.random().toString(36).slice(2, 8)}`,
                    role: 'user',
                    content: text,
                    timestamp: new Date(),
                    injected: true,
                },
            ]);
            return;
        }
        setError(null);
        setIsLoading(true);
        isLoadingRef.current = true;
        // Add user message to UI
        const userMsg: AgentMessage = {
            id: Date.now().toString(),
            role: 'user',
            content: text,
            timestamp: new Date(),
        };
        setMessages((prev) => [...prev, userMsg]);
        // Refresh reference-data caches in the background so the [state] block
        // has the latest waypoint routes. We don't block the turn on this — if
        // it hasn't loaded yet, the block just omits it.
        void (async () => {
            try {
                const routes = await waypointsService.getWaypointRoutes().catch(() => []);
                cachedRouteNamesRef.current = routes.map((r) => r.name);
            }
            catch {
                // ignore
            }
        })();
        // Build the per-turn state block (never cached)
        const robotModel = currentProfile?.id || 'unknown';
        const battery = batteryStateRef.current;
        const go2Snapshot = getGo2State();
        // Fetch spatial memory summary if context is enabled
        const spatialMemorySummary = visionMemory.isMemoryContextEnabled
            ? await visionMemory.getMemorySummaryForState().catch(() => null)
            : null;
        const stateBlock = buildStateBlock({
            robotName: connection.connectedRobot?.name || 'Robot',
            robotModel,
            places: places.map((p) => ({ name: p.name, x: p.x, y: p.y, theta: p.theta })),
            battery: battery
                ? {
                    percentage: battery.percentage,
                    charging: battery.power_supply_status === 1,
                }
                : null,
            pose: getCurrentPose(),
            lastError: lastErrorRef.current,
            scratchpad: scratchpadRef.current.read() || null,
            go2: go2Snapshot,
            estop: isEmergencyStopped(),
            antiCollision: isAntiCollisionOn(),
            light: isLightOn(),
            waypointRoutes: cachedRouteNamesRef.current,
            spatialMemory: spatialMemorySummary,
        });
        lastErrorRef.current = null;
        // ── Native Gemini ER agent loop ────────────────────────────────────
        // Purpose-built loop with native function calling, re-perception after
        // every tool batch, and server-side history (Interactions API chain).
        // Bypasses LangChain entirely; Anthropic/OpenAI continue on the path
        // below.
        if (usingGeminiEr) {
            const abortController = new AbortController();
            abortRef.current = abortController;
            missionMsgIdRef.current = null;
            // First env.buildStateBlock() call returns the rich block computed
            // above (includes the async spatial-memory summary); subsequent
            // per-iteration calls rebuild synchronously.
            let openingBlock: string | null = stateBlock;
            try {
                await runErAgentTurn(text, {
                    apiKey,
                    model: normalizeGeminiErModel(model),
                    systemInstruction: buildStaticPrompt(/go2/i.test(robotModel), true, userInstructionsRef.current, currentProfile?.hiddenActions),
                    chain: erChainRef.current,
                    toolDefs: ALL_TOOL_DEFS,
                    toolContext,
                    readOnlyToolNames: READ_ONLY_TOOL_NAMES,
                    getFrame: async () => {
                        const f = getFrontCameraFrame();
                        return f ? downscaleFrame(f) : null;
                    },
                    buildStateBlock: () => {
                        if (openingBlock) {
                            const block = openingBlock;
                            openingBlock = null;
                            return block;
                        }
                        const block = buildStateBlock({
                            ...getStateBlockContext(),
                            lastError: lastErrorRef.current,
                        });
                        lastErrorRef.current = null;
                        return block;
                    },
                    drainInjections: () => {
                        const pending = injectedQueueRef.current.splice(0);
                        if (pending.length > 0)
                            setInjectedPendingCount(0);
                        return pending;
                    },
                    hasPendingInjections: () => injectedQueueRef.current.length > 0,
                    signal: abortController.signal,
                    onEvent: handleErUiEvent,
                    setLastError: (msg) => {
                        lastErrorRef.current = msg;
                    },
                });
            }
            catch (err: any) {
                if (err?.name !== 'AbortError') {
                    const errMsg = err.status === 401
                        ? 'Invalid API key. Please check your key in Settings.'
                        : err.status === 429
                            ? 'Rate limited. Please wait a moment and try again.'
                            : `Error: ${err.message || 'Something went wrong'}`;
                    setError(errMsg);
                    setMessages((prev) => [
                        ...prev,
                        {
                            id: (Date.now() + 99).toString(),
                            role: 'assistant',
                            content: errMsg,
                            timestamp: new Date(),
                        },
                    ]);
                }
            }
            finally {
                setIsLoading(false);
                isLoadingRef.current = false;
                setCurrentToolCall(null);
                abortRef.current = null;
                if (injectedQueueRef.current.length > 0) {
                    injectedQueueRef.current = [];
                    setInjectedPendingCount(0);
                }
            }
            return;
        }
        // Prepend the state block to the user's message so it travels with the turn.
        const turnText = `${stateBlock}\n\n---\n\n${text}`;
        chatHistoryRef.current.push(new HumanMessage(turnText));
        // Create LLM (gemini never reaches here — handled by the native ER loop above)
        let llmWithTools: Runnable;
        if (provider === 'openai') {
            const llm = new ChatOpenAI({
                model: model || 'gpt-5.6-sol',
                maxTokens: MAX_TOKENS,
                apiKey,
                configuration: {
                    baseURL: `${window.location.origin}/api/agent/openai-proxy/v1`,
                    dangerouslyAllowBrowser: true,
                },
            });
            llmWithTools = llm.bindTools(tools);
        }
        else {
            const anthropicModel = model || 'claude-sonnet-5';
            const anthropicConfig: any = {
                model: anthropicModel,
                maxTokens: MAX_TOKENS,
                apiKey,
                clientOptions: {
                    baseURL: `${window.location.origin}/api/agent/proxy`,
                    dangerouslyAllowBrowser: true,
                    defaultHeaders: { 'anthropic-beta': ANTHROPIC_BETA_HEADER },
                },
                thinking: anthropicThinking(anthropicModel, THINKING_BUDGET),
            };
            const llm = new ChatAnthropic(anthropicConfig);
            llmWithTools = llm.bindTools(tools);
        }
        // Static cached system prompt (prompt caching breakpoint via cache_control)
        const isGo2 = /go2/i.test(robotModel);
        const staticPrompt = buildStaticPrompt(isGo2, usingGeminiEr, userInstructionsRef.current, currentProfile?.hiddenActions);
        const systemMessage = provider === 'anthropic'
            ? new SystemMessage({
                content: [
                    {
                        type: 'text',
                        text: staticPrompt,
                        // Caches tools + system prefix. Subsequent turns within the
                        // 5-minute TTL read the prefix at 0.1× input cost.
                        cache_control: { type: 'ephemeral' },
                    } as any,
                ],
            })
            : new SystemMessage(staticPrompt);
        // Create an assistant message placeholder for streaming
        let currentMsgId = (Date.now() + 1).toString();
        setMessages((prev) => [
            ...prev,
            {
                id: currentMsgId,
                role: 'assistant',
                content: '',
                timestamp: new Date(),
            },
        ]);
        const abortController = new AbortController();
        abortRef.current = abortController;
        // Per-user-turn robustness state
        const failureStreakByTool = new Map<string, number>();
        const lastCallSignatureByTool = new Map<string, string>();
        let softLandingInjected = false;
        const FAILURE_STREAK_LIMIT = 3;
        const SOFT_LANDING_ITERATION = 50;
        try {
            let iterations = 0;
            let done = false;
            while (!done && iterations < MAX_ITERATIONS) {
                if (abortController.signal.aborted)
                    break;
                iterations++;
                // Drain any user messages submitted mid-mission. They were already
                // shown in the UI by sendMessage(); here we surface them to the model
                // by appending HumanMessages before the next LLM call. The in-flight
                // tool (if any) has already completed by this point — we're between
                // iterations, which is a safe append point for all providers.
                if (injectedQueueRef.current.length > 0) {
                    const pending = injectedQueueRef.current.splice(0);
                    setInjectedPendingCount(0);
                    for (const injText of pending) {
                        chatHistoryRef.current.push(new HumanMessage(`[user injected mid-mission] ${injText}`));
                    }
                }
                // Max-iterations soft landing: at iter 50 of 60, inject a one-shot
                // nudge so the model wraps up or asks the user before the hard cap.
                if (!softLandingInjected &&
                    iterations === SOFT_LANDING_ITERATION &&
                    MAX_ITERATIONS - SOFT_LANDING_ITERATION > 0) {
                    softLandingInjected = true;
                    chatHistoryRef.current.push(new HumanMessage(`[system note] You have used ${SOFT_LANDING_ITERATION} of ${MAX_ITERATIONS} iterations this turn. Wrap up now: either finish the task, summarize what you have done and what is left, or call ask_user. Do not start new long workflows.`));
                }
                const allMessages: BaseMessage[] = [systemMessage, ...chatHistoryRef.current];
                let fullContent = '';
                let toolCalls: any[] = [];
                let usage: any = null;
                const stream = await llmWithTools.stream(allMessages, {
                    signal: abortController.signal,
                });
                for await (const chunk of stream) {
                    if (abortController.signal.aborted)
                        break;
                    // Capture cache usage from the final chunk
                    if ((chunk as any).usage_metadata) {
                        usage = (chunk as any).usage_metadata;
                    }
                    else if ((chunk as any).response_metadata?.usage) {
                        usage = (chunk as any).response_metadata.usage;
                    }
                    if (chunk.content) {
                        const textContent = typeof chunk.content === 'string'
                            ? chunk.content
                            : (chunk.content as any[])
                                .filter((c: any) => c.type === 'text')
                                .map((c: any) => c.text)
                                .join('');
                        if (textContent) {
                            fullContent += textContent;
                            setMessages((prev) => prev.map((m) => m.id === currentMsgId ? { ...m, content: fullContent } : m));
                        }
                    }
                    if (chunk.tool_call_chunks && chunk.tool_call_chunks.length > 0) {
                        for (const tc of chunk.tool_call_chunks) {
                            if (tc.index !== undefined) {
                                while (toolCalls.length <= tc.index) {
                                    toolCalls.push({ id: '', name: '', args: '' });
                                }
                                if (tc.id)
                                    toolCalls[tc.index].id = tc.id;
                                if (tc.name)
                                    toolCalls[tc.index].name = tc.name;
                                if (tc.args)
                                    toolCalls[tc.index].args += tc.args;
                            }
                        }
                    }
                }
                if (usage) {
                    // Surface cache hits for debugging / verification
                    // eslint-disable-next-line no-console
                    console.debug('[agent] usage', {
                        iter: iterations,
                        input: usage.input_tokens ?? usage.prompt_tokens,
                        output: usage.output_tokens ?? usage.completion_tokens,
                        cache_creation: usage.cache_creation_input_tokens ??
                            usage.input_token_details?.cache_creation,
                        cache_read: usage.cache_read_input_tokens ??
                            usage.input_token_details?.cache_read,
                    });
                }
                if (abortController.signal.aborted)
                    break;
                const parsedCalls = toolCalls
                    .filter((tc) => tc.name)
                    .map((tc) => ({
                    id: tc.id,
                    name: tc.name,
                    args: tc.args ? safeParse(tc.args) : {},
                }));
                chatHistoryRef.current.push(new AIMessage({
                    content: fullContent,
                    tool_calls: parsedCalls,
                }));
                if (parsedCalls.length > 0) {
                    // Partition calls: reads run in parallel, writes run serially in order
                    const reads = parsedCalls.filter((tc) => READ_ONLY_TOOL_NAMES.has(tc.name));
                    const writes = parsedCalls.filter((tc) => !READ_ONLY_TOOL_NAMES.has(tc.name));
                    // Per-call UI message placeholders keyed by tool_call id
                    const msgIds = new Map<string, string>();
                    for (let i = 0; i < parsedCalls.length; i++) {
                        const tc = parsedCalls[i];
                        const mid = `${Date.now()}-${iterations}-${i}-${tc.id || tc.name}`;
                        msgIds.set(tc.id || `${tc.name}-${i}`, mid);
                        setMessages((prev) => [
                            ...prev,
                            {
                                id: mid,
                                role: 'assistant' as const,
                                content: '',
                                timestamp: new Date(),
                                toolCall: {
                                    name: tc.name,
                                    status: 'running' as const,
                                    detail: summarizeToolCall(tc.name, tc.args) ?? undefined,
                                },
                            },
                        ]);
                    }
                    const execCall = async (tc: {
                        id: string;
                        name: string;
                        args: any;
                    }, indexKey: string): Promise<{
                        id: string;
                        name: string;
                        result: string;
                    }> => {
                        if (abortController.signal.aborted)
                            return { id: tc.id, name: tc.name, result: 'Aborted.' };
                        setCurrentToolCall(tc.name);
                        const argsJson = safeStringify(tc.args);
                        const signature = `${tc.name}::${argsJson}`;
                        // Repeat-call detection — if the model emits the exact same
                        // (tool, args) twice in a row, short-circuit with a synthetic
                        // error telling it the call is a no-op and to try something else.
                        const prevSig = lastCallSignatureByTool.get(tc.name);
                        let result: string;
                        if (prevSig && prevSig === signature) {
                            result = JSON.stringify({
                                ok: false,
                                code: 'repeat_call_blocked',
                                detail: `You just called ${tc.name} with these exact arguments and nothing has changed. This call is being blocked to prevent a loop.`,
                                suggestion: 'Read the previous tool result or [state] again, then try a different approach or ask the user.',
                            });
                            const mid = msgIds.get(indexKey);
                            if (mid) {
                                setMessages((prev) => prev.map((m) => m.id === mid
                                    ? {
                                        ...m,
                                        toolCall: {
                                            ...(m.toolCall ?? { name: tc.name }),
                                            status: 'error' as const,
                                        },
                                    }
                                    : m));
                            }
                            lastErrorRef.current = 'repeat_call_blocked on ' + tc.name;
                            return { id: tc.id, name: tc.name, result };
                        }
                        // Circuit breaker — after N consecutive failures of the same
                        // tool within one user turn, force a fallback to ask_user
                        // instead of running the tool again.
                        const streak = failureStreakByTool.get(tc.name) || 0;
                        if (streak >= FAILURE_STREAK_LIMIT) {
                            result = JSON.stringify({
                                ok: false,
                                code: 'circuit_breaker_open',
                                detail: `${tc.name} has failed ${streak} times in a row this turn. Further calls are blocked.`,
                                suggestion: 'Call ask_user to explain the problem and get guidance, or try a completely different tool.',
                            });
                            const mid = msgIds.get(indexKey);
                            if (mid) {
                                setMessages((prev) => prev.map((m) => m.id === mid
                                    ? {
                                        ...m,
                                        toolCall: {
                                            ...(m.toolCall ?? { name: tc.name }),
                                            status: 'error' as const,
                                        },
                                    }
                                    : m));
                            }
                            lastErrorRef.current = `circuit_breaker_open on ${tc.name}`;
                            return { id: tc.id, name: tc.name, result };
                        }
                        const tool = tools.find((t) => t.name === tc.name);
                        result = `Error: Tool "${tc.name}" not found.`;
                        if (tool) {
                            currentToolMsgIdRef.current = msgIds.get(indexKey) || null;
                            try {
                                result = await tool.invoke(tc.args);
                            }
                            catch (err: any) {
                                result = JSON.stringify({
                                    ok: false,
                                    code: 'tool_exception',
                                    detail: err?.message || 'Tool execution failed',
                                });
                            }
                            finally {
                                currentToolMsgIdRef.current = null;
                            }
                        }
                        // Mark UI status
                        const finalStatus: 'done' | 'error' = isErrorResult(result) ? 'error' : 'done';
                        const mid = msgIds.get(indexKey);
                        if (mid) {
                            setMessages((prev) => prev.map((m) => m.id === mid
                                ? {
                                    ...m,
                                    toolCall: {
                                        ...(m.toolCall ?? { name: tc.name }),
                                        status: finalStatus,
                                        progress: undefined,
                                    },
                                }
                                : m));
                        }
                        // Persist last structured error for the next state block
                        const parsed = parseToolResult(result);
                        if (parsed && parsed.ok === false) {
                            lastErrorRef.current = formatLastError(parsed);
                            failureStreakByTool.set(tc.name, streak + 1);
                        }
                        else {
                            failureStreakByTool.set(tc.name, 0);
                        }
                        lastCallSignatureByTool.set(tc.name, signature);
                        return { id: tc.id, name: tc.name, result };
                    };
                    // Run reads in parallel
                    const readResults = await Promise.all(reads.map((tc, i) => execCall(tc, tc.id || `${tc.name}-${parsedCalls.indexOf(tc)}`)));
                    // Run writes serially in the model's original order
                    const writeResults: Array<{
                        id: string;
                        name: string;
                        result: string;
                    }> = [];
                    for (const tc of writes) {
                        if (abortController.signal.aborted)
                            break;
                        writeResults.push(await execCall(tc, tc.id || `${tc.name}-${parsedCalls.indexOf(tc)}`));
                    }
                    // Push tool results back to history in the ORIGINAL order the model emitted
                    const resultsById = new Map<string, string>();
                    for (const r of [...readResults, ...writeResults]) {
                        resultsById.set(r.id || r.name, r.result);
                    }
                    for (const tc of parsedCalls) {
                        const res = resultsById.get(tc.id || tc.name) || '';
                        chatHistoryRef.current.push(new ToolMessage({
                            content: res,
                            tool_call_id: tc.id || tc.name,
                        }));
                    }
                    setCurrentToolCall(null);
                    currentMsgId = (Date.now() + iterations + 2).toString();
                    setMessages((prev) => [
                        ...prev,
                        {
                            id: currentMsgId,
                            role: 'assistant' as const,
                            content: '',
                            timestamp: new Date(),
                        },
                    ]);
                }
                else {
                    // No tool calls: if we also got no text, surface a clear message
                    // instead of leaving an empty assistant bubble (helps debug Gemini
                    // streaming issues).
                    if (!fullContent.trim()) {
                        const empty = '(Empty response from model.)';
                        setMessages((prev) => prev.map((m) => m.id === currentMsgId ? { ...m, content: empty } : m));
                    }
                    done = true;
                }
            }
        }
        catch (err: any) {
            if (err.name === 'AbortError') {
                // User stopped
            }
            else {
                const errMsg = err.status === 401
                    ? 'Invalid API key. Please check your key in Settings.'
                    : err.status === 429
                        ? 'Rate limited. Please wait a moment and try again.'
                        : `Error: ${err.message || 'Something went wrong'}`;
                setError(errMsg);
                setMessages((prev) => [
                    ...prev,
                    {
                        id: (Date.now() + 99).toString(),
                        role: 'assistant',
                        content: errMsg,
                        timestamp: new Date(),
                    },
                ]);
            }
        }
        finally {
            setIsLoading(false);
            isLoadingRef.current = false;
            setCurrentToolCall(null);
            abortRef.current = null;
            // Drop any injections that arrived after the loop exited (e.g. during
            // an error or abort) so they don't bleed into the next turn.
            if (injectedQueueRef.current.length > 0) {
                injectedQueueRef.current = [];
                setInjectedPendingCount(0);
            }
        }
    }, [
        apiKey,
        model,
        provider,
        tools,
        connection,
        currentProfile,
        places,
        getCurrentPose,
        getGo2State,
        isEmergencyStopped,
        isAntiCollisionOn,
        isLightOn,
        usingGeminiEr,
        toolContext,
        handleErUiEvent,
        getFrontCameraFrame,
        visionMemory,
        cancelWaypointNav,
        dispatchAction,
    ]);
    // Late binding for watch events that arrive while the agent is idle.
    sendMessageRef.current = sendMessage;
    const stop = useCallback(() => {
        abortRef.current?.abort();
        watcherManagerRef.current?.disarmAll();
        try {
            cancelWaypointNav();
        }
        catch { }
        try {
            dispatchAction({ typeKey: 'mode', request: { mode: 'stop_move' } });
        }
        catch { }
    }, [cancelWaypointNav, dispatchAction]);
    const appendLocalMessage = useCallback((message: Omit<AgentMessage, 'id' | 'timestamp'>) => {
        setMessages((prev) => [
            ...prev,
            {
                ...message,
                id: `${Date.now()}-${Math.random().toString(36).slice(2, 8)}`,
                timestamp: new Date(),
            },
        ]);
    }, []);
    const clearMessages = useCallback(() => {
        setMessages([]);
        chatHistoryRef.current = [];
        erChainRef.current = createErChainState();
        missionMsgIdRef.current = null;
        watcherManagerRef.current?.disarmAll();
        scratchpadRef.current.clear();
        lastErrorRef.current = null;
        setError(null);
        setPendingQuestion(null);
        pendingQuestionResolverRef.current = null;
        injectedQueueRef.current = [];
        setInjectedPendingCount(0);
    }, []);
    const getStateBlockContext = useCallback((): import('@/lib/agent/system-prompt').StateBlockContext => {
        const robotModel = currentProfile?.id || 'unknown';
        const battery = batteryStateRef.current;
        const go2Snapshot = getGo2State();
        return {
            robotName: connection.connectedRobot?.name || 'Robot',
            robotModel,
            places: places.map((p) => ({ name: p.name, x: p.x, y: p.y, theta: p.theta })),
            battery: battery
                ? { percentage: battery.percentage, charging: battery.power_supply_status === 1 }
                : null,
            pose: getCurrentPose(),
            lastError: null,
            scratchpad: scratchpadRef.current.read() || null,
            go2: go2Snapshot,
            estop: isEmergencyStopped(),
            antiCollision: isAntiCollisionOn(),
            light: isLightOn(),
            waypointRoutes: cachedRouteNamesRef.current,
        };
    }, [currentProfile, connection.connectedRobot, places, getCurrentPose, getGo2State, isEmergencyStopped, isAntiCollisionOn, isLightOn]);
    return {
        messages,
        sendMessage,
        isLoading,
        error,
        currentToolCall,
        stop,
        clearMessages,
        appendLocalMessage,
        isConfigured,
        pendingQuestion,
        answerPendingQuestion,
        injectedPendingCount,
        toolContext,
        getStateBlockContext,
        isGo2: isGo2Robot,
        // Vision spatial memory
        isCapturing: visionMemory.isCapturing,
        isMemoryContextEnabled: visionMemory.isMemoryContextEnabled,
        captureCount: visionMemory.captureCount,
        toggleCapture: visionMemory.toggleCapture,
        toggleMemoryContext: visionMemory.toggleMemoryContext,
    };
}
function safeParse(s: string): any {
    try {
        return JSON.parse(s);
    }
    catch {
        return {};
    }
}
function safeStringify(v: any): string {
    try {
        return JSON.stringify(v);
    }
    catch {
        return '';
    }
}
function isErrorResult(s: string): boolean {
    if (!s)
        return false;
    if (s.startsWith('Error'))
        return true;
    const parsed = parseToolResult(s);
    return parsed?.ok === false;
}
