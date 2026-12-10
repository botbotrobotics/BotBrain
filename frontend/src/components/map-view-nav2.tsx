'use client';
import React, { memo, useEffect, useRef, useState, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { MapPin, Map as MapIcon, Maximize2, Minimize2, ZoomIn, ZoomOut, Crosshair, Square, Route, X, Send, Home, Layers } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import useOccupancyGrid from '@/hooks/ros/useOccupancyGrid';
import useMapPose from '@/hooks/ros/useMapPose';
import useNav2Waypoints, { Waypoint } from '@/hooks/ros/useNav2Waypoints';
import useRosNavPlan from '@/hooks/ros/useRosNavPlan';
import useInitialPose from '@/hooks/ros/useInitialPose';
import { useActiveWaypoint } from '@/contexts/ActiveWaypointContext';
import { useNavigationTargets } from '@/contexts/NavigationTargetsContext';
import { useControlPermission } from '@/hooks/useControlPermission';
import { usePersistedState } from '@/hooks/usePersistedState';
import useElementWidth from '@/hooks/useElementWidth';
import { ViewerToolbar, ToolbarButton, ToolbarDivider, ToolbarOverflowMenu, ToolbarMenuItem, } from '@/components/ui/viewer-toolbar';
import LocalizationConfidenceIndicator from '@/components/cockpit/LocalizationConfidenceIndicator';
import { FadeOnApproach } from '@/components/ui/fade-on-approach';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { useCommandScreen, useRobotActiveCommand } from '@/contexts/ActiveCommandContext';
// Screen this map registers as the origin of its goals
const COMMAND_ORIGIN = 'map-view-nav2';
// Below this container width the toolbar drops button labels and shows
// icons only (tooltips carry the text). Sized so the widest toolbar (goal
// staged: Home/Navigate/Send/Clear + view controls + expand) never wraps.
const MAP_TOOLBAR_NARROW_WIDTH = 640;
// Below this width even the icon-only toolbar (which also carries the
// localization and route status) gets crowded; the secondary view toggles
// (Center, Plan, Costmap) move into an overflow menu.
const MAP_TOOLBAR_COMPACT_WIDTH = 480;
interface MapViewNav2Props {
    className?: string;
    /** Position override for the legend when a parent reserves the default
        bottom-right corner (e.g. the cockpit's Vision/GPS switcher). */
    legendClassName?: string;
    /** When set (cockpit), the toolbar shows an expand/restore toggle. */
    isExpanded?: boolean;
    onToggleExpand?: () => void;
}
interface ViewState {
    scale: number;
    translateX: number;
    translateY: number;
    rotation: number;
    isDragging: boolean;
    dragStartX: number;
    dragStartY: number;
}
function MapViewNav2Impl({ className = '', legendClassName = 'bottom-3 right-3', isExpanded, onToggleExpand, }: MapViewNav2Props) {
    const { connection } = useRobotConnection();
    const { t } = useLanguage();
    const { dispatch: notificationDispatch } = useNotifications();
    const canvasRef = useRef<HTMLCanvasElement>(null);
    const containerRef = useRef<HTMLDivElement>(null);
    const animationFrameRef = useRef<number | undefined>(undefined);
    const containerWidth = useElementWidth(containerRef);
    const isNarrow = containerWidth > 0 && containerWidth < MAP_TOOLBAR_NARROW_WIDTH;
    const isCompact = containerWidth > 0 && containerWidth < MAP_TOOLBAR_COMPACT_WIDTH;
    const mapTopic = '/map';
    const { occupancyGrid, isLoading, error, retry } = useOccupancyGrid({ topicName: mapTopic });
    // Get robot position in map frame
    const robotPose = useMapPose();
    // Get navigation plan
    const { navPlan } = useRosNavPlan('/plan');
    const [showNavPlan, setShowNavPlan] = usePersistedState<boolean>('cockpit-map-show-nav-plan', false);
    // Local costmap overlay
    const [showLocalCostmap, setShowLocalCostmap] = usePersistedState<boolean>('cockpit-map-show-local-costmap', false);
    const { occupancyGrid: localCostmap } = useOccupancyGrid({
        topicName: '/local_costmap/costmap',
        enabled: showLocalCostmap,
        throttleMs: 0 // No throttling for real-time updates
    });
    const localCostmapRef = useRef(localCostmap);
    const costmapDataHashRef = useRef<string>('');
    // Worker-produced bitmap caches (avoids per-frame ImageData allocation + per-pixel loop)
    const mapBitmapRef = useRef<ImageBitmap | null>(null);
    const mapBitmapKeyRef = useRef<unknown>(null);
    const costmapBitmapRef = useRef<ImageBitmap | null>(null);
    const occupancyWorkerRef = useRef<Worker | null>(null);
    const occupancyFrameCounterRef = useRef(0);
    // Navigation waypoints functionality
    const { navigateThroughWaypoints, cancelNavigation, isNavigating: isHookNavigating, currentWaypointIndex, navigationError, isConnected: nav2Connected } = useNav2Waypoints();
    // The hook's state starts over when the map is reopened; the active command
    // still knows a goal this map sent. Null on a multi-robot map of another robot.
    const activeCommand = useRobotActiveCommand();
    useCommandScreen(COMMAND_ORIGIN, activeCommand !== null);
    const ownsGoal = activeCommand?.isOwnedBy(COMMAND_ORIGIN) ?? false;
    const isNavigating = isHookNavigating || ownsGoal;
    const wasCancelled = activeCommand?.wasCancelled;
    const confirmNavigation = useConfirmNavigation();
    // Active waypoint context for displaying route waypoints on map
    const { routeWaypoints, currentWaypointIndex: routeWaypointIndex, isRouteActive } = useActiveWaypoint();
    // Navigation targets context for AR overlay
    const { setSingleGoal } = useNavigationTargets();
    // Control permission check
    const { canControl } = useControlPermission();
    const [isWaypointMode, setIsWaypointMode] = useState(false);
    const [waypoint, setWaypoint] = useState<Waypoint | null>(null);
    const [isDraggingWaypoint, setIsDraggingWaypoint] = useState(false);
    const [tempWaypoint, setTempWaypoint] = useState<Waypoint | null>(null);
    const [hasNavigationStarted, setHasNavigationStarted] = useState(false);
    const [isStopping, setIsStopping] = useState(false);
    // Set Home mode state
    const [isSetHomeMode, setIsSetHomeMode] = useState(false);
    const [isDraggingHome, setIsDraggingHome] = useState(false);
    const [tempHomePose, setTempHomePose] = useState<{
        x: number;
        y: number;
        theta: number;
    } | null>(null);
    const { publishInitialPose } = useInitialPose();
    const [viewState, setViewState] = useState<ViewState>({
        scale: 1,
        translateX: 0,
        translateY: 0,
        rotation: 0,
        isDragging: false,
        dragStartX: 0,
        dragStartY: 0
    });
    // Center on robot mode state
    const [isRobotCentered, setIsRobotCentered] = useState(false);
    const isFirstCenteredActivation = useRef(true);
    // Reset first activation flag when centered mode is turned off
    useEffect(() => {
        if (!isRobotCentered) {
            isFirstCenteredActivation.current = true;
        }
    }, [isRobotCentered]);
    // Store robot pose in a ref to access in render loop without causing re-creation
    const robotPoseRef = useRef(robotPose);
    useEffect(() => {
        robotPoseRef.current = robotPose;
    }, [robotPose]);
    // Store local costmap in a ref to access in render loop
    useEffect(() => {
        localCostmapRef.current = localCostmap;
    }, [localCostmap]);
    // Spawn occupancy-grid worker once per component instance
    useEffect(() => {
        const worker = new Worker(new URL('../workers/occupancy-grid.worker.ts', import.meta.url));
        occupancyWorkerRef.current = worker;
        // Responses are routed back via MessageChannel ports per request — no global handler needed.
        return () => {
            worker.terminate();
            occupancyWorkerRef.current = null;
            if (mapBitmapRef.current) {
                mapBitmapRef.current.close();
                mapBitmapRef.current = null;
            }
            if (costmapBitmapRef.current) {
                costmapBitmapRef.current.close();
                costmapBitmapRef.current = null;
            }
        };
    }, []);
    // Re-rasterize base map whenever it changes (identity comparison via the hook)
    useEffect(() => {
        const worker = occupancyWorkerRef.current;
        if (!worker || !occupancyGrid)
            return;
        if (mapBitmapKeyRef.current === occupancyGrid)
            return;
        mapBitmapKeyRef.current = occupancyGrid;
        const id = ++occupancyFrameCounterRef.current;
        const channel = new MessageChannel();
        channel.port1.onmessage = (e: MessageEvent<{
            id: number;
            bitmap: ImageBitmap;
        }>) => {
            if (mapBitmapRef.current)
                mapBitmapRef.current.close();
            mapBitmapRef.current = e.data.bitmap;
            channel.port1.close();
        };
        worker.postMessage({
            id,
            width: occupancyGrid.info.width,
            height: occupancyGrid.info.height,
            data: occupancyGrid.data,
            mode: 'map',
            responsePort: channel.port2,
        }, [channel.port2]);
    }, [occupancyGrid]);
    // Re-rasterize local costmap when its hash changes
    useEffect(() => {
        const worker = occupancyWorkerRef.current;
        if (!worker || !showLocalCostmap || !localCostmap)
            return;
        const dataHash = `${localCostmap.info.width}-${localCostmap.info.height}-${localCostmap.data[0]}-${localCostmap.data[localCostmap.data.length - 1]}`;
        if (dataHash === costmapDataHashRef.current)
            return;
        costmapDataHashRef.current = dataHash;
        const id = ++occupancyFrameCounterRef.current;
        const channel = new MessageChannel();
        channel.port1.onmessage = (e: MessageEvent<{
            id: number;
            bitmap: ImageBitmap;
        }>) => {
            if (costmapBitmapRef.current)
                costmapBitmapRef.current.close();
            costmapBitmapRef.current = e.data.bitmap;
            channel.port1.close();
        };
        worker.postMessage({
            id,
            width: localCostmap.info.width,
            height: localCostmap.info.height,
            data: localCostmap.data,
            mode: 'costmap',
            responsePort: channel.port2,
        }, [channel.port2]);
    }, [localCostmap, showLocalCostmap]);
    // Coming back while our goal still runs: show its marker and watch for its end
    const ownGoal = ownsGoal ? activeCommand?.command?.target ?? null : null;
    useEffect(() => {
        if (!ownGoal)
            return;
        setWaypoint(prev => prev ?? ownGoal);
        setHasNavigationStarted(true);
    }, [ownGoal]);
    // Monitor navigation state changes
    useEffect(() => {
        if (!isNavigating && hasNavigationStarted) {
            // Navigation just ended
            setHasNavigationStarted(false);
            setIsStopping(false); // Reset stopping state
            console.log('Navigation ended');
            // Clear single goal from AR overlay context
            setSingleGoal(null);
            // Check if waypoint was reached (single waypoint mode). A cancel from
            // the command bar ends it too, and keeps the goal like the Stop here.
            if (waypoint !== null && !wasCancelled?.(COMMAND_ORIGIN)) {
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'success',
                        title: 'Navigation Complete',
                        message: 'Successfully reached destination'
                    }
                });
                // Clear the waypoint after successful navigation
                setWaypoint(null);
            }
        }
    }, [isNavigating, hasNavigationStarted, waypoint, notificationDispatch, setSingleGoal, wasCancelled]);
    const renderMap = useCallback(() => {
        if (!canvasRef.current || !occupancyGrid || !containerRef.current)
            return;
        const canvas = canvasRef.current;
        const ctx = canvas.getContext('2d');
        if (!ctx)
            return;
        const container = containerRef.current;
        const containerWidth = container.clientWidth;
        const containerHeight = container.clientHeight;
        // Set canvas size to match container
        canvas.width = containerWidth;
        canvas.height = containerHeight;
        // Clear canvas
        ctx.fillStyle = '#1a1a1a';
        ctx.fillRect(0, 0, canvas.width, canvas.height);
        // Save context state
        ctx.save();
        // Apply transformations
        ctx.translate(containerWidth / 2, containerHeight / 2);
        ctx.translate(viewState.translateX, viewState.translateY);
        ctx.rotate(viewState.rotation);
        ctx.scale(viewState.scale, viewState.scale);
        // Calculate map dimensions in pixels
        const mapWidth = occupancyGrid.info.width;
        const mapHeight = occupancyGrid.info.height;
        const resolution = occupancyGrid.info.resolution;
        // Draw map centered
        const mapOffsetX = -mapWidth / 2;
        const mapOffsetY = -mapHeight / 2;
        // Worker-rasterized bitmap is drawn directly. Skip frame if not yet ready;
        // it'll appear on the next animation tick after the worker responds.
        if (mapBitmapRef.current) {
            ctx.imageSmoothingEnabled = false; // Crisp pixels when zoomed
            ctx.drawImage(mapBitmapRef.current, mapOffsetX, mapOffsetY);
        }
        // Draw local costmap overlay if enabled — uses worker-produced bitmap
        if (showLocalCostmap && localCostmapRef.current && occupancyGrid.info.origin && costmapBitmapRef.current) {
            const costmap = localCostmapRef.current;
            const costmapWidth = costmap.info.width;
            const costmapHeight = costmap.info.height;
            const costmapResolution = costmap.info.resolution;
            const costmapBitmap = costmapBitmapRef.current;
            {
                {
                    // Scale factor if costmap resolution differs from base map
                    const scaleFactor = costmapResolution / resolution;
                    // The local costmap is in odom frame, centered around the robot
                    // We need to position it relative to the robot's position in the map frame
                    const currentPose = robotPoseRef.current;
                    let drawX: number, drawY: number;
                    if (currentPose) {
                        // Calculate the costmap center in odom frame
                        const costmapCenterOdomX = costmap.info.origin.position.x + (costmapWidth * costmapResolution) / 2;
                        const costmapCenterOdomY = costmap.info.origin.position.y + (costmapHeight * costmapResolution) / 2;
                        // The robot position in the map frame gives us the transform
                        // Assuming odom and map frames are approximately aligned (which is common with AMCL/localization)
                        // The costmap origin relative to robot = costmap.origin - robot_in_odom
                        // We use robot's map position to place the costmap
                        // Calculate where the costmap origin would be in the map frame
                        // The costmap follows the robot, so its position relative to the robot should be preserved
                        const robotOdomX = costmapCenterOdomX; // Assume robot is at costmap center in odom
                        const robotOdomY = costmapCenterOdomY;
                        // Offset from costmap center to costmap origin
                        const offsetX = costmap.info.origin.position.x - robotOdomX;
                        const offsetY = costmap.info.origin.position.y - robotOdomY;
                        // Position costmap origin in map frame (robot position + offset)
                        const costmapMapOriginX = currentPose.x + offsetX;
                        const costmapMapOriginY = currentPose.y + offsetY;
                        // Convert to canvas coordinates
                        const costmapPixelX = (costmapMapOriginX - occupancyGrid.info.origin.position.x) / resolution;
                        const costmapPixelY = (costmapMapOriginY - occupancyGrid.info.origin.position.y) / resolution;
                        drawX = mapOffsetX + costmapPixelX;
                        drawY = mapOffsetY + (mapHeight - costmapPixelY - costmapHeight * scaleFactor);
                    }
                    else {
                        // Fallback: direct origin comparison (may be off due to frame difference)
                        const costmapOriginX = (costmap.info.origin.position.x - occupancyGrid.info.origin.position.x) / resolution;
                        const costmapOriginY = (costmap.info.origin.position.y - occupancyGrid.info.origin.position.y) / resolution;
                        drawX = mapOffsetX + costmapOriginX;
                        drawY = mapOffsetY + (mapHeight - costmapOriginY - costmapHeight * scaleFactor);
                    }
                    ctx.drawImage(costmapBitmap, drawX, drawY, costmapWidth * scaleFactor, costmapHeight * scaleFactor);
                }
            }
        }
        // Draw robot pose if available
        const currentRobotPose = robotPoseRef.current;
        if (currentRobotPose !== null && occupancyGrid.info.origin) {
            // Convert robot world position to map coordinates
            const mapX = (currentRobotPose.x - occupancyGrid.info.origin.position.x) / resolution;
            const mapY = (currentRobotPose.y - occupancyGrid.info.origin.position.y) / resolution;
            // Convert to canvas coordinates (with Y flip)
            const canvasX = mapOffsetX + mapX;
            const canvasY = mapOffsetY + (mapHeight - mapY);
            // Draw robot marker
            ctx.save();
            ctx.translate(canvasX, canvasY);
            ctx.rotate(-currentRobotPose.theta); // Negative for correct orientation
            // Robot size scaled appropriately
            const robotSize = 10 / viewState.scale;
            // Draw shadow for better visibility
            ctx.fillStyle = 'rgba(0, 0, 0, 0.3)';
            ctx.beginPath();
            ctx.arc(2 / viewState.scale, 2 / viewState.scale, robotSize, 0, Math.PI * 2);
            ctx.fill();
            // Draw robot body
            ctx.fillStyle = '#8b5cf6'; // Purple color (violet-500)
            ctx.strokeStyle = 'white';
            ctx.lineWidth = 2 / viewState.scale;
            ctx.beginPath();
            ctx.arc(0, 0, robotSize, 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();
            // Draw direction arrow
            ctx.fillStyle = 'white';
            ctx.strokeStyle = '#8b5cf6';
            ctx.lineWidth = 1.5 / viewState.scale;
            ctx.beginPath();
            const arrowLength = robotSize * 2;
            const arrowWidth = robotSize * 0.8;
            ctx.moveTo(robotSize + arrowLength, 0);
            ctx.lineTo(robotSize + arrowWidth, -arrowWidth);
            ctx.lineTo(robotSize + arrowWidth, -arrowWidth / 2);
            ctx.lineTo(robotSize, -arrowWidth / 2);
            ctx.lineTo(robotSize, arrowWidth / 2);
            ctx.lineTo(robotSize + arrowWidth, arrowWidth / 2);
            ctx.lineTo(robotSize + arrowWidth, arrowWidth);
            ctx.closePath();
            ctx.fill();
            ctx.stroke();
            ctx.restore();
        }
        // Draw navigation plan if enabled and available
        if (showNavPlan && navPlan && navPlan.poses.length > 1 && occupancyGrid.info.origin) {
            ctx.strokeStyle = '#22c55e'; // Green color for nav plan
            ctx.lineWidth = 2 / viewState.scale;
            ctx.globalAlpha = 0.8;
            ctx.beginPath();
            for (let i = 0; i < navPlan.poses.length; i++) {
                const pose = navPlan.poses[i].pose.position;
                // Convert to canvas coordinates
                const x = mapOffsetX + (pose.x - occupancyGrid.info.origin.position.x) / resolution;
                const y = mapOffsetY + (mapHeight - (pose.y - occupancyGrid.info.origin.position.y) / resolution);
                if (i === 0) {
                    ctx.moveTo(x, y);
                }
                else {
                    ctx.lineTo(x, y);
                }
            }
            ctx.stroke();
            ctx.globalAlpha = 1; // Reset alpha
        }
        // Draw single navigation goal waypoint
        if (waypoint && occupancyGrid.info.origin) {
            const x = mapOffsetX + (waypoint.x - occupancyGrid.info.origin.position.x) / resolution;
            const y = mapOffsetY + (mapHeight - (waypoint.y - occupancyGrid.info.origin.position.y) / resolution);
            ctx.save();
            ctx.translate(x, y);
            // Goal marker size
            const markerSize = 12 / viewState.scale;
            // Draw goal circle
            ctx.fillStyle = isNavigating ? '#f59e0b' : '#3b82f6'; // Orange when navigating, blue otherwise
            ctx.strokeStyle = 'white';
            ctx.lineWidth = 2 / viewState.scale;
            ctx.beginPath();
            ctx.arc(0, 0, markerSize, 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();
            // Draw direction indicator if waypoint has orientation
            if (waypoint.theta !== undefined) {
                ctx.rotate(-waypoint.theta);
                ctx.strokeStyle = isNavigating ? '#f59e0b' : '#3b82f6';
                ctx.lineWidth = 2 / viewState.scale;
                ctx.beginPath();
                ctx.moveTo(markerSize, 0);
                ctx.lineTo(markerSize * 2, 0);
                ctx.stroke();
                // Arrow head
                ctx.fillStyle = isNavigating ? '#f59e0b' : '#3b82f6';
                ctx.beginPath();
                ctx.moveTo(markerSize * 2, 0);
                ctx.lineTo(markerSize * 1.7, -markerSize * 0.3);
                ctx.lineTo(markerSize * 1.7, markerSize * 0.3);
                ctx.closePath();
                ctx.fill();
            }
            ctx.restore();
        }
        // Draw route waypoints (view-only, from context)
        if (isRouteActive && routeWaypoints.length > 0 && occupancyGrid.info.origin) {
            // Draw path between route waypoints
            if (routeWaypoints.length > 1) {
                ctx.strokeStyle = '#a855f7'; // Purple for waypoint routes
                ctx.lineWidth = 2 / viewState.scale;
                ctx.globalAlpha = 0.6;
                ctx.setLineDash([5 / viewState.scale, 5 / viewState.scale]);
                ctx.beginPath();
                routeWaypoints.forEach((wp, i) => {
                    const wpX = mapOffsetX + (wp.x - occupancyGrid.info.origin.position.x) / resolution;
                    const wpY = mapOffsetY + (mapHeight - (wp.y - occupancyGrid.info.origin.position.y) / resolution);
                    if (i === 0)
                        ctx.moveTo(wpX, wpY);
                    else
                        ctx.lineTo(wpX, wpY);
                });
                ctx.stroke();
                ctx.setLineDash([]);
                ctx.globalAlpha = 1;
            }
            // Draw route waypoint markers
            routeWaypoints.forEach((wp, index) => {
                const wpX = mapOffsetX + (wp.x - occupancyGrid.info.origin.position.x) / resolution;
                const wpY = mapOffsetY + (mapHeight - (wp.y - occupancyGrid.info.origin.position.y) / resolution);
                ctx.save();
                ctx.translate(wpX, wpY);
                const markerSize = 10 / viewState.scale;
                const isCurrentRouteWaypoint = index === routeWaypointIndex;
                const isReached = index < routeWaypointIndex;
                // Color: green if reached, orange if current, purple if pending
                ctx.fillStyle = isReached ? '#22c55e' : (isCurrentRouteWaypoint ? '#f59e0b' : '#a855f7');
                ctx.strokeStyle = 'white';
                ctx.lineWidth = 2 / viewState.scale;
                ctx.beginPath();
                ctx.arc(0, 0, markerSize, 0, Math.PI * 2);
                ctx.fill();
                ctx.stroke();
                // Draw number
                ctx.fillStyle = 'white';
                ctx.font = `bold ${8 / viewState.scale}px Arial`;
                ctx.textAlign = 'center';
                ctx.textBaseline = 'middle';
                ctx.fillText((index + 1).toString(), 0, 0);
                // Draw direction arrow
                if (wp.theta !== undefined) {
                    ctx.rotate(-wp.theta);
                    ctx.strokeStyle = isReached ? '#22c55e' : (isCurrentRouteWaypoint ? '#f59e0b' : '#a855f7');
                    ctx.lineWidth = 2 / viewState.scale;
                    ctx.beginPath();
                    ctx.moveTo(markerSize, 0);
                    ctx.lineTo(markerSize * 1.8, 0);
                    ctx.stroke();
                }
                ctx.restore();
            });
        }
        // Draw temporary home position while dragging
        if (tempHomePose && occupancyGrid.info.origin) {
            const x = mapOffsetX + (tempHomePose.x - occupancyGrid.info.origin.position.x) / resolution;
            const y = mapOffsetY + (mapHeight - (tempHomePose.y - occupancyGrid.info.origin.position.y) / resolution);
            ctx.save();
            ctx.translate(x, y);
            // Temporary home marker
            const markerSize = 14 / viewState.scale;
            // Draw house icon
            ctx.fillStyle = 'rgba(34, 197, 94, 0.5)'; // Semi-transparent green
            ctx.strokeStyle = '#22c55e';
            ctx.lineWidth = 2 / viewState.scale;
            ctx.setLineDash([3 / viewState.scale, 3 / viewState.scale]);
            // Draw circle background
            ctx.beginPath();
            ctx.arc(0, 0, markerSize, 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();
            ctx.setLineDash([]);
            // Draw house symbol
            ctx.fillStyle = 'white';
            ctx.strokeStyle = 'white';
            ctx.lineWidth = 1.5 / viewState.scale;
            const houseSize = markerSize * 0.6;
            // House body
            ctx.fillRect(-houseSize / 2, -houseSize / 4, houseSize, houseSize / 2);
            // Roof
            ctx.beginPath();
            ctx.moveTo(-houseSize * 0.7, -houseSize / 4);
            ctx.lineTo(0, -houseSize * 0.7);
            ctx.lineTo(houseSize * 0.7, -houseSize / 4);
            ctx.closePath();
            ctx.fill();
            // Draw direction if set
            if (tempHomePose.theta !== undefined) {
                ctx.rotate(-tempHomePose.theta);
                ctx.strokeStyle = '#22c55e';
                ctx.lineWidth = 2 / viewState.scale;
                ctx.beginPath();
                ctx.moveTo(markerSize, 0);
                ctx.lineTo(markerSize * 2.5, 0);
                ctx.stroke();
                // Arrow head
                ctx.fillStyle = '#22c55e';
                ctx.beginPath();
                ctx.moveTo(markerSize * 2.5, 0);
                ctx.lineTo(markerSize * 2.2, -markerSize * 0.3);
                ctx.lineTo(markerSize * 2.2, markerSize * 0.3);
                ctx.closePath();
                ctx.fill();
            }
            ctx.restore();
        }
        // Draw temporary waypoint while dragging
        if (tempWaypoint && occupancyGrid.info.origin) {
            const x = mapOffsetX + (tempWaypoint.x - occupancyGrid.info.origin.position.x) / resolution;
            const y = mapOffsetY + (mapHeight - (tempWaypoint.y - occupancyGrid.info.origin.position.y) / resolution);
            ctx.save();
            ctx.translate(x, y);
            // Temporary waypoint marker
            const markerSize = 12 / viewState.scale;
            ctx.fillStyle = 'rgba(59, 130, 246, 0.5)'; // Semi-transparent blue
            ctx.strokeStyle = '#3b82f6';
            ctx.lineWidth = 2 / viewState.scale;
            ctx.setLineDash([3 / viewState.scale, 3 / viewState.scale]);
            ctx.beginPath();
            ctx.arc(0, 0, markerSize, 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();
            ctx.setLineDash([]);
            // Draw direction if set
            if (tempWaypoint.theta !== undefined) {
                ctx.rotate(-tempWaypoint.theta);
                ctx.strokeStyle = '#3b82f6';
                ctx.lineWidth = 2 / viewState.scale;
                ctx.beginPath();
                ctx.moveTo(markerSize, 0);
                ctx.lineTo(markerSize * 2.5, 0);
                ctx.stroke();
            }
            ctx.restore();
        }
        // Restore context state
        ctx.restore();
    }, [occupancyGrid, viewState, waypoint, tempWaypoint, isDraggingWaypoint, showNavPlan, navPlan, isNavigating, tempHomePose, showLocalCostmap, isRouteActive, routeWaypoints, routeWaypointIndex]);
    // Initial scale calculation when map loads
    useEffect(() => {
        if (!occupancyGrid || !containerRef.current)
            return;
        const container = containerRef.current;
        const mapWidth = occupancyGrid.info.width;
        const mapHeight = occupancyGrid.info.height;
        // Calculate scale so map fits exactly with at least one edge touching the container
        const scaleX = container.clientWidth / mapWidth;
        const scaleY = container.clientHeight / mapHeight;
        const initialScale = Math.max(scaleX, scaleY);
        setViewState(prev => ({
            ...prev,
            scale: initialScale,
            translateX: 0,
            translateY: 0,
            rotation: 0
        }));
    }, [occupancyGrid]);
    // Robot-centered mode: keep robot at center with heading pointing up
    useEffect(() => {
        if (!isRobotCentered || !robotPose || !occupancyGrid || !containerRef.current)
            return;
        const container = containerRef.current;
        const containerWidth = container.clientWidth;
        const containerHeight = container.clientHeight;
        const mapWidth = occupancyGrid.info.width;
        const mapHeight = occupancyGrid.info.height;
        const resolution = occupancyGrid.info.resolution;
        // Calculate rotation to keep heading at top
        // Robot theta: 0 = east, PI/2 = north (counter-clockwise from east)
        // To make heading point UP on screen, we need rotation = theta - PI/2
        const rotation = robotPose.theta - Math.PI / 2;
        // Calculate robot position in map pixel coordinates
        const robotMapX = (robotPose.x - occupancyGrid.info.origin.position.x) / resolution;
        const robotMapY = (robotPose.y - occupancyGrid.info.origin.position.y) / resolution;
        // Robot position relative to map center (in canvas coordinates with Y flipped)
        const px = robotMapX - mapWidth / 2;
        const py = mapHeight / 2 - robotMapY;
        setViewState(prev => {
            // Only set scale on first activation, then preserve user zoom
            let scale = prev.scale;
            if (isFirstCenteredActivation.current) {
                // Calculate scale to fit rotated map in container
                const cosR = Math.abs(Math.cos(rotation));
                const sinR = Math.abs(Math.sin(rotation));
                const rotatedWidth = mapWidth * cosR + mapHeight * sinR;
                const rotatedHeight = mapWidth * sinR + mapHeight * cosR;
                const scaleX = containerWidth / rotatedWidth;
                const scaleY = containerHeight / rotatedHeight;
                scale = Math.max(scaleX, scaleY);
                isFirstCenteredActivation.current = false;
            }
            // Calculate translation to center robot using current/initial scale
            const cos = Math.cos(rotation);
            const sin = Math.sin(rotation);
            const scaledPx = scale * px;
            const scaledPy = scale * py;
            const rotatedX = scaledPx * cos - scaledPy * sin;
            const rotatedY = scaledPx * sin + scaledPy * cos;
            const translateX = -rotatedX;
            const translateY = -rotatedY;
            return {
                ...prev,
                scale,
                translateX,
                translateY,
                rotation,
                isDragging: false
            };
        });
    }, [isRobotCentered, robotPose, occupancyGrid]);
    // Render loop
    useEffect(() => {
        const animate = () => {
            renderMap();
            animationFrameRef.current = requestAnimationFrame(animate);
        };
        animate();
        return () => {
            if (animationFrameRef.current) {
                cancelAnimationFrame(animationFrameRef.current);
            }
        };
    }, [renderMap]);
    // Handle ESC key to cancel waypoint dragging
    useEffect(() => {
        const handleKeyDown = (e: KeyboardEvent) => {
            if (e.key === 'Escape') {
                if (isDraggingWaypoint || isWaypointMode) {
                    setIsDraggingWaypoint(false);
                    setTempWaypoint(null);
                    setIsWaypointMode(false);
                }
                if (isDraggingHome || isSetHomeMode) {
                    setIsDraggingHome(false);
                    setTempHomePose(null);
                    setIsSetHomeMode(false);
                }
            }
        };
        window.addEventListener('keydown', handleKeyDown);
        return () => window.removeEventListener('keydown', handleKeyDown);
    }, [isDraggingWaypoint, isWaypointMode, isDraggingHome, isSetHomeMode]);
    // Convert screen coordinates to world coordinates
    const screenToWorld = (screenX: number, screenY: number) => {
        if (!canvasRef.current || !occupancyGrid || !containerRef.current)
            return null;
        const rect = canvasRef.current.getBoundingClientRect();
        const canvasX = screenX - rect.left;
        const canvasY = screenY - rect.top;
        const container = containerRef.current;
        const containerWidth = container.clientWidth;
        const containerHeight = container.clientHeight;
        // Reverse translate to center + pan offset
        const relX = canvasX - containerWidth / 2 - viewState.translateX;
        const relY = canvasY - containerHeight / 2 - viewState.translateY;
        // Reverse rotation (apply inverse rotation for heading-up mode)
        const cos = Math.cos(-viewState.rotation);
        const sin = Math.sin(-viewState.rotation);
        const rotatedX = relX * cos - relY * sin;
        const rotatedY = relX * sin + relY * cos;
        // Reverse scale + convert to map pixel coordinates
        const mapX = rotatedX / viewState.scale + occupancyGrid.info.width / 2;
        const mapY = rotatedY / viewState.scale + occupancyGrid.info.height / 2;
        // Convert map coordinates to world coordinates
        const worldX = mapX * occupancyGrid.info.resolution + occupancyGrid.info.origin.position.x;
        const worldY = (occupancyGrid.info.height - mapY) * occupancyGrid.info.resolution + occupancyGrid.info.origin.position.y;
        return { x: worldX, y: worldY };
    };
    // Mouse event handlers
    const handleMouseDown = (e: React.MouseEvent) => {
        e.preventDefault();
        if (isSetHomeMode && occupancyGrid) {
            // Start setting home position with drag for orientation
            const worldPos = screenToWorld(e.clientX, e.clientY);
            if (worldPos) {
                const homePose = { x: worldPos.x, y: worldPos.y, theta: 0 };
                setTempHomePose(homePose);
                setIsDraggingHome(true);
            }
        }
        else if (isWaypointMode && occupancyGrid) {
            // Single waypoint mode - set new waypoint with drag for orientation
            const worldPos = screenToWorld(e.clientX, e.clientY);
            if (worldPos) {
                const newWaypoint = { x: worldPos.x, y: worldPos.y, theta: 0 };
                setTempWaypoint(newWaypoint);
                setIsDraggingWaypoint(true);
            }
        }
        else {
            // Normal pan mode - turn off centered mode
            if (isRobotCentered)
                setIsRobotCentered(false);
            setViewState(prev => ({
                ...prev,
                isDragging: true,
                dragStartX: e.clientX - prev.translateX,
                dragStartY: e.clientY - prev.translateY
            }));
        }
    };
    const handleMouseMove = (e: React.MouseEvent) => {
        e.preventDefault();
        if (isDraggingHome && tempHomePose) {
            // Update orientation based on mouse position
            const worldPos = screenToWorld(e.clientX, e.clientY);
            if (worldPos) {
                const dx = worldPos.x - tempHomePose.x;
                const dy = worldPos.y - tempHomePose.y;
                const theta = Math.atan2(dy, dx);
                setTempHomePose(prev => prev ? { ...prev, theta } : null);
            }
        }
        else if (isDraggingWaypoint && tempWaypoint) {
            // Update orientation based on mouse position
            const worldPos = screenToWorld(e.clientX, e.clientY);
            if (worldPos) {
                const dx = worldPos.x - tempWaypoint.x;
                const dy = worldPos.y - tempWaypoint.y;
                const theta = Math.atan2(dy, dx);
                setTempWaypoint(prev => prev ? { ...prev, theta } : null);
            }
        }
        else if (viewState.isDragging) {
            // Normal pan mode
            setViewState(prev => ({
                ...prev,
                translateX: e.clientX - prev.dragStartX,
                translateY: e.clientY - prev.dragStartY
            }));
        }
    };
    const handleMouseUp = () => {
        if (isDraggingHome && tempHomePose) {
            // Set home position
            const success = publishInitialPose(tempHomePose);
            if (success) {
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'success',
                        title: 'Home Position Set',
                        message: `Robot home position set at (${tempHomePose.x.toFixed(2)}, ${tempHomePose.y.toFixed(2)})`
                    }
                });
            }
            else {
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'error',
                        title: 'Failed to Set Home',
                        message: 'Could not set home position. Please check ROS connection.'
                    }
                });
            }
            setIsDraggingHome(false);
            setTempHomePose(null);
            setIsSetHomeMode(false);
        }
        else if (isDraggingWaypoint && tempWaypoint) {
            // Set single waypoint (replaces any existing waypoint)
            setWaypoint(tempWaypoint);
            setIsDraggingWaypoint(false);
            setTempWaypoint(null);
            // Exit waypoint mode after placing the goal
            setIsWaypointMode(false);
        }
        else {
            // Normal pan mode
            setViewState(prev => ({
                ...prev,
                isDragging: false
            }));
        }
    };
    const handleWheel = (e: React.WheelEvent) => {
        e.preventDefault();
        const delta = e.deltaY > 0 ? 0.9 : 1.1;
        setViewState(prev => ({
            ...prev,
            scale: Math.max(0.1, Math.min(10, prev.scale * delta))
        }));
    };
    // Touch event handlers for mobile
    const touchStartRef = useRef<{
        distance: number;
        scale: number;
    }>({ distance: 0, scale: 1 });
    const handleTouchStart = (e: React.TouchEvent) => {
        if (e.touches.length === 2) {
            // Pinch zoom - keep centered mode active
            const dx = e.touches[0].clientX - e.touches[1].clientX;
            const dy = e.touches[0].clientY - e.touches[1].clientY;
            touchStartRef.current = {
                distance: Math.sqrt(dx * dx + dy * dy),
                scale: viewState.scale
            };
        }
        else if (e.touches.length === 1) {
            // Single finger pan - turn off centered mode
            if (isRobotCentered)
                setIsRobotCentered(false);
            setViewState(prev => ({
                ...prev,
                isDragging: true,
                dragStartX: e.touches[0].clientX - prev.translateX,
                dragStartY: e.touches[0].clientY - prev.translateY
            }));
        }
    };
    const handleTouchMove = (e: React.TouchEvent) => {
        e.preventDefault();
        if (e.touches.length === 2) {
            const dx = e.touches[0].clientX - e.touches[1].clientX;
            const dy = e.touches[0].clientY - e.touches[1].clientY;
            const distance = Math.sqrt(dx * dx + dy * dy);
            const scale = touchStartRef.current.scale * (distance / touchStartRef.current.distance);
            setViewState(prev => ({
                ...prev,
                scale: Math.max(0.1, Math.min(10, scale))
            }));
        }
        else if (e.touches.length === 1 && viewState.isDragging) {
            setViewState(prev => ({
                ...prev,
                translateX: e.touches[0].clientX - prev.dragStartX,
                translateY: e.touches[0].clientY - prev.dragStartY
            }));
        }
    };
    const handleTouchEnd = () => {
        setViewState(prev => ({
            ...prev,
            isDragging: false
        }));
    };
    // Control button handlers
    const handleZoomIn = () => {
        setViewState(prev => ({
            ...prev,
            scale: Math.min(prev.scale * 1.2, 10)
        }));
    };
    const handleZoomOut = () => {
        setViewState(prev => ({
            ...prev,
            scale: Math.max(prev.scale / 1.2, 0.1)
        }));
    };
    const handleReset = () => {
        if (!occupancyGrid || !containerRef.current)
            return;
        const container = containerRef.current;
        const mapWidth = occupancyGrid.info.width;
        const mapHeight = occupancyGrid.info.height;
        // Calculate scale so map fits exactly with at least one edge touching the container
        const scaleX = container.clientWidth / mapWidth;
        const scaleY = container.clientHeight / mapHeight;
        const resetScale = Math.min(scaleX, scaleY);
        setViewState({
            scale: resetScale,
            translateX: 0,
            translateY: 0,
            rotation: 0,
            isDragging: false,
            dragStartX: 0,
            dragStartY: 0
        });
    };
    const handleStopNavigation = () => {
        console.log('=== STOP BUTTON CLICKED ===');
        console.log('Current state:', {
            isNavigating,
            hasNavigationStarted,
            currentWaypointIndex,
            hasWaypoint: waypoint !== null,
            nav2Connected
        });
        setIsStopping(true);
        // Cancel navigation with robust method
        try {
            const success = cancelNavigation();
            console.log('Cancel navigation result:', success);
            if (success) {
                console.log('Navigation cancelled successfully');
                setHasNavigationStarted(false);
                setSingleGoal(null); // Clear AR-overlay goal marker on cancel
                // Don't clear waypoint, just stop navigation
                // This allows user to resume or modify the goal
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'info',
                        title: 'Navigation Stopped',
                        message: 'Robot navigation has been cancelled'
                    }
                });
            }
            else {
                console.error('Failed to cancel navigation - cancelNavigation returned false');
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'error',
                        title: 'Stop Failed',
                        message: 'Failed to stop navigation. Please try again.'
                    }
                });
            }
        }
        catch (error) {
            console.error('Exception during cancel navigation:', error);
            notificationDispatch({
                type: 'ADD_NOTIFICATION',
                payload: {
                    type: 'error',
                    title: 'Stop Failed',
                    message: 'An error occurred while stopping navigation.'
                }
            });
        }
        // Reset stopping state after a short delay
        setTimeout(() => {
            setIsStopping(false);
        }, 1000);
    };
    const handleSendWaypoint = async () => {
        if (waypoint) {
            if (!(await confirmNavigation()))
                return;
            console.log('Sending waypoint:', waypoint);
            const success = navigateThroughWaypoints([waypoint], { origin: COMMAND_ORIGIN });
            if (success) {
                setIsWaypointMode(false);
                setHasNavigationStarted(true);
                // Update navigation targets context for AR overlay
                setSingleGoal({ x: waypoint.x, y: waypoint.y, theta: waypoint.theta });
                console.log('Navigation started successfully');
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'success',
                        title: 'Navigation Started',
                        message: 'Navigating to destination'
                    }
                });
            }
            else {
                console.error('Failed to start navigation:', navigationError);
                notificationDispatch({
                    type: 'ADD_NOTIFICATION',
                    payload: {
                        type: 'error',
                        title: 'Navigation Failed',
                        message: navigationError || 'Failed to start navigation. Please check Nav2 is running.'
                    }
                });
            }
        }
    };
    const handleClearWaypoint = () => {
        setWaypoint(null);
    };
    if (!connection.online) {
        return (<div className={`w-full h-full flex items-center justify-center bg-gray-100 dark:bg-botbot-dark rounded-lg ${className}`}>
        <div className="text-center">
          <MapIcon className="w-12 h-12 mx-auto mb-2 text-gray-400"/>
          <p className="text-sm text-gray-500">{t('robotOffline', 'robotDisconnected')}</p>
        </div>
      </div>);
    }
    return (<div className={`w-full h-full bg-gray-100 dark:bg-botbot-dark rounded-lg overflow-hidden relative ${className}`}>

      {/* Top overlay row with the toolbar, which also carries the localization
            and route status. The wrapper is pointer-events-none so the space
            beside the toolbar still pans the map. */}
      <div className="absolute top-3 inset-x-3 z-10 flex flex-wrap items-start justify-between gap-2 pointer-events-none">
      <ViewerToolbar floating={false} className="pointer-events-auto" icon={<MapIcon className="w-3.5 h-3.5"/>} label="Map View" narrow={isNarrow}>
        {isNavigating ? (<ToolbarButton variant="danger" iconOnly={isNarrow} label={isStopping ? 'Stopping' : 'Stop'} title={!canControl ? 'Control permission required' : isStopping ? 'Stopping navigation...' : 'Stop navigation - Click to stop the robot'} disabled={isStopping || !canControl} className={!isStopping && canControl ? 'animate-pulse' : undefined} onClick={handleStopNavigation}>
            {isStopping ? (<span className="w-3.5 h-3.5 border-2 border-white border-t-transparent rounded-full animate-spin"/>) : (<Square className="w-3.5 h-3.5"/>)}
          </ToolbarButton>) : (<>
            <ToolbarButton active={isSetHomeMode} iconOnly={isNarrow} label="Home" title={!canControl ? 'Control permission required' : isSetHomeMode ? 'Cancel set home' : 'Set home position'} disabled={!nav2Connected || !canControl} onClick={() => {
                setIsSetHomeMode(!isSetHomeMode);
                if (isWaypointMode)
                    setIsWaypointMode(false);
            }}>
              <Home className="w-3.5 h-3.5"/>
            </ToolbarButton>
            <ToolbarButton active={isWaypointMode} iconOnly={isNarrow} label="Navigate" title={!canControl ? 'Control permission required' : isWaypointMode ? 'Cancel navigation mode' : 'Navigate to location'} disabled={!nav2Connected || isNavigating || !canControl} onClick={() => {
                setIsWaypointMode(!isWaypointMode);
                if (isSetHomeMode)
                    setIsSetHomeMode(false);
            }}>
              {isWaypointMode ? <X className="w-3.5 h-3.5"/> : <MapPin className="w-3.5 h-3.5"/>}
            </ToolbarButton>
            {waypoint && (<>
                <ToolbarButton iconOnly label="Send" title={!canControl ? 'Control permission required' : 'Navigate to location'} disabled={!nav2Connected || !canControl} onClick={handleSendWaypoint}>
                  <Send className="w-3.5 h-3.5"/>
                </ToolbarButton>
                <ToolbarButton iconOnly label="Clear" title="Clear navigation goal" onClick={handleClearWaypoint}>
                  <X className="w-3.5 h-3.5"/>
                </ToolbarButton>
              </>)}
          </>)}
        <ToolbarDivider />
        {!isCompact && (<>
            <ToolbarButton iconOnly label="Zoom in" title="Zoom in" onClick={handleZoomIn}>
              <ZoomIn className="w-3.5 h-3.5"/>
            </ToolbarButton>
            <ToolbarButton iconOnly label="Zoom out" title="Zoom out" onClick={handleZoomOut}>
              <ZoomOut className="w-3.5 h-3.5"/>
            </ToolbarButton>
          </>)}
        {isCompact ? (<ToolbarOverflowMenu title="More map tools">
            <ToolbarMenuItem closeOnSelect={false} label="Zoom in" title="Zoom in" icon={<ZoomIn className="w-3.5 h-3.5"/>} onSelect={handleZoomIn}/>
            <ToolbarMenuItem closeOnSelect={false} label="Zoom out" title="Zoom out" icon={<ZoomOut className="w-3.5 h-3.5"/>} onSelect={handleZoomOut}/>
            <ToolbarMenuItem active={isRobotCentered} closeOnSelect={false} label="Center on robot" title={isRobotCentered ? 'Disable center on robot' : 'Center on robot'} icon={<Crosshair className="w-3.5 h-3.5"/>} onSelect={() => setIsRobotCentered(!isRobotCentered)}/>
            <ToolbarMenuItem active={showNavPlan} closeOnSelect={false} label="Navigation plan" title={showNavPlan ? 'Hide navigation plan' : 'Show navigation plan'} icon={<Route className="w-3.5 h-3.5"/>} onSelect={() => setShowNavPlan(!showNavPlan)}/>
            <ToolbarMenuItem active={showLocalCostmap} closeOnSelect={false} label="Local costmap" title={showLocalCostmap ? 'Hide local costmap' : 'Show local costmap'} icon={<Layers className="w-3.5 h-3.5"/>} onSelect={() => setShowLocalCostmap(!showLocalCostmap)}/>
          </ToolbarOverflowMenu>) : (<>
            <ToolbarButton active={isRobotCentered} iconOnly={isNarrow} label="Center" title={isRobotCentered ? 'Disable center on robot' : 'Center on robot'} onClick={() => setIsRobotCentered(!isRobotCentered)}>
              <Crosshair className="w-3.5 h-3.5"/>
            </ToolbarButton>
            <ToolbarButton active={showNavPlan} iconOnly={isNarrow} label="Plan" title={showNavPlan ? 'Hide navigation plan' : 'Show navigation plan'} onClick={() => setShowNavPlan(!showNavPlan)}>
              <Route className="w-3.5 h-3.5"/>
            </ToolbarButton>
            <ToolbarButton active={showLocalCostmap} iconOnly={isNarrow} label="Costmap" title={showLocalCostmap ? 'Hide local costmap' : 'Show local costmap'} onClick={() => setShowLocalCostmap(!showLocalCostmap)}>
              <Layers className="w-3.5 h-3.5"/>
            </ToolbarButton>
          </>)}
        {onToggleExpand && (<>
            <ToolbarDivider />
            <ToolbarButton iconOnly label={isExpanded ? 'Restore' : 'Expand'} title={isExpanded ? 'Restore split view' : 'Expand this panel'} onClick={onToggleExpand}>
              {isExpanded ? (<Minimize2 className="w-3.5 h-3.5"/>) : (<Maximize2 className="w-3.5 h-3.5"/>)}
            </ToolbarButton>
          </>)}
        {/* Status at the end of the toolbar rather than in the map's top-right
            corner, which the side command bar can cover */}
        <ToolbarDivider />
        <LocalizationConfidenceIndicator inline/>
        {isRouteActive && routeWaypoints.length > 0 && (<>
            <ToolbarDivider />
            <span className="flex h-6 items-center px-1 text-[11px] font-semibold text-purple-600 dark:text-purple-400" title="Waypoints">
              {isNarrow
                ? `${routeWaypointIndex + 1}/${routeWaypoints.length}`
                : `Waypoints ${routeWaypointIndex + 1}/${routeWaypoints.length}`}
            </span>
          </>)}
      </ViewerToolbar>
      </div>

      {/* Info boxes over the map use FadeOnApproach: they let clicks through
          and fade while the pointer is near, so they never hide or block the
          map under them. */}

      {/* Navigation goal indicator - bottom left */}
      {waypoint && !isNavigating && !isStopping && (<FadeOnApproach className="absolute bottom-3 left-3 z-10 bg-white dark:bg-gray-800 rounded-lg px-3 py-1 shadow-sm border border-gray-300 dark:border-gray-700">
          <span className="text-sm text-gray-700 dark:text-gray-300">{t('mapsPage', 'goalSet')}</span>
        </FadeOnApproach>)}

      {/* Navigation feedback */}
      {(isNavigating || isStopping) && !isRouteActive && (<FadeOnApproach className="absolute bottom-3 left-3 z-10 bg-white dark:bg-gray-800 rounded-lg px-3 py-2 shadow-sm border border-gray-300 dark:border-gray-700 max-w-xs">
          <div className="text-xs text-gray-700 dark:text-gray-300 space-y-1">
            {isStopping ? (<div className="flex items-center gap-2 text-orange-500">
                <div className="w-3 h-3 border-2 border-orange-500 border-t-transparent rounded-full animate-spin"/>
                <span>Stopping navigation...</span>
              </div>) : (<>
                <div>Navigating to destination...</div>
                {navigationError && (<div className="text-red-500">{navigationError}</div>)}
              </>)}
          </div>
        </FadeOnApproach>)}

      {/* Canvas container */}
      <div ref={containerRef} className="w-full h-full relative" style={{
            cursor: (isDraggingHome || isSetHomeMode) ? 'crosshair' : (isDraggingWaypoint || isWaypointMode) ? 'crosshair' : (viewState.isDragging ? 'grabbing' : 'grab'),
            userSelect: 'none'
        }} onMouseDown={handleMouseDown} onMouseMove={handleMouseMove} onMouseUp={handleMouseUp} onMouseLeave={handleMouseUp} onWheel={handleWheel} onTouchStart={handleTouchStart} onTouchMove={handleTouchMove} onTouchEnd={handleTouchEnd}>
        <canvas ref={canvasRef} className="absolute inset-0" style={{ imageRendering: 'pixelated' }}/>
      </div>

      {/* Loading indicator */}
      {isLoading && (<div className="absolute inset-0 flex items-center justify-center bg-black bg-opacity-50">
          <div className="text-center">
            <div className="w-8 h-8 border-4 border-gray-300 border-t-white rounded-full animate-spin mb-2"></div>
            <p className="text-sm text-white">Loading map...</p>
          </div>
        </div>)}

      {/* Error message */}
      {error && (<div className="absolute inset-0 flex items-center justify-center">
          <div className="text-center text-red-500">
            <MapIcon className="w-12 h-12 mx-auto mb-2"/>
            <p className="text-sm">{error}</p>
            <button onClick={retry} className="mt-3 px-4 py-2 bg-blue-500 hover:bg-blue-600 text-white rounded-lg transition-colors text-sm font-medium">
              Refresh map
            </button>
          </div>
        </div>)}

      {/* Legend */}
      {occupancyGrid && (<FadeOnApproach className={`absolute ${legendClassName} bg-white dark:bg-gray-800 bg-opacity-90 dark:bg-opacity-90 rounded-lg p-2 text-xs`}>
          <div className="flex items-center gap-2 mb-1">
            <MapPin className="w-3 h-3 text-purple-500"/>
            <span className="text-gray-700 dark:text-gray-300">{t('mapsPage', 'legendRobot')}</span>
          </div>
          {(isWaypointMode || waypoint) && (<div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-3 bg-blue-500 rounded-full"></div>
              <span className="text-gray-700 dark:text-gray-300">{t('mapsPage', 'legendGoal')}</span>
            </div>)}
          {isRouteActive && routeWaypoints.length > 0 && (<div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-3 bg-purple-500 rounded-full"></div>
              <span className="text-gray-700 dark:text-gray-300">{t('nav', 'waypoints')}</span>
            </div>)}
          {showNavPlan && (<div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-0.5 bg-green-500"></div>
              <span className="text-gray-700 dark:text-gray-300">{t('mapsPage', 'legendPlan')}</span>
            </div>)}
          {showLocalCostmap && (<div className="flex items-center gap-2">
              <div className="w-3 h-3 rounded-sm" style={{ background: 'linear-gradient(to right, #22c55e, #facc15, #f97316, #dc2626)' }}></div>
              <span className="text-gray-700 dark:text-gray-300">Costmap</span>
            </div>)}
        </FadeOnApproach>)}

      {/* Instructions */}
      {isWaypointMode && (<FadeOnApproach className="absolute top-14 left-3 z-10 bg-white dark:bg-gray-800 rounded-lg px-3 py-2 shadow-sm border border-gray-300 dark:border-gray-700">
          <p className="text-xs text-gray-700 dark:text-gray-300">
            Click to set navigation goal • Drag to set orientation • ESC to cancel
          </p>
        </FadeOnApproach>)}
      {isSetHomeMode && (<FadeOnApproach className="absolute top-14 left-3 z-10 bg-white dark:bg-gray-800 rounded-lg px-3 py-2 shadow-sm border border-gray-300 dark:border-gray-700">
          <p className="text-xs text-gray-700 dark:text-gray-300">
            Click to set home position • Drag to set orientation • ESC to cancel
          </p>
        </FadeOnApproach>)}
    </div>);
}
const MapViewNav2 = memo(MapViewNav2Impl);
export default MapViewNav2;
