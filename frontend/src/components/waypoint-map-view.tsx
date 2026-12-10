'use client';

import React, { useEffect, useRef, useState, useCallback } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { MapPin, Map as MapIcon, ZoomIn, ZoomOut, RotateCcw, Navigation, Square, Trash2, Play, Route, X, RefreshCw, Layers } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import useOccupancyGrid from '@/hooks/ros/useOccupancyGrid';
import useMapPose from '@/hooks/ros/useMapPose';
import useFollowWaypoints from '@/hooks/ros/useFollowWaypoints';
import useLocalCostmapLayer, { localCostmapMapOrigin } from '@/hooks/ros/useLocalCostmapLayer';
import useRosNavPlan from '@/hooks/ros/useRosNavPlan';
import { smoothExtension, PathPoint } from '@/utils/pathGeometry';
import { useActiveCommand, useCommandScreen } from '@/contexts/ActiveCommandContext';

// Screen the route player registers as the origin of its routes. It counts as
// open only while it shows a running route, which the page restores from the
// active command when reopened; otherwise the command bar offers the cancel.
export const ROUTE_COMMAND_ORIGIN = 'waypoints-page-route';

interface WaypointMapViewProps {
  className?: string;
  onWaypointsChange?: (waypoints: Waypoint[]) => void;
  activeRouteId?: string | null;
  /** Name of the active route, shown by the command bar's cancel button */
  activeRouteName?: string;
  onNavigationComplete?: () => void;
  initialWaypoints?: Waypoint[];
  showNavPlan?: boolean;
  /** When set, the side controls get a button that toggles the planned-path overlay. */
  onToggleNavPlan?: () => void;
  /** Local costmap overlay. Left unset, the map keeps its own on/off state. */
  showLocalCostmap?: boolean;
  onToggleLocalCostmap?: () => void;
  // Place mode props
  isPlaceAddMode?: boolean;
  onPlacePositionSet?: (position: { x: number; y: number; theta: number }) => void;
  places?: Array<{ id: string; x: number; y: number; theta: number; name: string }>;
  navigatingToPlaceId?: string | null;
  // Path mode props (drawn lines followed literally via Nav2 /follow_path)
  /** Active drawing tool, or null when not drawing. */
  pathTool?: PathTool | null;
  /**
   * Points to append to the path being drawn, in map-frame metres, excluding
   * the point they extend from. Freehand strokes arrive raw and want thinning;
   * line and curve strokes are already deliberate.
   */
  onPathStroke?: (points: PathPoint[], tool: PathTool) => void;
  /** The path being drawn so far, across however many strokes. */
  draftPathPoints?: PathPoint[];
  paths?: Array<{ id: string; name: string; points: Array<{ x: number; y: number }> }>;
  selectedPathId?: string | null;
  followingPathId?: string | null;
  // Layer visibility. The three kinds of overlay pile up on the same map, so
  // the caller shows the one being worked on and hides the rest.
  showWaypoints?: boolean;
  showPlaces?: boolean;
  showPaths?: boolean;
}

interface ViewState {
  scale: number;
  translateX: number;
  translateY: number;
  isDragging: boolean;
  dragStartX: number;
  dragStartY: number;
}

interface Waypoint {
  id: string;
  x: number;
  y: number;
  theta: number;
  order: number;
}

/**
 * How a click or drag on the map extends the path being drawn.
 *  - freehand: drag to trace the line by hand
 *  - line:     click to add a straight segment to that point
 *  - curve:    click to add a segment that leaves along the path's own heading
 * Line and curve leave dragging free to pan the map.
 */
export type PathTool = 'freehand' | 'line' | 'curve';

// How far the pointer may travel between press and release and still count as
// a click rather than a pan.
const CLICK_SLOP_PX = 5;

// Minimum mouse travel, in metres, between two samples of a drawn path.
// Anything finer is hand tremor at map resolution, and it is thrown away by
// the simplification pass anyway.
const PATH_SAMPLE_DISTANCE_M = 0.03;

// Shortest line worth keeping -- guards against a stray click registering as a
// path of two points a centimetre apart.
const MIN_PATH_LENGTH_M = 0.2;

export default function WaypointMapView({
  className = '',
  onWaypointsChange,
  activeRouteId,
  activeRouteName,
  onNavigationComplete,
  initialWaypoints = [],
  showNavPlan = false,
  onToggleNavPlan,
  showLocalCostmap: showLocalCostmapProp,
  onToggleLocalCostmap,
  isPlaceAddMode = false,
  onPlacePositionSet,
  places = [],
  navigatingToPlaceId = null,
  pathTool = null,
  onPathStroke,
  draftPathPoints = [],
  paths = [],
  selectedPathId = null,
  followingPathId = null,
  showWaypoints = true,
  showPlaces = true,
  showPaths = true
}: WaypointMapViewProps) {
  const { connection } = useRobotConnection();
  const { t } = useLanguage();
  const { dispatch: notificationDispatch } = useNotifications();
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const containerRef = useRef<HTMLDivElement>(null);
  const animationFrameRef = useRef<number | undefined>(undefined);
  const mapTopic = '/map';
  const { occupancyGrid, isLoading, error, retry } = useOccupancyGrid({ topicName: mapTopic });
  
  // Get robot position in map frame
  const robotPose = useMapPose();
  
  // Get navigation plan
  const { navPlan } = useRosNavPlan('/plan');

  // Local costmap for obstacle visualization, in RViz2's costmap colors
  const [ownShowLocalCostmap, setOwnShowLocalCostmap] = useState(false);
  const showLocalCostmap = showLocalCostmapProp ?? ownShowLocalCostmap;
  const toggleLocalCostmap = onToggleLocalCostmap ?? (() => setOwnShowLocalCostmap(v => !v));
  const localCostmapLayer = useLocalCostmapLayer(showLocalCostmap);

  // Nav2 FollowWaypoints action - proper waypoint following
  const {
    startNavigation: startFollowWaypoints,
    cancelNavigation: cancelFollowWaypoints,
    status: navigationStatus,
    progress: navigationProgress,
    error: navigationError,
    isConnected: nav2Connected,
    isActionServerAvailable,
  } = useFollowWaypoints();

  useCommandScreen(ROUTE_COMMAND_ORIGIN, !!activeRouteId);

  // The hook's status starts over when the page is reopened; the active command
  // still knows the route the robot is running
  const { isOwnedBy } = useActiveCommand();
  const ownsRoute = isOwnedBy(ROUTE_COMMAND_ORIGIN);

  // Derived states for UI logic
  // With the new FollowWaypoints action, Nav2 handles all sequencing server-side
  // so we only need to check for 'navigating' status
  const isNav2Navigating = navigationStatus === 'navigating';
  const nav2CurrentIndex = navigationProgress.currentWaypointIndex;
  
  // Waypoint management - Initialize with initialWaypoints
  const [waypoints, setWaypoints] = useState<Waypoint[]>(initialWaypoints);
  const [waypointReachedStatus, setWaypointReachedStatus] = useState<Record<string, boolean>>({});
  const [isEditMode, setIsEditMode] = useState(false); // Start in view mode by default
  const [isDraggingWaypoint, setIsDraggingWaypoint] = useState<string | null>(null);
  const [tempWaypoint, setTempWaypoint] = useState<Waypoint | null>(null);
  const [selectedWaypointId, setSelectedWaypointId] = useState<string | null>(null);
  const [isSettingDirection, setIsSettingDirection] = useState(false);
  const [hasCompletedNavigation, setHasCompletedNavigation] = useState(false);

  // Place adding state
  const [tempPlaceMarker, setTempPlaceMarker] = useState<{ x: number; y: number; theta: number } | null>(null);
  const [isSettingPlaceDirection, setIsSettingPlaceDirection] = useState(false);

  // Path drawing state. The in-progress stroke lives in a ref, not state: it
  // grows by a point every few pixels of mouse travel, and the render loop
  // already redraws every frame, so re-rendering React for each sample would
  // cost a lot and show nothing extra. The same goes for the pointer position
  // behind the line and curve preview.
  const drawingPointsRef = useRef<PathPoint[]>([]);
  const [isDrawingPath, setIsDrawingPath] = useState(false);
  const pointerWorldRef = useRef<PathPoint | null>(null);
  // Where the pointer went down, to tell a click apart from a pan
  const clickCandidateRef = useRef<{ x: number; y: number } | null>(null);
  // Read inside the render loop, which is not re-created per prop change
  const draftPathRef = useRef<PathPoint[]>(draftPathPoints);
  useEffect(() => {
    draftPathRef.current = draftPathPoints;
  }, [draftPathPoints]);

  // Route navigation was started for, so other state changes don't send it
  // again. Kept per route: another route can be started over a running one.
  const startedRouteIdRef = useRef<string | null>(null);
  const prevActiveRouteIdRef = useRef(activeRouteId);

  const [viewState, setViewState] = useState<ViewState>({
    scale: 1,
    translateX: 0,
    translateY: 0,
    isDragging: false,
    dragStartX: 0,
    dragStartY: 0
  });

  // Store robot pose in a ref to access in render loop without causing re-creation
  const robotPoseRef = useRef(robotPose);
  useEffect(() => {
    robotPoseRef.current = robotPose;
  }, [robotPose]);

  // Update waypoints when activeRouteId changes (route starts)
  useEffect(() => {
    if (activeRouteId && initialWaypoints.length > 0) {
      console.log('Route activated, loading waypoints from database:', initialWaypoints);
      setWaypoints(initialWaypoints);
      // Reset the user modified flag when loading from database
      hasUserModifiedWaypoints.current = false;
    }
  }, [activeRouteId]); // Only depend on activeRouteId to avoid loops

  // Navigation functions
  const startNavigation = useCallback(async () => {
    if (waypoints.length === 0) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          title: 'Navigation Error',
          message: 'No waypoints defined. Please add waypoints first.',
          type: 'error'
        }
      });
      return;
    }

    if (!isActionServerAvailable) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          title: 'Navigation Error',
          message: 'Nav2 FollowWaypoints action server not available. Ensure Nav2 is running on the robot.',
          type: 'error'
        }
      });
      return;
    }

    // Reset all waypoints reached status and completion flag
    setWaypointReachedStatus({});
    setHasCompletedNavigation(false);

    // Convert waypoints to Nav2 format (without id and order)
    const nav2Waypoints = waypoints.map(wp => ({
      x: wp.x,
      y: wp.y,
      theta: wp.theta
    }));

    // Start navigation using FollowWaypoints action
    console.log('Starting FollowWaypoints navigation with waypoints:', nav2Waypoints);
    const success = startFollowWaypoints(nav2Waypoints, {
      stopOnFailure: false, // Continue to next waypoint if one fails
    }, {
      origin: ROUTE_COMMAND_ORIGIN,
      id: activeRouteId ?? undefined,
      label: activeRouteName,
    });

    if (!success) {
      console.error('Failed to start navigation:', navigationError);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          title: 'Navigation Failed',
          message: navigationError?.message || 'Failed to start navigation. Check robot connection and Nav2 status.',
          type: 'error'
        }
      });
    } else {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          title: 'Navigation Started',
          message: `Navigating through ${waypoints.length} waypoints`,
          type: 'success'
        }
      });
    }
  }, [waypoints, isActionServerAvailable, startFollowWaypoints, navigationError, notificationDispatch, activeRouteId, activeRouteName]);

  const stopNavigation = useCallback(() => {
    try {
      const success = cancelFollowWaypoints();
      if (success) {
        console.log('Navigation cancelled successfully');
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            title: 'Navigation Cancelled',
            message: 'Waypoint route navigation has been stopped',
            type: 'info'
          }
        });
      } else {
        console.error('Failed to cancel navigation');
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            title: 'Cancel Failed',
            message: 'Failed to cancel navigation. Please check robot connection.',
            type: 'error'
          }
        });
      }
    } catch (error) {
      console.error('Error cancelling navigation:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          title: 'Cancel Error',
          message: 'An error occurred while cancelling navigation',
          type: 'error'
        }
      });
    }
  }, [cancelFollowWaypoints, notificationDispatch]);

  // Notify parent of waypoint changes when they are modified by user actions
  // Use a ref to store previous waypoints to detect real changes
  const prevWaypointsRef = useRef<Waypoint[]>(initialWaypoints);
  const hasUserModifiedWaypoints = useRef(false);
  
  useEffect(() => {
    // Check if waypoints have actually changed (not just reference)
    const waypointsChanged = JSON.stringify(prevWaypointsRef.current) !== JSON.stringify(waypoints);
    
    if (waypointsChanged && hasUserModifiedWaypoints.current && onWaypointsChange) {
      console.log('Waypoints changed, notifying parent:', waypoints);
      onWaypointsChange(waypoints);
      prevWaypointsRef.current = waypoints;
    }
  }, [waypoints, onWaypointsChange]);

  // Handle route activation/deactivation
  // Uses startedRouteIdRef to prevent re-triggering navigation when status changes
  useEffect(() => {
    const wasActive = !!prevActiveRouteIdRef.current;
    prevActiveRouteIdRef.current = activeRouteId;

    console.log('Route activation effect:', {
      activeRouteId: !!activeRouteId,
      waypointsLength: waypoints.length,
      startedRouteId: startedRouteIdRef.current,
      hasCompletedNavigation,
      navigationStatus
    });

    if (activeRouteId && waypoints.length > 0 && startedRouteIdRef.current !== activeRouteId && !hasCompletedNavigation) {
      startedRouteIdRef.current = activeRouteId;
      // Already running: sent before the page was reopened, or shown again
      // after another route was selected. Sending it again would restart it.
      if (isOwnedBy(ROUTE_COMMAND_ORIGIN, activeRouteId)) return;
      console.log('Starting navigation from route activation effect');
      startNavigation();
    } else if (!activeRouteId) {
      // Reset flags when route is deactivated
      startedRouteIdRef.current = null;
      setHasCompletedNavigation(false);
      // The page's Stop. A route restored from the active command left the
      // hook idle, so its ownership counts too.
      if (isNav2Navigating || (wasActive && ownsRoute)) {
        stopNavigation();
      }
    }
  }, [activeRouteId, waypoints.length, hasCompletedNavigation, navigationStatus, isNav2Navigating, ownsRoute, isOwnedBy, startNavigation, stopNavigation]);

  // Track previous waypoint index to detect progress
  const prevWaypointIndexRef = useRef<number>(0);

  // Update waypoint reached status based on navigation progress feedback
  useEffect(() => {
    if (isNav2Navigating && nav2CurrentIndex >= 0) {
      // Update the reached status based on current waypoint index
      // Waypoints before current index are considered reached
      const newStatus: Record<string, boolean> = {};
      waypoints.forEach((wp, index) => {
        // Mark as reached if we're past this waypoint and it wasn't missed
        const isMissed = navigationProgress.missedWaypoints.includes(index);
        newStatus[wp.id] = index < nav2CurrentIndex && !isMissed;
      });
      setWaypointReachedStatus(newStatus);

      // Show progress notification when we advance to a new waypoint
      if (nav2CurrentIndex > prevWaypointIndexRef.current && nav2CurrentIndex > 0) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            title: 'Navigation Progress',
            message: `Navigating to waypoint ${nav2CurrentIndex + 1} of ${waypoints.length}`,
            type: 'info'
          }
        });
      }
      prevWaypointIndexRef.current = nav2CurrentIndex;
    }
  }, [nav2CurrentIndex, isNav2Navigating, waypoints, navigationProgress.missedWaypoints, notificationDispatch]);

  // Track previous navigation status to avoid duplicate handling
  const prevNavigationStatusRef = useRef<string>(navigationStatus);

  // Handle navigation status changes (completed, failed, cancelled)
  useEffect(() => {
    // Only handle status changes, not repeated same-status triggers
    if (navigationStatus === prevNavigationStatusRef.current) {
      return;
    }

    console.log('Navigation status changed:', prevNavigationStatusRef.current, '->', navigationStatus);
    prevNavigationStatusRef.current = navigationStatus;

    if (navigationStatus === 'completed') {
      console.log('Navigation completed');
      setHasCompletedNavigation(true);
      // Reset started flag so a new route can be started
      startedRouteIdRef.current = null;

      // Mark all waypoints as reached (except missed ones)
      const newStatus: Record<string, boolean> = {};
      waypoints.forEach((wp, index) => {
        const isMissed = navigationProgress.missedWaypoints.includes(index);
        newStatus[wp.id] = !isMissed;
      });
      setWaypointReachedStatus(newStatus);

      // Show appropriate completion message
      if (navigationProgress.missedWaypoints.length > 0) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            title: 'Navigation Complete',
            message: `Completed with ${navigationProgress.missedWaypoints.length} missed waypoint(s)`,
            type: 'warning'
          }
        });
      } else {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            title: 'Navigation Complete',
            message: 'Successfully reached all waypoints!',
            type: 'success'
          }
        });
      }

      if (onNavigationComplete) {
        onNavigationComplete();
      }
    } else if (navigationStatus === 'failed' && navigationError) {
      console.error('Navigation failed:', navigationError);
      // Reset started flag so navigation can be retried
      startedRouteIdRef.current = null;
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          title: 'Navigation Failed',
          message: navigationError.message,
          type: 'error'
        }
      });
    } else if (navigationStatus === 'cancelled') {
      console.log('Navigation cancelled');
      // The started flag stays: resetting it while the route is still active
      // would send the route again. The page clears the route on a cancel.
      prevWaypointIndexRef.current = 0;
    }
  }, [navigationStatus, navigationError, waypoints, navigationProgress.missedWaypoints, onNavigationComplete, notificationDispatch]);

  const renderMap = useCallback(() => {
    if (!canvasRef.current || !occupancyGrid || !containerRef.current) return;

    const canvas = canvasRef.current;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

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
    ctx.scale(viewState.scale, viewState.scale);

    // Calculate map dimensions in pixels
    const mapWidth = occupancyGrid.info.width;
    const mapHeight = occupancyGrid.info.height;
    const resolution = occupancyGrid.info.resolution;

    // Draw map centered
    const mapOffsetX = -mapWidth / 2;
    const mapOffsetY = -mapHeight / 2;

    // Create image data for the map
    const imageData = ctx.createImageData(mapWidth, mapHeight);
    const data = imageData.data;

    // Convert occupancy grid to image
    for (let y = 0; y < mapHeight; y++) {
      for (let x = 0; x < mapWidth; x++) {
        const srcIdx = y * mapWidth + x;
        // Flip Y axis for correct orientation
        const dstIdx = ((mapHeight - 1 - y) * mapWidth + x) * 4;
        
        const value = occupancyGrid.data[srcIdx];
        let r, g, b;
        
        if (value === -1) {
          // Unknown - dark gray
          r = g = b = 100;
        } else if (value > 50) {
          // Occupied - black
          r = g = b = 0;
        } else {
          // Free - white
          r = g = b = 255;
        }
        
        data[dstIdx] = r;
        data[dstIdx + 1] = g;
        data[dstIdx + 2] = b;
        data[dstIdx + 3] = 255;
      }
    }

    // Create a temporary canvas for the map image
    const tempCanvas = document.createElement('canvas');
    tempCanvas.width = mapWidth;
    tempCanvas.height = mapHeight;
    const tempCtx = tempCanvas.getContext('2d');
    if (tempCtx) {
      tempCtx.putImageData(imageData, 0, 0);

      // Draw the map image
      ctx.imageSmoothingEnabled = false; // Crisp pixels when zoomed
      ctx.drawImage(tempCanvas, mapOffsetX, mapOffsetY);
    }

    // Draw local costmap overlay if enabled
    if (showLocalCostmap && localCostmapLayer && occupancyGrid.info.origin) {
      const { costmap, bitmap } = localCostmapLayer;
      const origin = localCostmapMapOrigin(costmap, robotPoseRef.current);
      // Scale factor if costmap resolution differs from base map
      const scaleFactor = costmap.info.resolution / resolution;
      const pixelX = (origin.x - occupancyGrid.info.origin.position.x) / resolution;
      const pixelY = (origin.y - occupancyGrid.info.origin.position.y) / resolution;

      ctx.drawImage(
        bitmap,
        mapOffsetX + pixelX,
        mapOffsetY + (mapHeight - pixelY - costmap.info.height * scaleFactor),
        costmap.info.width * scaleFactor,
        costmap.info.height * scaleFactor
      );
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
        } else {
          ctx.lineTo(x, y);
        }
      }
      ctx.stroke();
      
      // Draw small circles at each pose for visibility
      ctx.fillStyle = '#22c55e';
      for (const poseStamped of navPlan.poses) {
        const pose = poseStamped.pose.position;
        const x = mapOffsetX + (pose.x - occupancyGrid.info.origin.position.x) / resolution;
        const y = mapOffsetY + (mapHeight - (pose.y - occupancyGrid.info.origin.position.y) / resolution);
        
        ctx.beginPath();
        ctx.arc(x, y, 2 / viewState.scale, 0, Math.PI * 2);
        ctx.fill();
      }
      
      ctx.globalAlpha = 1;
    }

    // Draw saved paths and the line currently being drawn.
    //
    // Drawn under the waypoints and places so those markers stay readable when
    // a path runs past them.
    if (showPaths && occupancyGrid.info.origin) {
      const originX = occupancyGrid.info.origin.position.x;
      const originY = occupancyGrid.info.origin.position.y;

      const toCanvas = (point: { x: number; y: number }) => ({
        x: mapOffsetX + (point.x - originX) / resolution,
        y: mapOffsetY + (mapHeight - (point.y - originY) / resolution)
      });

      const strokePolyline = (points: Array<{ x: number; y: number }>) => {
        if (points.length < 2) return;
        ctx.beginPath();
        points.forEach((point, index) => {
          const { x, y } = toCanvas(point);
          if (index === 0) {
            ctx.moveTo(x, y);
          } else {
            ctx.lineTo(x, y);
          }
        });
        ctx.stroke();
      };

      // Arrowhead at the end of the line, showing which way the robot drives.
      const drawEndArrow = (points: Array<{ x: number; y: number }>, color: string) => {
        if (points.length < 2) return;
        const end = toCanvas(points[points.length - 1]);
        const before = toCanvas(points[points.length - 2]);
        const angle = Math.atan2(end.y - before.y, end.x - before.x);
        const size = 10 / viewState.scale;

        ctx.save();
        ctx.translate(end.x, end.y);
        ctx.rotate(angle);
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.moveTo(size, 0);
        ctx.lineTo(-size * 0.6, -size * 0.6);
        ctx.lineTo(-size * 0.6, size * 0.6);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      };

      const drawStartDot = (points: Array<{ x: number; y: number }>, color: string) => {
        const start = toCanvas(points[0]);
        ctx.fillStyle = color;
        ctx.strokeStyle = 'white';
        ctx.lineWidth = 2 / viewState.scale;
        ctx.beginPath();
        ctx.arc(start.x, start.y, 6 / viewState.scale, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      };

      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';

      paths.forEach((path) => {
        if (path.points.length < 2) return;

        const isFollowing = path.id === followingPathId;
        const isSelected = path.id === selectedPathId;
        const color = isFollowing ? '#f59e0b' : (isSelected ? '#22d3ee' : '#06b6d4');

        // Pulse the path the robot is actually driving.
        ctx.globalAlpha = isFollowing
          ? Math.sin(Date.now() * 0.006) * 0.2 + 0.8
          : (isSelected ? 0.95 : 0.5);
        ctx.strokeStyle = color;
        ctx.lineWidth = (isFollowing ? 4.5 : (isSelected ? 4 : 2.5)) / viewState.scale;

        strokePolyline(path.points);

        if (isSelected || isFollowing) {
          drawStartDot(path.points, color);
          drawEndArrow(path.points, color);
        }

        ctx.globalAlpha = 1;
      });

      // The path being drawn: what has been committed so far, the stroke
      // under the cursor right now, and where the next click would land.
      const draft = draftPathRef.current;
      const liveStroke = drawingPointsRef.current;

      ctx.strokeStyle = '#ec4899';
      ctx.lineWidth = 3 / viewState.scale;
      ctx.globalAlpha = 0.9;

      if (draft.length > 1) {
        strokePolyline(draft);
      }

      // Joined to the draft's end, since that is where it will attach
      if (liveStroke.length > 0) {
        const joined = draft.length > 0 ? [draft[draft.length - 1], ...liveStroke] : liveStroke;
        strokePolyline(joined);
      }

      if (draft.length > 0) {
        drawStartDot(draft, '#ec4899');
        const drawnSoFar = liveStroke.length > 0 ? [...draft, ...liveStroke] : draft;
        drawEndArrow(drawnSoFar, '#ec4899');
      } else if (liveStroke.length > 1) {
        drawStartDot(liveStroke, '#ec4899');
      }

      ctx.globalAlpha = 1;

      // Where the next click would take the path, for the tools that place
      // points one click at a time
      const cursor = pointerWorldRef.current;
      if (cursor && !isDrawingPath && (pathTool === 'line' || pathTool === 'curve') && draft.length > 0) {
        const extension = pathTool === 'curve'
          ? smoothExtension(draft, cursor)
          : [cursor];

        ctx.strokeStyle = '#f9a8d4';
        ctx.lineWidth = 2 / viewState.scale;
        ctx.globalAlpha = 0.85;
        ctx.setLineDash([6 / viewState.scale, 4 / viewState.scale]);
        strokePolyline([draft[draft.length - 1], ...extension]);
        ctx.setLineDash([]);

        ctx.beginPath();
        ctx.arc(toCanvas(cursor).x, toCanvas(cursor).y, 4 / viewState.scale, 0, Math.PI * 2);
        ctx.stroke();
        ctx.globalAlpha = 1;
      }
    }

    // Draw waypoint paths
    if (showWaypoints && waypoints.length > 1) {
      ctx.strokeStyle = isNav2Navigating ? '#f59e0b' : '#3b82f6';
      ctx.lineWidth = 3 / viewState.scale;
      ctx.setLineDash([5 / viewState.scale, 5 / viewState.scale]);
      ctx.globalAlpha = 0.6;
      
      ctx.beginPath();
      for (let i = 0; i < waypoints.length - 1; i++) {
        const wp1 = waypoints[i];
        const wp2 = waypoints[i + 1];
        
        // Convert to canvas coordinates
        const x1 = mapOffsetX + (wp1.x - occupancyGrid.info.origin.position.x) / resolution;
        const y1 = mapOffsetY + (mapHeight - (wp1.y - occupancyGrid.info.origin.position.y) / resolution);
        const x2 = mapOffsetX + (wp2.x - occupancyGrid.info.origin.position.x) / resolution;
        const y2 = mapOffsetY + (mapHeight - (wp2.y - occupancyGrid.info.origin.position.y) / resolution);
        
        if (i === 0) {
          ctx.moveTo(x1, y1);
        }
        ctx.lineTo(x2, y2);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1;
    }

    // Draw waypoints
    (showWaypoints ? waypoints : []).forEach((waypoint, index) => {
      if (occupancyGrid.info.origin) {
        // Convert waypoint world position to canvas coordinates
        const wpMapX = (waypoint.x - occupancyGrid.info.origin.position.x) / resolution;
        const wpMapY = (waypoint.y - occupancyGrid.info.origin.position.y) / resolution;
        const wpCanvasX = mapOffsetX + wpMapX;
        const wpCanvasY = mapOffsetY + (mapHeight - wpMapY);

        ctx.save();
        ctx.translate(wpCanvasX, wpCanvasY);

        // Waypoint marker size
        const wpSize = 12 / viewState.scale;
        const isActive = isNav2Navigating && index === nav2CurrentIndex;
        const isReached = waypointReachedStatus[waypoint.id] || false;
        const isSelected = waypoint.id === selectedWaypointId;
        
        // Draw waypoint circle
        ctx.fillStyle = isReached ? '#10b981' : (isActive ? '#f59e0b' : '#3b82f6');
        ctx.strokeStyle = isSelected ? '#8b5cf6' : 'white';
        ctx.lineWidth = isSelected ? 3 / viewState.scale : 2 / viewState.scale;
        
        // Pulsing effect for active waypoint
        if (isActive) {
          const pulse = Math.sin(Date.now() * 0.006) * 0.2 + 0.8;
          ctx.globalAlpha = pulse;
        }
        
        ctx.beginPath();
        ctx.arc(0, 0, wpSize, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.globalAlpha = 1;
        
        // Draw waypoint number
        ctx.fillStyle = 'white';
        ctx.font = `bold ${10 / viewState.scale}px sans-serif`;
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText((index + 1).toString(), 0, 0);
        
        // Draw direction indicator
        ctx.rotate(-waypoint.theta);
        ctx.strokeStyle = ctx.fillStyle = isReached ? '#10b981' : (isActive ? '#f59e0b' : '#3b82f6');
        ctx.lineWidth = 2 / viewState.scale;
        ctx.beginPath();
        ctx.moveTo(wpSize, 0);
        ctx.lineTo(wpSize * 2, 0);
        ctx.stroke();
        
        // Arrow head
        ctx.beginPath();
        ctx.moveTo(wpSize * 2, 0);
        ctx.lineTo(wpSize * 1.6, -wpSize * 0.3);
        ctx.lineTo(wpSize * 1.6, wpSize * 0.3);
        ctx.closePath();
        ctx.fill();

        ctx.restore();
      }
    });

    // Draw temporary waypoint while adding
    if (showWaypoints && tempWaypoint && occupancyGrid.info.origin) {
      const twMapX = (tempWaypoint.x - occupancyGrid.info.origin.position.x) / resolution;
      const twMapY = (tempWaypoint.y - occupancyGrid.info.origin.position.y) / resolution;
      const twCanvasX = mapOffsetX + twMapX;
      const twCanvasY = mapOffsetY + (mapHeight - twMapY);

      ctx.save();
      ctx.translate(twCanvasX, twCanvasY);

      const twSize = 12 / viewState.scale;
      ctx.fillStyle = 'rgba(59, 130, 246, 0.5)';
      ctx.strokeStyle = '#3b82f6';
      ctx.lineWidth = 2 / viewState.scale;
      ctx.setLineDash([2 / viewState.scale, 2 / viewState.scale]);

      ctx.beginPath();
      ctx.arc(0, 0, twSize, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      // Direction indicator
      ctx.rotate(-tempWaypoint.theta);
      ctx.beginPath();
      ctx.moveTo(twSize, 0);
      ctx.lineTo(twSize * 2.5, 0);
      ctx.stroke();

      ctx.restore();
    }

    // Draw saved places (star-shaped markers)
    (showPlaces ? places : []).forEach((place) => {
      if (occupancyGrid.info.origin) {
        const placeMapX = (place.x - occupancyGrid.info.origin.position.x) / resolution;
        const placeMapY = (place.y - occupancyGrid.info.origin.position.y) / resolution;
        const placeCanvasX = mapOffsetX + placeMapX;
        const placeCanvasY = mapOffsetY + (mapHeight - placeMapY);

        ctx.save();
        ctx.translate(placeCanvasX, placeCanvasY);

        const placeSize = 14 / viewState.scale;
        const isNavigating = place.id === navigatingToPlaceId;

        // Draw shadow for better visibility
        ctx.fillStyle = 'rgba(0, 0, 0, 0.4)';
        ctx.beginPath();
        for (let i = 0; i < 10; i++) {
          const angle = (i * Math.PI) / 5 - Math.PI / 2;
          const radius = i % 2 === 0 ? placeSize : placeSize / 2;
          const x = Math.cos(angle) * radius + 2 / viewState.scale;
          const y = Math.sin(angle) * radius + 2 / viewState.scale;
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.closePath();
        ctx.fill();

        // Draw dark outline for contrast
        ctx.fillStyle = '#1f2937'; // dark gray outline
        ctx.beginPath();
        for (let i = 0; i < 10; i++) {
          const angle = (i * Math.PI) / 5 - Math.PI / 2;
          const radius = i % 2 === 0 ? placeSize * 1.15 : placeSize / 2 * 1.15;
          const x = Math.cos(angle) * radius;
          const y = Math.sin(angle) * radius;
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.closePath();
        ctx.fill();

        // Draw star shape with more vibrant colors
        ctx.fillStyle = isNavigating ? '#16a34a' : '#d97706'; // Deeper green/amber for better visibility
        ctx.strokeStyle = '#fef3c7'; // warm cream stroke
        ctx.lineWidth = 2 / viewState.scale;

        ctx.beginPath();
        for (let i = 0; i < 10; i++) {
          const angle = (i * Math.PI) / 5 - Math.PI / 2;
          const radius = i % 2 === 0 ? placeSize : placeSize / 2;
          const x = Math.cos(angle) * radius;
          const y = Math.sin(angle) * radius;
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        // Pulsing effect for navigating place
        if (isNavigating) {
          const pulse = Math.sin(Date.now() * 0.006) * 0.2 + 0.8;
          ctx.globalAlpha = pulse;
          ctx.beginPath();
          ctx.arc(0, 0, placeSize * 1.5, 0, Math.PI * 2);
          ctx.strokeStyle = '#16a34a';
          ctx.lineWidth = 3 / viewState.scale;
          ctx.stroke();
          ctx.globalAlpha = 1;
        }

        // Direction indicator with dark outline for visibility
        ctx.rotate(-place.theta);

        // Draw outline for direction line
        ctx.strokeStyle = '#1f2937';
        ctx.lineWidth = 4 / viewState.scale;
        ctx.beginPath();
        ctx.moveTo(placeSize, 0);
        ctx.lineTo(placeSize * 1.8, 0);
        ctx.stroke();

        // Draw direction line
        ctx.strokeStyle = isNavigating ? '#16a34a' : '#d97706';
        ctx.lineWidth = 2.5 / viewState.scale;
        ctx.beginPath();
        ctx.moveTo(placeSize, 0);
        ctx.lineTo(placeSize * 1.8, 0);
        ctx.stroke();

        // Arrow head with outline
        ctx.fillStyle = '#1f2937';
        ctx.beginPath();
        ctx.moveTo(placeSize * 1.9, 0);
        ctx.lineTo(placeSize * 1.45, -placeSize * 0.4);
        ctx.lineTo(placeSize * 1.45, placeSize * 0.4);
        ctx.closePath();
        ctx.fill();

        ctx.fillStyle = isNavigating ? '#16a34a' : '#d97706';
        ctx.beginPath();
        ctx.moveTo(placeSize * 1.8, 0);
        ctx.lineTo(placeSize * 1.5, -placeSize * 0.3);
        ctx.lineTo(placeSize * 1.5, placeSize * 0.3);
        ctx.closePath();
        ctx.fill();

        ctx.restore();
      }
    });

    // Draw temporary place marker while adding
    if (showPlaces && tempPlaceMarker && occupancyGrid.info.origin) {
      const tpMapX = (tempPlaceMarker.x - occupancyGrid.info.origin.position.x) / resolution;
      const tpMapY = (tempPlaceMarker.y - occupancyGrid.info.origin.position.y) / resolution;
      const tpCanvasX = mapOffsetX + tpMapX;
      const tpCanvasY = mapOffsetY + (mapHeight - tpMapY);

      ctx.save();
      ctx.translate(tpCanvasX, tpCanvasY);

      const tpSize = 14 / viewState.scale;

      // Draw dark outline for visibility
      ctx.fillStyle = 'rgba(31, 41, 55, 0.6)';
      ctx.beginPath();
      for (let i = 0; i < 10; i++) {
        const angle = (i * Math.PI) / 5 - Math.PI / 2;
        const radius = i % 2 === 0 ? tpSize * 1.15 : tpSize / 2 * 1.15;
        const x = Math.cos(angle) * radius;
        const y = Math.sin(angle) * radius;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.closePath();
      ctx.fill();

      // Draw star shape
      ctx.fillStyle = 'rgba(217, 119, 6, 0.7)';
      ctx.strokeStyle = '#d97706';
      ctx.lineWidth = 2 / viewState.scale;
      ctx.setLineDash([2 / viewState.scale, 2 / viewState.scale]);

      ctx.beginPath();
      for (let i = 0; i < 10; i++) {
        const angle = (i * Math.PI) / 5 - Math.PI / 2;
        const radius = i % 2 === 0 ? tpSize : tpSize / 2;
        const x = Math.cos(angle) * radius;
        const y = Math.sin(angle) * radius;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Direction indicator
      ctx.setLineDash([]);
      ctx.rotate(-tempPlaceMarker.theta);
      ctx.strokeStyle = '#d97706';
      ctx.lineWidth = 2.5 / viewState.scale;
      ctx.beginPath();
      ctx.moveTo(tpSize, 0);
      ctx.lineTo(tpSize * 2.5, 0);
      ctx.stroke();

      ctx.restore();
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
      ctx.lineTo(robotSize + arrowWidth, -arrowWidth/2);
      ctx.lineTo(robotSize, -arrowWidth/2);
      ctx.lineTo(robotSize, arrowWidth/2);
      ctx.lineTo(robotSize + arrowWidth, arrowWidth/2);
      ctx.lineTo(robotSize + arrowWidth, arrowWidth);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      ctx.restore();
    }

    // Restore context state
    ctx.restore();
  }, [occupancyGrid, viewState, waypoints, tempWaypoint, selectedWaypointId, isNav2Navigating, nav2CurrentIndex, waypointReachedStatus, showNavPlan, navPlan, showLocalCostmap, localCostmapLayer, places, navigatingToPlaceId, tempPlaceMarker, paths, selectedPathId, followingPathId, pathTool, isDrawingPath, showWaypoints, showPlaces, showPaths]);

  // Initial scale calculation when map loads
  useEffect(() => {
    if (!occupancyGrid || !containerRef.current) return;

    const container = containerRef.current;
    const mapWidth = occupancyGrid.info.width;
    const mapHeight = occupancyGrid.info.height;
    
    const scaleX = (container.clientWidth * 0.8) / mapWidth;
    const scaleY = (container.clientHeight * 0.8) / mapHeight;
    const initialScale = Math.min(scaleX, scaleY, 2);

    setViewState(prev => ({
      ...prev,
      scale: initialScale,
      translateX: 0,
      translateY: 0
    }));
  }, [occupancyGrid]);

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

  // Reset place marker when place add mode is exited
  useEffect(() => {
    if (!isPlaceAddMode) {
      setTempPlaceMarker(null);
      setIsSettingPlaceDirection(false);
    }
  }, [isPlaceAddMode]);

  // Drop a half-drawn stroke when the tool changes or drawing ends. The draft
  // itself belongs to the caller and survives.
  useEffect(() => {
    drawingPointsRef.current = [];
    clickCandidateRef.current = null;
    pointerWorldRef.current = null;
    setIsDrawingPath(false);
  }, [pathTool]);

  // Handle keyboard shortcuts
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        // Cancel current operation
        setIsSettingDirection(false);
        setTempWaypoint(null);
        setIsDraggingWaypoint(null);
        setSelectedWaypointId(null);
        // Also cancel place adding
        setTempPlaceMarker(null);
        setIsSettingPlaceDirection(false);
        // ...and discard the path stroke in progress (the draft is the
        // caller's, and Undo in the panel takes strokes back off it)
        drawingPointsRef.current = [];
        clickCandidateRef.current = null;
        setIsDrawingPath(false);
      } else if (e.key === 'e' || e.key === 'E') {
        // Toggle edit mode
        setIsEditMode(prev => !prev);
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, []);

  // Convert screen coordinates to world coordinates
  const screenToWorld = (screenX: number, screenY: number) => {
    if (!canvasRef.current || !occupancyGrid || !containerRef.current) return null;
    
    const rect = canvasRef.current.getBoundingClientRect();
    const canvasX = screenX - rect.left;
    const canvasY = screenY - rect.top;
    
    const container = containerRef.current;
    const containerWidth = container.clientWidth;
    const containerHeight = container.clientHeight;
    
    // Reverse the transformations
    const mapX = (canvasX - containerWidth / 2 - viewState.translateX) / viewState.scale + occupancyGrid.info.width / 2;
    const mapY = (canvasY - containerHeight / 2 - viewState.translateY) / viewState.scale + occupancyGrid.info.height / 2;
    
    // Convert map coordinates to world coordinates
    const worldX = mapX * occupancyGrid.info.resolution + occupancyGrid.info.origin.position.x;
    const worldY = (occupancyGrid.info.height - mapY) * occupancyGrid.info.resolution + occupancyGrid.info.origin.position.y;
    
    return { x: worldX, y: worldY };
  };

  // Check if click is on a waypoint
  const getWaypointAtPosition = (screenX: number, screenY: number): Waypoint | null => {
    if (!showWaypoints) return null;

    const worldPos = screenToWorld(screenX, screenY);
    if (!worldPos) return null;

    const clickRadius = 20 / viewState.scale; // Click tolerance in world units

    for (const waypoint of waypoints) {
      const dx = waypoint.x - worldPos.x;
      const dy = waypoint.y - worldPos.y;
      const distance = Math.sqrt(dx * dx + dy * dy);
      
      if (distance < clickRadius * occupancyGrid!.info.resolution) {
        return waypoint;
      }
    }
    
    return null;
  };


  // Update waypoint reached status based on Nav2 feedback

  // Handle navigation completion

  // Mouse event handlers
  const handleMouseDown = (e: React.MouseEvent) => {
    e.preventDefault();

    // Handle path drawing first: while a tool is active the map is a
    // sketchpad, and no other click behaviour (waypoints, places) applies.
    if (pathTool && occupancyGrid) {
      // Freehand consumes the drag, so shift is how the map still pans
      if (pathTool === 'freehand' && !e.shiftKey) {
        const worldPos = screenToWorld(e.clientX, e.clientY);
        if (worldPos) {
          drawingPointsRef.current = [worldPos];
          setIsDrawingPath(true);
        }
        return;
      }

      if (pathTool === 'freehand') {
        setViewState(prev => ({
          ...prev,
          isDragging: true,
          dragStartX: e.clientX - prev.translateX,
          dragStartY: e.clientY - prev.translateY
        }));
        return;
      }

      // Line and curve place a point per click, so a drag is free to pan the
      // map. Which one it was is settled on release.
      clickCandidateRef.current = { x: e.clientX, y: e.clientY };
      setViewState(prev => ({
        ...prev,
        isDragging: true,
        dragStartX: e.clientX - prev.translateX,
        dragStartY: e.clientY - prev.translateY
      }));
      return;
    }

    // Handle place add mode first
    if (isPlaceAddMode && occupancyGrid) {
      const worldPos = screenToWorld(e.clientX, e.clientY);
      if (worldPos) {
        setTempPlaceMarker({
          x: worldPos.x,
          y: worldPos.y,
          theta: 0
        });
        setIsSettingPlaceDirection(true);
      }
      return;
    }

    // Check if clicking on existing waypoint first
    const clickedWaypoint = getWaypointAtPosition(e.clientX, e.clientY);

    if (clickedWaypoint) {
      // Always allow interaction with waypoints
      setSelectedWaypointId(clickedWaypoint.id);
      if (isEditMode) {
        setIsDraggingWaypoint(clickedWaypoint.id);
      }
    } else if (isEditMode && showWaypoints && occupancyGrid) {
      // In edit mode, clicking empty space adds a waypoint
      const worldPos = screenToWorld(e.clientX, e.clientY);
      if (worldPos) {
        const newWaypoint: Waypoint = {
          id: Date.now().toString(),
          x: worldPos.x,
          y: worldPos.y,
          theta: 0,
          order: waypoints.length
        };
        setTempWaypoint(newWaypoint);
        setIsSettingDirection(true);
      }
    } else {
      // Not in edit mode - pan the map
      setSelectedWaypointId(null);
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

    // Trace the freehand stroke being drawn
    if (isDrawingPath) {
      const worldPos = screenToWorld(e.clientX, e.clientY);
      if (worldPos) {
        const points = drawingPointsRef.current;
        const last = points[points.length - 1];
        if (!last || Math.hypot(worldPos.x - last.x, worldPos.y - last.y) >= PATH_SAMPLE_DISTANCE_M) {
          points.push(worldPos);
        }
      }
      return;
    }

    // Follow the pointer for the line and curve preview, then fall through so
    // a drag still pans the map
    if (pathTool === 'line' || pathTool === 'curve') {
      pointerWorldRef.current = screenToWorld(e.clientX, e.clientY);
    }

    // Handle place direction setting
    if (isSettingPlaceDirection && tempPlaceMarker) {
      const worldPos = screenToWorld(e.clientX, e.clientY);
      if (worldPos) {
        const dx = worldPos.x - tempPlaceMarker.x;
        const dy = worldPos.y - tempPlaceMarker.y;
        const distance = Math.sqrt(dx * dx + dy * dy);

        if (distance > 0.1) {
          const theta = Math.atan2(dy, dx);
          setTempPlaceMarker(prev => prev ? { ...prev, theta } : null);
        }
      }
      return;
    }

    if (isSettingDirection && tempWaypoint) {
      // Update orientation based on mouse position
      const worldPos = screenToWorld(e.clientX, e.clientY);
      if (worldPos) {
        const dx = worldPos.x - tempWaypoint.x;
        const dy = worldPos.y - tempWaypoint.y;
        const distance = Math.sqrt(dx * dx + dy * dy);

        // Only set direction if mouse moved far enough (avoid jittery directions)
        if (distance > 0.1) {
          const theta = Math.atan2(dy, dx);
          setTempWaypoint(prev => prev ? { ...prev, theta } : null);
        }
      }
    } else if (isDraggingWaypoint && selectedWaypointId) {
      // Move existing waypoint
      const worldPos = screenToWorld(e.clientX, e.clientY);
      if (worldPos) {
        hasUserModifiedWaypoints.current = true;
        setWaypoints(waypoints.map(wp =>
          wp.id === selectedWaypointId
            ? { ...wp, x: worldPos.x, y: worldPos.y }
            : wp
        ));
      }
    } else if (viewState.isDragging) {
      // Normal pan mode
      setViewState(prev => ({
        ...prev,
        translateX: e.clientX - prev.dragStartX,
        translateY: e.clientY - prev.dragStartY
      }));
    }
  };

  const handleMouseUp = (e?: React.MouseEvent) => {
    // Hand over the freehand stroke just traced
    if (isDrawingPath) {
      const points = drawingPointsRef.current;
      drawingPointsRef.current = [];
      setIsDrawingPath(false);

      if (points.length >= 2) {
        let length = 0;
        for (let i = 1; i < points.length; i++) {
          length += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
        }
        if (length >= MIN_PATH_LENGTH_M) {
          onPathStroke?.(points, 'freehand');
        }
      }
      return;
    }

    // Settle whether a line or curve press was a click or a pan
    const clickCandidate = clickCandidateRef.current;
    clickCandidateRef.current = null;
    if (clickCandidate && (pathTool === 'line' || pathTool === 'curve')) {
      setViewState(prev => ({ ...prev, isDragging: false }));

      const travelled = e
        ? Math.hypot(e.clientX - clickCandidate.x, e.clientY - clickCandidate.y)
        : Infinity;
      if (travelled > CLICK_SLOP_PX) return; // it was a pan

      const worldPos = e ? screenToWorld(e.clientX, e.clientY) : null;
      if (!worldPos) return;

      const draft = draftPathRef.current;
      const stroke = pathTool === 'curve' ? smoothExtension(draft, worldPos) : [worldPos];
      if (stroke.length > 0) {
        onPathStroke?.(stroke, pathTool);
      }
      return;
    }

    // Finalize place position
    if (isSettingPlaceDirection && tempPlaceMarker) {
      onPlacePositionSet?.(tempPlaceMarker);
      setTempPlaceMarker(null);
      setIsSettingPlaceDirection(false);
      return;
    }

    if (isSettingDirection && tempWaypoint) {
      // Finalize new waypoint
      hasUserModifiedWaypoints.current = true;
      setWaypoints([...waypoints, tempWaypoint]);
      setSelectedWaypointId(tempWaypoint.id);
      setTempWaypoint(null);
      setIsSettingDirection(false);
    }

    setIsDraggingWaypoint(null);
    setViewState(prev => ({
      ...prev,
      isDragging: false
    }));
  };

  const handleWheel = (e: React.WheelEvent) => {
    e.preventDefault();
    const delta = e.deltaY > 0 ? 0.9 : 1.1;
    setViewState(prev => ({
      ...prev,
      scale: Math.max(0.1, Math.min(10, prev.scale * delta))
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
    if (!occupancyGrid || !containerRef.current) return;

    const container = containerRef.current;
    const mapWidth = occupancyGrid.info.width;
    const mapHeight = occupancyGrid.info.height;
    
    const scaleX = (container.clientWidth * 0.8) / mapWidth;
    const scaleY = (container.clientHeight * 0.8) / mapHeight;
    const resetScale = Math.min(scaleX, scaleY, 2);

    setViewState({
      scale: resetScale,
      translateX: 0,
      translateY: 0,
      isDragging: false,
      dragStartX: 0,
      dragStartY: 0
    });
  };

  const handleDeleteSelectedWaypoint = () => {
    if (selectedWaypointId) {
      hasUserModifiedWaypoints.current = true;
      setWaypoints(waypoints.filter(wp => wp.id !== selectedWaypointId));
      setSelectedWaypointId(null);
    }
  };

  const handleClearAllWaypoints = () => {
    hasUserModifiedWaypoints.current = true;
    setWaypoints([]);
    setSelectedWaypointId(null);
    setTempWaypoint(null);
    setIsSettingDirection(false);
  };

  if (!connection.online) {
    return (
      <div className={`w-full h-full flex items-center justify-center bg-gray-100 dark:bg-botbot-dark rounded-lg ${className}`}>
        <div className="text-center">
          <MapIcon className="w-12 h-12 mx-auto mb-2 text-gray-400" />
          <p className="text-sm text-gray-500">{t('robotOffline', 'robotDisconnected')}</p>
        </div>
      </div>
    );
  }

  return (
    <div className={`w-full h-full bg-gray-100 dark:bg-botbot-dark rounded-lg overflow-hidden relative ${className}`}>

      {/* Edit controls */}
      {showWaypoints && (
      <div className="absolute top-3 left-3 z-10">
        <div className="bg-white dark:bg-gray-800 rounded-lg shadow-lg p-2 flex items-center gap-2">
          <button
            onClick={() => setIsEditMode(!isEditMode)}
            className={`px-3 py-2 md:py-1.5 rounded transition-colors flex items-center gap-2 text-sm font-medium ${
              isEditMode 
                ? 'bg-blue-500 hover:bg-blue-600 text-white' 
                : 'bg-gray-200 dark:bg-gray-700 text-gray-700 dark:text-white hover:bg-gray-300 dark:hover:bg-gray-600'
            }`}
            title="Toggle edit mode (E)"
          >
            {isEditMode ? (
              <>
                <X className="w-4 h-4" />
                Exit Edit
              </>
            ) : (
              <>
                <Navigation className="w-4 h-4" />
                Edit
              </>
            )}
          </button>
          
          {isEditMode && waypoints.length > 0 && (
            <button
              onClick={handleClearAllWaypoints}
              className="px-3 py-2 md:py-1.5 bg-gray-500 hover:bg-gray-600 text-white text-sm rounded transition-colors"
              title="Clear all waypoints"
            >
              Clear
            </button>
          )}
        </div>
      </div>
      )}

      {/* Path draw hint */}
      {pathTool && (
        <div className="absolute top-3 left-1/2 -translate-x-1/2 z-10 max-w-[70%]">
          <div className="bg-pink-500 text-white text-xs md:text-sm font-medium px-3 py-2 rounded-lg shadow-lg text-center">
            {pathTool === 'freehand'
              ? (isDrawingPath ? 'Release to add this stroke' : 'Drag to trace the path - shift+drag to pan')
              : pathTool === 'line'
                ? 'Click to add a straight segment - drag to pan'
                : 'Click to curve on from the path\'s heading - drag to pan'}
          </div>
        </div>
      )}

      {/* Zoom controls */}
      <div className="absolute top-3 right-3 z-10 flex flex-col gap-2">
        <button
          onClick={handleZoomIn}
          className="bg-white dark:bg-gray-800 text-gray-700 dark:text-white w-10 h-10 md:w-8 md:h-8 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center justify-center"
          title="Zoom in"
        >
          <ZoomIn className="w-4 h-4" />
        </button>
        <button
          onClick={handleZoomOut}
          className="bg-white dark:bg-gray-800 text-gray-700 dark:text-white w-10 h-10 md:w-8 md:h-8 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center justify-center"
          title="Zoom out"
        >
          <ZoomOut className="w-4 h-4" />
        </button>
        <button
          onClick={handleReset}
          className="bg-white dark:bg-gray-800 text-gray-700 dark:text-white w-10 h-10 md:w-8 md:h-8 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center justify-center"
          title="Reset view"
        >
          <RotateCcw className="w-4 h-4" />
        </button>
        <div className="w-full h-px bg-gray-300 dark:bg-gray-700" />
        <button
          onClick={retry}
          className="bg-white dark:bg-gray-800 text-gray-700 dark:text-white w-10 h-10 md:w-8 md:h-8 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center justify-center"
          title="Refresh map data"
        >
          <RefreshCw className="w-4 h-4" />
        </button>
        <div className="w-full h-px bg-gray-300 dark:bg-gray-700" />
        <button
          onClick={toggleLocalCostmap}
          className={`w-10 h-10 md:w-8 md:h-8 rounded-lg border shadow-sm transition-colors flex items-center justify-center ${
            showLocalCostmap
              ? 'bg-orange-500 dark:bg-orange-600 text-white border-orange-600 dark:border-orange-700 hover:bg-orange-600 dark:hover:bg-orange-700'
              : 'bg-white dark:bg-gray-800 text-gray-700 dark:text-white border-gray-300 dark:border-gray-700 hover:bg-gray-50 dark:hover:bg-gray-700'
          }`}
          title={showLocalCostmap ? "Hide local costmap" : "Show local costmap"}
        >
          <Layers className="w-4 h-4" />
        </button>
        {onToggleNavPlan && (
          <button
            onClick={onToggleNavPlan}
            className={`w-10 h-10 md:w-8 md:h-8 rounded-lg border shadow-sm transition-colors flex items-center justify-center ${
              showNavPlan
                ? 'bg-green-500 dark:bg-green-600 text-white border-green-600 dark:border-green-700 hover:bg-green-600 dark:hover:bg-green-700'
                : 'bg-white dark:bg-gray-800 text-gray-700 dark:text-white border-gray-300 dark:border-gray-700 hover:bg-gray-50 dark:hover:bg-gray-700'
            }`}
            title={showNavPlan ? "Hide planned path" : "Show planned path"}
          >
            <Route className="w-4 h-4" />
          </button>
        )}
      </div>

      {/* Canvas container */}
      <div
        ref={containerRef}
        className="w-full h-full relative"
        style={{
          cursor: isSettingDirection || isSettingPlaceDirection || pathTool ? 'crosshair' : (isDraggingWaypoint ? 'move' : (isEditMode || isPlaceAddMode ? 'crosshair' : (viewState.isDragging ? 'grabbing' : 'grab'))),
          userSelect: 'none'
        }}
        onMouseDown={handleMouseDown}
        onMouseMove={handleMouseMove}
        onMouseUp={handleMouseUp}
        onMouseLeave={(e) => {
          pointerWorldRef.current = null;
          handleMouseUp(e);
        }}
        onWheel={handleWheel}
      >
        <canvas 
          ref={canvasRef}
          className="absolute inset-0"
          style={{ imageRendering: 'pixelated' }}
        />
      </div>

      {/* Loading indicator */}
      {isLoading && (
        <div className="absolute inset-0 flex items-center justify-center bg-black bg-opacity-50">
          <div className="bg-white dark:bg-gray-800 rounded-lg p-6 text-center shadow-lg">
            <div className="w-8 h-8 border-4 border-gray-300 border-t-blue-500 rounded-full animate-spin mb-3 mx-auto"></div>
            <p className="text-sm font-medium text-gray-700 dark:text-white mb-2">Loading map...</p>
            <p className="text-xs text-gray-500 dark:text-gray-400">
              Waiting for map data from {mapTopic}
            </p>
            <p className="text-xs text-gray-400 dark:text-gray-500 mt-1">
              This may take up to 15 seconds
            </p>
          </div>
        </div>
      )}

      {/* Error message */}
      {error && (
        <div className="absolute inset-0 flex items-center justify-center">
          <div className="bg-white dark:bg-gray-800 rounded-lg p-6 text-center shadow-lg max-w-sm">
            <MapIcon className="w-12 h-12 mx-auto mb-2 text-red-500" />
            <p className="text-sm text-red-500 mb-4">{error}</p>
            <div className="space-y-2">
              <button
                onClick={retry}
                className="w-full px-4 py-2 bg-blue-500 hover:bg-blue-600 text-white rounded-lg transition-colors text-sm font-medium"
              >
                Retry Loading Map
              </button>
              <p className="text-xs text-gray-500 dark:text-gray-400">
                Make sure the map server is running on the robot
              </p>
            </div>
          </div>
        </div>
      )}

      {/* Legend */}
      {occupancyGrid && !isLoading && (
        <div className="absolute bottom-3 left-3 bg-white dark:bg-gray-800 bg-opacity-90 dark:bg-opacity-90 rounded-lg p-2 text-xs">
          <div className="flex items-center gap-2 mb-1">
            <MapPin className="w-3 h-3 text-violet-500" />
            <span className="text-gray-700 dark:text-gray-300">{t('mapsPage', 'legendRobotPosition')}</span>
          </div>
          {showWaypoints && waypoints.length > 0 && (
            <div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-3 bg-blue-500 rounded-full"></div>
              <span className="text-gray-700 dark:text-gray-300">{t('nav', 'waypoints')}</span>
            </div>
          )}
          {showPaths && (paths.length > 0 || draftPathPoints.length > 0) && (
            <div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-1 bg-cyan-500 rounded-full"></div>
              <span className="text-gray-700 dark:text-gray-300">{t('waypointsPage', 'sectionPaths')}</span>
            </div>
          )}
          {showPlaces && places.length > 0 && (
            <div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-3 bg-amber-500" style={{ clipPath: 'polygon(50% 0%, 61% 35%, 98% 35%, 68% 57%, 79% 91%, 50% 70%, 21% 91%, 32% 57%, 2% 35%, 39% 35%)' }}></div>
              <span className="text-gray-700 dark:text-gray-300">{t('waypointsPage', 'sectionPlaces')}</span>
            </div>
          )}
          {isNav2Navigating && (
            <div className="flex items-center gap-2">
              <div className="w-3 h-3 bg-orange-500 rounded-full animate-pulse"></div>
              <span className="text-gray-700 dark:text-gray-300">
                Navigating ({nav2CurrentIndex + 1}/{waypoints.length})
              </span>
            </div>
          )}
          {!nav2Connected && (
            <div className="flex items-center gap-2 text-red-500">
              <X className="w-3 h-3" />
              <span className="text-xs">Nav2 disconnected</span>
            </div>
          )}
          {showNavPlan && navPlan && navPlan.poses.length > 0 && (
            <div className="flex items-center gap-2 mb-1">
              <div className="w-3 h-3 bg-green-500 rounded"></div>
              <span className="text-gray-700 dark:text-gray-300">{t('mapsPage', 'legendNavigationPlan')}</span>
            </div>
          )}
          {showLocalCostmap && (
            <div className="flex items-center gap-2">
              <div className="w-3 h-3 rounded-sm" style={{ background: 'linear-gradient(to right, #0000ff, #ff0000 60%, #00ffff 60%, #00ffff 80%, #ff00ff 80%)' }}></div>
              <span className="text-gray-700 dark:text-gray-300">Costmap</span>
            </div>
          )}
        </div>
      )}
    </div>
  );
}