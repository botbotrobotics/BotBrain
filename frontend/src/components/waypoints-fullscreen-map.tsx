'use client';

import { useEffect, useMemo, useRef, useState } from 'react';
import { X, ZoomIn, ZoomOut, RotateCcw, Focus, MapPin, Spline, Navigation2, Map as MapIcon, PanelLeftClose, PanelLeftOpen, Tag, Route, Play, Square, Layers } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useLanguage } from '@/contexts/LanguageContext';
import useOccupancyGrid from '@/hooks/ros/useOccupancyGrid';
import useMapPose from '@/hooks/ros/useMapPose';
import useRosNavPlan from '@/hooks/ros/useRosNavPlan';
import useLocalCostmapLayer, { localCostmapMapOrigin } from '@/hooks/ros/useLocalCostmapLayer';
import { normalizeMapName } from '@/hooks/useMapWaypointCompatibility';
import { pathLengthM, PathPoint } from '@/utils/pathGeometry';

/**
 * The kinds of saved item the fullscreen map can show. Only one kind is drawn
 * at a time, for the same reason the editor map does it: three overlays piled
 * on one map are unreadable.
 */
export type FullscreenMapLayer = 'places' | 'paths' | 'routes';

interface FullscreenPlace {
  id: string;
  name: string;
  x: number;
  y: number;
  theta: number;
}

interface FullscreenPath {
  id: string;
  name: string;
  points: PathPoint[];
}

interface FullscreenRoute {
  id: string;
  name: string;
  map_name: string | null;
  waypoints: Array<{ x: number; y: number; theta: number; order_index: number }>;
}

interface WaypointsFullscreenMapProps {
  onClose: () => void;
  places: FullscreenPlace[];
  paths: FullscreenPath[];
  routes: FullscreenRoute[];
  /** Map the robot has loaded. Routes recorded on a different one are not drawn. */
  currentMapName: string | null;
  initialLayer: FullscreenMapLayer;
  initialPathId?: string | null;
  initialRouteIds?: string[];
  navigatingToPlaceId?: string | null;
  followingPathId?: string | null;
  activeRouteId?: string | null;
  /** Draw the path the robot is currently planning (/plan), over any layer. */
  showNavPlan?: boolean;
  onToggleNavPlan?: () => void;
  /** Overlay the local costmap, in RViz2's costmap colors. */
  showLocalCostmap?: boolean;
  onToggleLocalCostmap?: () => void;
  // Sending the robot. Each row gets a run button only when its pair is set.
  onGoToPlace?: (placeId: string) => void;
  onStopPlace?: () => void;
  onFollowPath?: (pathId: string) => void;
  onStopPath?: () => void;
  onStartRoute?: (routeId: string) => void;
  onStopRoute?: () => void;
}

// Each route keeps its colour whether or not the others are shown, so turning
// one on never recolours the rest.
const ROUTE_COLORS = ['#3b82f6', '#ef4444', '#10b981', '#f59e0b', '#ec4899', '#06b6d4', '#84cc16', '#f97316'];

const PLACE_COLOR = '#d97706';
const PLACE_NAVIGATING_COLOR = '#16a34a';
const PATH_COLOR = '#06b6d4';
const PATH_FOLLOWING_COLOR = '#f59e0b';
const ROBOT_COLOR = '#8b5cf6';
const NAV_PLAN_COLOR = '#22c55e';

// Screen pixels per map cell
const MIN_SCALE = 0.05;
const MAX_SCALE = 40;

// Share of the screen a fitted selection fills
const FIT_MARGIN = 0.85;

// Smallest area a fit zooms to, so a lone place is shown with some of the room
// around it rather than blown up to a handful of cells
const MIN_FIT_SPAN_M = 4;

// Below this width the panel sits over the map rather than beside it, and a
// fit ignores it
const PANEL_INSET_MIN_WIDTH_PX = 768;

interface RunButtonProps {
  running: boolean;
  label: string;
  onRun: () => void;
  onStop: () => void;
  disabled?: boolean;
  title?: string;
}

// Go/Stop pill for a list row. The rows are <label>s, so the click must not
// reach the row's checkbox or radio.
function RunButton({ running, label, onRun, onStop, disabled = false, title }: RunButtonProps) {
  return (
    <button
      onClick={(e) => {
        e.preventDefault();
        e.stopPropagation();
        if (running) onStop();
        else onRun();
      }}
      disabled={!running && disabled}
      title={title}
      className={`flex-shrink-0 px-2 py-1 rounded-md text-xs font-medium flex items-center gap-1 text-white transition-colors ${
        running
          ? 'bg-red-500 hover:bg-red-600'
          : 'bg-green-500 hover:bg-green-600 disabled:bg-gray-400 disabled:cursor-not-allowed'
      }`}
    >
      {running ? <Square className="w-3 h-3" /> : <Play className="w-3 h-3" />}
      {running ? 'Stop' : label}
    </button>
  );
}

const clampScale = (scale: number) => Math.max(MIN_SCALE, Math.min(MAX_SCALE, scale));

const controlButtonClasses = 'bg-white dark:bg-gray-800 text-gray-700 dark:text-white w-10 h-10 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center justify-center';

export default function WaypointsFullscreenMap({
  onClose,
  places,
  paths,
  routes,
  currentMapName,
  initialLayer,
  initialPathId = null,
  initialRouteIds = [],
  navigatingToPlaceId = null,
  followingPathId = null,
  activeRouteId = null,
  showNavPlan = true,
  onToggleNavPlan,
  showLocalCostmap = false,
  onToggleLocalCostmap,
  onGoToPlace,
  onStopPlace,
  onFollowPath,
  onStopPath,
  onStartRoute,
  onStopRoute
}: WaypointsFullscreenMapProps) {
  const { connection } = useRobotConnection();
  const { t } = useLanguage();
  const { occupancyGrid, isLoading, error, retry } = useOccupancyGrid({ topicName: '/map' });
  const robotPose = useMapPose();
  const { navPlan } = useRosNavPlan('/plan');
  const localCostmapLayer = useLocalCostmapLayer(showLocalCostmap);

  const [layer, setLayer] = useState<FullscreenMapLayer>(initialLayer);
  // null means every place, including any that arrive while the view is open
  const [placeIds, setPlaceIds] = useState<string[] | null>(null);
  const [pathId, setPathId] = useState<string | null>(initialPathId ?? paths[0]?.id ?? null);
  const [routeIds, setRouteIds] = useState<string[]>(initialRouteIds);
  const [showLabels, setShowLabels] = useState(true);
  const [panelOpen, setPanelOpen] = useState(() => window.innerWidth >= PANEL_INSET_MIN_WIDTH_PX);
  const [isDragging, setIsDragging] = useState(false);

  const canvasRef = useRef<HTMLCanvasElement>(null);
  const containerRef = useRef<HTMLDivElement>(null);
  const panelRef = useRef<HTMLDivElement>(null);

  // Pan and zoom live in a ref: the render loop reads them every frame, and
  // nothing React draws depends on them, so a drag never re-renders the panel.
  const viewRef = useRef({ scale: 1, tx: 0, ty: 0 });
  const pointersRef = useRef(new Map<number, { x: number; y: number }>());
  const dragRef = useRef<{ x: number; y: number; tx: number; ty: number } | null>(null);
  const pinchDistanceRef = useRef<number | null>(null);

  // The grid as an image, built once per map message rather than every frame
  const mapImageRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    if (!occupancyGrid) {
      mapImageRef.current = null;
      return;
    }

    const { width, height } = occupancyGrid.info;
    const image = document.createElement('canvas');
    image.width = width;
    image.height = height;
    const ctx = image.getContext('2d');
    if (!ctx) return;

    const imageData = ctx.createImageData(width, height);
    const data = imageData.data;

    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const value = occupancyGrid.data[y * width + x];
        // Flip Y: grid row 0 is the bottom of the map, image row 0 the top
        const dstIdx = ((height - 1 - y) * width + x) * 4;
        // Unknown dark gray, occupied black, free white
        const shade = value === -1 ? 100 : (value > 50 ? 0 : 255);
        data[dstIdx] = shade;
        data[dstIdx + 1] = shade;
        data[dstIdx + 2] = shade;
        data[dstIdx + 3] = 255;
      }
    }

    ctx.putImageData(imageData, 0, 0);
    mapImageRef.current = image;
  }, [occupancyGrid]);

  const isRouteOnOtherMap = (route: FullscreenRoute) =>
    !!currentMapName && !!route.map_name &&
    normalizeMapName(route.map_name) !== normalizeMapName(currentMapName);

  const routeColors = useMemo(
    () => new Map(routes.map((route, index) => [route.id, ROUTE_COLORS[index % ROUTE_COLORS.length]])),
    [routes]
  );

  const shownPlaces = useMemo(
    () => (placeIds === null ? places : places.filter(place => placeIds.includes(place.id))),
    [places, placeIds]
  );

  const shownPath = useMemo(() => paths.find(path => path.id === pathId) ?? null, [paths, pathId]);

  const shownRoutes = useMemo(
    () => routes
      .filter(route => routeIds.includes(route.id) && !isRouteOnOtherMap(route))
      .map(route => ({
        ...route,
        waypoints: [...route.waypoints].sort((a, b) => a.order_index - b.order_index)
      })),
    // isRouteOnOtherMap only reads currentMapName
    // eslint-disable-next-line react-hooks/exhaustive-deps
    [routes, routeIds, currentMapName]
  );

  const visiblePoints = useMemo<PathPoint[]>(() => {
    if (layer === 'places') return shownPlaces;
    if (layer === 'paths') return shownPath?.points ?? [];
    return shownRoutes.flatMap(route => route.waypoints);
  }, [layer, shownPlaces, shownPath, shownRoutes]);

  // Frame `points` (or the whole map when there are none), leaving the part of
  // the screen under the panel out of it on screens wide enough to have both
  const fitView = (points: PathPoint[]) => {
    const container = containerRef.current;
    if (!container || !occupancyGrid) return;

    const cw = container.clientWidth;
    const ch = container.clientHeight;
    if (!cw || !ch) return;

    const { width, height, resolution } = occupancyGrid.info;
    const origin = occupancyGrid.info.origin.position;

    let minX = 0;
    let maxX = width;
    let minY = 0;
    let maxY = height;

    if (points.length > 0) {
      minX = minY = Infinity;
      maxX = maxY = -Infinity;
      for (const point of points) {
        const ix = (point.x - origin.x) / resolution;
        const iy = height - (point.y - origin.y) / resolution;
        minX = Math.min(minX, ix);
        maxX = Math.max(maxX, ix);
        minY = Math.min(minY, iy);
        maxY = Math.max(maxY, iy);
      }
    }

    const minSpan = points.length > 0 ? MIN_FIT_SPAN_M / resolution : 0;
    const spanX = Math.max(maxX - minX, minSpan, 1);
    const spanY = Math.max(maxY - minY, minSpan, 1);

    const panelWidth = panelRef.current?.offsetWidth ?? 0;
    const inset = cw >= PANEL_INSET_MIN_WIDTH_PX && panelWidth > 0 ? panelWidth + 24 : 0;

    const scale = clampScale(Math.min(((cw - inset) * FIT_MARGIN) / spanX, (ch * FIT_MARGIN) / spanY));
    const centerX = (minX + maxX) / 2;
    const centerY = (minY + maxY) / 2;

    viewRef.current = {
      scale,
      tx: inset / 2 - (centerX - width / 2) * scale,
      ty: -(centerY - height / 2) * scale
    };
  };

  // Zoom by `factor`, keeping the map point under (px, py) where it is
  const zoomAt = (factor: number, px?: number, py?: number) => {
    const container = containerRef.current;
    if (!container) return;

    const cw = container.clientWidth;
    const ch = container.clientHeight;
    const anchorX = px ?? cw / 2;
    const anchorY = py ?? ch / 2;
    const { scale, tx, ty } = viewRef.current;
    const nextScale = clampScale(scale * factor);

    const localX = (anchorX - cw / 2 - tx) / scale;
    const localY = (anchorY - ch / 2 - ty) / scale;

    viewRef.current = {
      scale: nextScale,
      tx: anchorX - cw / 2 - localX * nextScale,
      ty: anchorY - ch / 2 - localY * nextScale
    };
  };

  // Frame what is shown when the view opens, when the map arrives, when the
  // kind of item changes, and when a different path is picked (there is only
  // ever one, so it is what the operator wants to look at). Ticking places or
  // routes on and off leaves the view alone; "Fit" is a button away.
  const visiblePointsRef = useRef(visiblePoints);
  visiblePointsRef.current = visiblePoints;
  const hasGrid = !!occupancyGrid;
  useEffect(() => {
    if (hasGrid) fitView(visiblePointsRef.current);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [hasGrid, layer, pathId]);

  // React's onWheel listener is passive, so it cannot stop the page scrolling
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const handleWheel = (e: WheelEvent) => {
      e.preventDefault();
      const rect = container.getBoundingClientRect();
      zoomAt(e.deltaY > 0 ? 1 / 1.15 : 1.15, e.clientX - rect.left, e.clientY - rect.top);
    };

    container.addEventListener('wheel', handleWheel, { passive: false });
    return () => container.removeEventListener('wheel', handleWheel);
    // zoomAt only touches refs
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') onClose();
    };
    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [onClose]);

  const draw = () => {
    const canvas = canvasRef.current;
    const container = containerRef.current;
    if (!canvas || !container) return;

    const dpr = window.devicePixelRatio || 1;
    const cw = container.clientWidth;
    const ch = container.clientHeight;
    const pixelWidth = Math.round(cw * dpr);
    const pixelHeight = Math.round(ch * dpr);
    // Resizing clears the canvas and is not free, so only when it changed
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }

    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    // Everything below is in CSS pixels, so markers and text stay the same
    // size at any zoom and stay sharp on high-DPI screens
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#1a1a1a';
    ctx.fillRect(0, 0, cw, ch);

    const mapImage = mapImageRef.current;
    if (!occupancyGrid || !mapImage) return;

    const { scale, tx, ty } = viewRef.current;
    const { width, height, resolution } = occupancyGrid.info;
    const origin = occupancyGrid.info.origin.position;

    const toScreen = (point: { x: number; y: number }) => ({
      x: cw / 2 + tx + ((point.x - origin.x) / resolution - width / 2) * scale,
      y: ch / 2 + ty + (height / 2 - (point.y - origin.y) / resolution) * scale
    });

    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImage, cw / 2 + tx - (width / 2) * scale, ch / 2 + ty - (height / 2) * scale, width * scale, height * scale);

    // Local costmap sits on the grid, under every marker
    if (showLocalCostmap && localCostmapLayer) {
      const { costmap, bitmap } = localCostmapLayer;
      const costmapOrigin = localCostmapMapOrigin(costmap, robotPose);
      const topLeft = toScreen({ x: costmapOrigin.x, y: costmapOrigin.y + costmap.info.height * costmap.info.resolution });
      const cellScale = (costmap.info.resolution / resolution) * scale;
      ctx.drawImage(bitmap, topLeft.x, topLeft.y, costmap.info.width * cellScale, costmap.info.height * cellScale);
    }

    const pulse = Math.sin(Date.now() * 0.006) * 0.2 + 0.8;

    const drawLabel = (text: string, x: number, y: number) => {
      ctx.font = '600 12px ui-sans-serif, system-ui, sans-serif';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.lineJoin = 'round';
      ctx.lineWidth = 3;
      ctx.strokeStyle = 'rgba(17, 24, 39, 0.85)';
      ctx.strokeText(text, x, y);
      ctx.fillStyle = 'white';
      ctx.fillText(text, x, y);
    };

    // Heading tick with an arrowhead, from `inner` to `outer` px off centre.
    // World angles run anticlockwise with y up; the screen's y runs down.
    const drawHeading = (x: number, y: number, theta: number, inner: number, outer: number, color: string) => {
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-theta);
      ctx.strokeStyle = color;
      ctx.fillStyle = color;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(inner, 0);
      ctx.lineTo(outer, 0);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(outer + 3, 0);
      ctx.lineTo(outer - 4, -4);
      ctx.lineTo(outer - 4, 4);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    };

    const traceStar = (x: number, y: number, radius: number) => {
      ctx.beginPath();
      for (let i = 0; i < 10; i++) {
        const angle = (i * Math.PI) / 5 - Math.PI / 2;
        const r = i % 2 === 0 ? radius : radius / 2;
        if (i === 0) ctx.moveTo(x + Math.cos(angle) * r, y + Math.sin(angle) * r);
        else ctx.lineTo(x + Math.cos(angle) * r, y + Math.sin(angle) * r);
      }
      ctx.closePath();
    };

    const tracePolyline = (points: PathPoint[]) => {
      ctx.beginPath();
      points.forEach((point, index) => {
        const { x, y } = toScreen(point);
        if (index === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
    };

    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    if (layer === 'places') {
      const radius = 13;
      shownPlaces.forEach((place) => {
        const { x, y } = toScreen(place);
        const isNavigating = place.id === navigatingToPlaceId;
        const color = isNavigating ? PLACE_NAVIGATING_COLOR : PLACE_COLOR;

        drawHeading(x, y, place.theta, radius * 0.9, radius * 1.9, color);

        // Dark outline first so the star reads on white and black cells alike
        ctx.fillStyle = '#1f2937';
        traceStar(x, y, radius * 1.15);
        ctx.fill();

        ctx.fillStyle = color;
        ctx.strokeStyle = '#fef3c7';
        ctx.lineWidth = 1.5;
        traceStar(x, y, radius);
        ctx.fill();
        ctx.stroke();

        if (isNavigating) {
          ctx.globalAlpha = pulse;
          ctx.strokeStyle = PLACE_NAVIGATING_COLOR;
          ctx.lineWidth = 3;
          ctx.beginPath();
          ctx.arc(x, y, radius * 1.6, 0, Math.PI * 2);
          ctx.stroke();
          ctx.globalAlpha = 1;
        }

        if (showLabels) drawLabel(place.name, x + radius * 1.4, y - radius * 0.9);
      });
    }

    if (layer === 'paths' && shownPath && shownPath.points.length > 1) {
      const isFollowing = shownPath.id === followingPathId;
      const color = isFollowing ? PATH_FOLLOWING_COLOR : PATH_COLOR;
      const points = shownPath.points;

      ctx.globalAlpha = isFollowing ? pulse : 1;
      ctx.strokeStyle = '#1f2937';
      ctx.lineWidth = 7;
      tracePolyline(points);
      ctx.stroke();
      ctx.strokeStyle = color;
      ctx.lineWidth = 4;
      tracePolyline(points);
      ctx.stroke();
      ctx.globalAlpha = 1;

      // Start dot and end arrow show which way the robot drives it
      const start = toScreen(points[0]);
      ctx.fillStyle = color;
      ctx.strokeStyle = 'white';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(start.x, start.y, 7, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      const end = toScreen(points[points.length - 1]);
      const beforeEnd = toScreen(points[points.length - 2]);
      ctx.save();
      ctx.translate(end.x, end.y);
      ctx.rotate(Math.atan2(end.y - beforeEnd.y, end.x - beforeEnd.x));
      ctx.fillStyle = color;
      ctx.strokeStyle = '#1f2937';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(12, 0);
      ctx.lineTo(-7, -8);
      ctx.lineTo(-7, 8);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      if (showLabels) drawLabel(shownPath.name, start.x + 12, start.y - 12);
    }

    if (layer === 'routes') {
      const radius = 10;
      shownRoutes.forEach((route) => {
        const color = routeColors.get(route.id) ?? ROUTE_COLORS[0];
        const isRunning = route.id === activeRouteId;

        if (route.waypoints.length > 1) {
          ctx.strokeStyle = color;
          ctx.lineWidth = 3;
          ctx.globalAlpha = isRunning ? pulse : 0.8;
          ctx.setLineDash([8, 6]);
          tracePolyline(route.waypoints);
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.globalAlpha = 1;
        }

        route.waypoints.forEach((waypoint, index) => {
          const { x, y } = toScreen(waypoint);

          drawHeading(x, y, waypoint.theta, radius, radius * 2.1, color);

          ctx.fillStyle = color;
          ctx.strokeStyle = 'white';
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.arc(x, y, radius, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();

          ctx.fillStyle = 'white';
          ctx.font = 'bold 11px ui-sans-serif, system-ui, sans-serif';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(String(index + 1), x, y + 0.5);
        });

        if (showLabels && route.waypoints.length > 0) {
          const first = toScreen(route.waypoints[0]);
          drawLabel(isRunning ? `${route.name} (running)` : route.name, first.x + radius + 6, first.y - radius - 6);
        }
      });
    }

    // Planned path goes over whichever layer is shown, since it is where the
    // robot is heading now
    if (showNavPlan && navPlan && navPlan.poses.length > 1) {
      const planPoints = navPlan.poses.map(({ pose }) => ({ x: pose.position.x, y: pose.position.y }));
      ctx.strokeStyle = '#1f2937';
      ctx.lineWidth = 6;
      tracePolyline(planPoints);
      ctx.stroke();
      ctx.strokeStyle = NAV_PLAN_COLOR;
      ctx.lineWidth = 3;
      tracePolyline(planPoints);
      ctx.stroke();
    }

    // Robot last, so nothing covers where it is
    if (robotPose) {
      const { x, y } = toScreen(robotPose);
      const size = 10;

      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-robotPose.theta);

      ctx.fillStyle = 'rgba(0, 0, 0, 0.3)';
      ctx.beginPath();
      ctx.arc(2, 2, size, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = ROBOT_COLOR;
      ctx.strokeStyle = 'white';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(0, 0, size, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      const arrowLength = size * 2;
      const arrowWidth = size * 0.8;
      ctx.fillStyle = 'white';
      ctx.strokeStyle = ROBOT_COLOR;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(size + arrowLength, 0);
      ctx.lineTo(size + arrowWidth, -arrowWidth);
      ctx.lineTo(size + arrowWidth, -arrowWidth / 2);
      ctx.lineTo(size, -arrowWidth / 2);
      ctx.lineTo(size, arrowWidth / 2);
      ctx.lineTo(size + arrowWidth, arrowWidth / 2);
      ctx.lineTo(size + arrowWidth, arrowWidth);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      ctx.restore();
    }
  };

  // One long-lived loop that always calls the latest draw, rather than a loop
  // torn down and restarted on every prop change
  const drawRef = useRef(draw);
  useEffect(() => {
    drawRef.current = draw;
  });

  useEffect(() => {
    let frame = requestAnimationFrame(function tick() {
      drawRef.current();
      frame = requestAnimationFrame(tick);
    });
    return () => cancelAnimationFrame(frame);
  }, []);

  // Pointer handling covers mouse, pen and touch: one pointer pans, two pinch
  const handlePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    pointersRef.current.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (pointersRef.current.size === 1) {
      dragRef.current = { x: e.clientX, y: e.clientY, tx: viewRef.current.tx, ty: viewRef.current.ty };
      setIsDragging(true);
    } else if (pointersRef.current.size === 2) {
      const [a, b] = Array.from(pointersRef.current.values());
      dragRef.current = null;
      pinchDistanceRef.current = Math.hypot(a.x - b.x, a.y - b.y);
    }
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    if (!pointersRef.current.has(e.pointerId)) return;
    pointersRef.current.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (pointersRef.current.size >= 2) {
      const [a, b] = Array.from(pointersRef.current.values());
      const distance = Math.hypot(a.x - b.x, a.y - b.y);
      const previous = pinchDistanceRef.current;
      if (previous && distance > 0) {
        const rect = e.currentTarget.getBoundingClientRect();
        zoomAt(distance / previous, (a.x + b.x) / 2 - rect.left, (a.y + b.y) / 2 - rect.top);
      }
      pinchDistanceRef.current = distance;
      return;
    }

    const drag = dragRef.current;
    if (drag) {
      viewRef.current = {
        ...viewRef.current,
        tx: drag.tx + e.clientX - drag.x,
        ty: drag.ty + e.clientY - drag.y
      };
    }
  };

  const handlePointerUp = (e: React.PointerEvent<HTMLDivElement>) => {
    pointersRef.current.delete(e.pointerId);
    pinchDistanceRef.current = null;

    // Lifting one finger of a pinch carries on as a pan with the other
    const remaining = Array.from(pointersRef.current.values())[0];
    if (remaining) {
      dragRef.current = { x: remaining.x, y: remaining.y, tx: viewRef.current.tx, ty: viewRef.current.ty };
    } else {
      dragRef.current = null;
      setIsDragging(false);
    }
  };

  const isPlaceShown = (id: string) => placeIds === null || placeIds.includes(id);

  const togglePlace = (id: string) => {
    setPlaceIds(prev => {
      const current = prev ?? places.map(place => place.id);
      return current.includes(id) ? current.filter(placeId => placeId !== id) : [...current, id];
    });
  };

  const toggleRoute = (id: string) => {
    setRouteIds(prev => prev.includes(id) ? prev.filter(routeId => routeId !== id) : [...prev, id]);
  };

  const selectableRouteIds = routes.filter(route => !isRouteOnOtherMap(route)).map(route => route.id);

  const layers: Array<{ id: FullscreenMapLayer; label: string; icon: typeof MapPin; count: number }> = [
    { id: 'places', label: 'Places', icon: MapPin, count: places.length },
    { id: 'paths', label: 'Paths', icon: Spline, count: paths.length },
    { id: 'routes', label: 'Routes', icon: Navigation2, count: routes.length },
  ];

  const emptyHint = layer === 'places'
    ? (places.length === 0 ? 'No places saved on this map' : 'No places selected')
    : layer === 'paths'
      ? (paths.length === 0 ? 'No paths drawn on this map' : 'No path selected')
      : (routes.length === 0 ? 'No waypoint routes yet' : 'No routes selected');

  return (
    <div
      className="fixed inset-0 z-[80] bg-[#1a1a1a]"
      role="dialog"
      aria-modal="true"
      aria-label="Fullscreen map"
    >
      {/* Map canvas */}
      <div
        ref={containerRef}
        className="absolute inset-0"
        style={{ cursor: isDragging ? 'grabbing' : 'grab', touchAction: 'none', userSelect: 'none' }}
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerCancel={handlePointerUp}
      >
        <canvas ref={canvasRef} className="absolute inset-0 w-full h-full" />
      </div>

      {/* Selection panel */}
      {panelOpen ? (
        <div
          ref={panelRef}
          className="absolute top-3 left-3 z-10 w-[min(20rem,calc(100%-5rem))] max-h-[calc(100%-1.5rem)] flex flex-col bg-white/95 dark:bg-botbot-darkest/95 backdrop-blur rounded-lg shadow-lg border border-gray-200 dark:border-gray-700"
        >
          <div className="flex items-center justify-between gap-2 px-3 pt-3 pb-2">
            <h3 className="font-semibold text-gray-800 dark:text-white flex items-center gap-2 min-w-0">
              <MapIcon className="w-4 h-4 flex-shrink-0" />
              <span className="truncate">Map view</span>
            </h3>
            <button
              onClick={() => setPanelOpen(false)}
              className="p-1.5 rounded-md text-gray-500 hover:bg-gray-100 dark:hover:bg-botbot-dark"
              title="Hide panel"
            >
              <PanelLeftClose className="w-4 h-4" />
            </button>
          </div>

          {/* One kind of item at a time */}
          <div className="grid grid-cols-3 gap-1 mx-3 p-1 rounded-lg bg-gray-100 dark:bg-botbot-dark">
            {layers.map(({ id, label, icon: Icon, count }) => (
              <button
                key={id}
                onClick={() => setLayer(id)}
                className={`px-2 py-1.5 rounded-md text-xs font-medium flex items-center justify-center gap-1 transition-colors ${
                  layer === id
                    ? 'bg-primary text-white shadow-sm'
                    : 'text-gray-600 dark:text-gray-300 hover:bg-white dark:hover:bg-botbot-darker'
                }`}
              >
                <Icon className="w-3 h-3 flex-shrink-0" />
                {label}
                <span className="opacity-70">{count}</span>
              </button>
            ))}
          </div>

          {/* Bulk selection, for the kinds that can show several at once */}
          {layer !== 'paths' && (
            <div className="flex items-center justify-between gap-2 px-3 pt-3 pb-1 text-xs text-gray-500 dark:text-gray-400">
              <span>
                {layer === 'places'
                  ? `${shownPlaces.length} of ${places.length} shown`
                  : `${shownRoutes.length} of ${routes.length} shown`}
              </span>
              <div className="flex gap-3">
                <button
                  onClick={() => layer === 'places' ? setPlaceIds(null) : setRouteIds(selectableRouteIds)}
                  className="font-medium text-primary dark:text-botbot-purple hover:underline"
                >
                  All
                </button>
                <button
                  onClick={() => layer === 'places' ? setPlaceIds([]) : setRouteIds([])}
                  className="font-medium text-primary dark:text-botbot-purple hover:underline"
                >
                  None
                </button>
              </div>
            </div>
          )}

          <div className="flex-1 min-h-0 overflow-y-auto px-2 py-2">
            {layer === 'places' && (
              places.length === 0 ? (
                <p className="px-2 py-4 text-sm text-center text-gray-500 dark:text-gray-400">{t('waypointsPage', 'noPlacesSaved')}</p>
              ) : places.map((place) => (
                <label
                  key={place.id}
                  className="flex items-center gap-2 px-2 py-1.5 rounded-md cursor-pointer hover:bg-gray-100 dark:hover:bg-botbot-dark"
                >
                  <input
                    type="checkbox"
                    checked={isPlaceShown(place.id)}
                    onChange={() => togglePlace(place.id)}
                    style={{ accentColor: PLACE_COLOR }}
                  />
                  <span className="flex-1 truncate text-sm text-gray-800 dark:text-white">{place.name}</span>
                  {onGoToPlace && onStopPlace ? (
                    <RunButton
                      running={navigatingToPlaceId === place.id}
                      label="Go to"
                      onRun={() => onGoToPlace(place.id)}
                      onStop={onStopPlace}
                    />
                  ) : navigatingToPlaceId === place.id && (
                    <span className="flex-shrink-0 px-2 py-0.5 bg-green-500 text-white text-xs rounded-full animate-pulse">
                      Navigating
                    </span>
                  )}
                </label>
              ))
            )}

            {layer === 'paths' && (
              paths.length === 0 ? (
                <p className="px-2 py-4 text-sm text-center text-gray-500 dark:text-gray-400">{t('waypointsPage', 'noPathsOnMap')}</p>
              ) : paths.map((path) => (
                <label
                  key={path.id}
                  className="flex items-center gap-2 px-2 py-1.5 rounded-md cursor-pointer hover:bg-gray-100 dark:hover:bg-botbot-dark"
                >
                  <input
                    type="radio"
                    name="fullscreen-map-path"
                    checked={pathId === path.id}
                    onChange={() => setPathId(path.id)}
                    style={{ accentColor: PATH_COLOR }}
                  />
                  <span className="flex-1 min-w-0">
                    <span className="block truncate text-sm text-gray-800 dark:text-white">{path.name}</span>
                    <span className="block text-xs text-gray-500 dark:text-gray-400">{pathLengthM(path.points).toFixed(2)} m</span>
                  </span>
                  {onFollowPath && onStopPath ? (
                    <RunButton
                      running={followingPathId === path.id}
                      label="Follow"
                      onRun={() => onFollowPath(path.id)}
                      onStop={onStopPath}
                      // Like the side panel: one path at a time
                      disabled={path.points.length < 2 || !!followingPathId}
                    />
                  ) : followingPathId === path.id && (
                    <span className="flex-shrink-0 px-2 py-0.5 bg-amber-500 text-white text-xs rounded-full animate-pulse">
                      Following
                    </span>
                  )}
                </label>
              ))
            )}

            {layer === 'routes' && (
              routes.length === 0 ? (
                <p className="px-2 py-4 text-sm text-center text-gray-500 dark:text-gray-400">{t('waypointsPage', 'noRoutesYet')}</p>
              ) : routes.map((route) => {
                const onOtherMap = isRouteOnOtherMap(route);
                const color = routeColors.get(route.id);
                return (
                  <label
                    key={route.id}
                    className={`flex items-center gap-2 px-2 py-1.5 rounded-md ${
                      onOtherMap ? 'opacity-50 cursor-not-allowed' : 'cursor-pointer hover:bg-gray-100 dark:hover:bg-botbot-dark'
                    }`}
                    title={onOtherMap ? `Recorded on ${route.map_name?.replace(/\.db$/i, '')}, not the map loaded now` : undefined}
                  >
                    <input
                      type="checkbox"
                      checked={!onOtherMap && routeIds.includes(route.id)}
                      disabled={onOtherMap}
                      onChange={() => toggleRoute(route.id)}
                      style={{ accentColor: color }}
                    />
                    <span className="w-3 h-3 rounded-full flex-shrink-0" style={{ backgroundColor: color }} />
                    <span className="flex-1 min-w-0">
                      <span className="block truncate text-sm text-gray-800 dark:text-white">{route.name}</span>
                      <span className="block text-xs text-gray-500 dark:text-gray-400">
                        {onOtherMap ? 'Different map' : `${route.waypoints.length} waypoints`}
                      </span>
                    </span>
                    {onStartRoute && onStopRoute ? (
                      <RunButton
                        running={activeRouteId === route.id}
                        label="Start"
                        onRun={() => onStartRoute(route.id)}
                        onStop={onStopRoute}
                        disabled={onOtherMap || route.waypoints.length === 0}
                        title={route.waypoints.length === 0 ? 'Add waypoints first' : undefined}
                      />
                    ) : activeRouteId === route.id && (
                      <span className="flex-shrink-0 px-2 py-0.5 bg-green-500 text-white text-xs rounded-full animate-pulse">
                        Active
                      </span>
                    )}
                  </label>
                );
              })
            )}
          </div>

          <div className="px-3 py-2 border-t border-gray-200 dark:border-gray-700">
            <label className="flex items-center gap-2 text-xs text-gray-600 dark:text-gray-300 cursor-pointer">
              <input type="checkbox" checked={showLabels} onChange={() => setShowLabels(!showLabels)} />
              <Tag className="w-3 h-3" />
              Show names on the map
            </label>
          </div>
        </div>
      ) : (
        <button
          onClick={() => setPanelOpen(true)}
          className="absolute top-3 left-3 z-10 px-3 h-10 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm bg-white dark:bg-gray-800 text-gray-700 dark:text-white hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center gap-2 text-sm font-medium"
          title="Show panel"
        >
          <PanelLeftOpen className="w-4 h-4" />
          {layers.find(({ id }) => id === layer)?.label}
        </button>
      )}

      {/* View controls */}
      <div className="absolute top-3 right-3 z-10 flex flex-col gap-2">
        <button
          onClick={onClose}
          className="bg-gray-900/80 hover:bg-gray-900 text-white w-10 h-10 rounded-lg shadow-sm transition-colors flex items-center justify-center"
          title="Exit fullscreen (Esc)"
        >
          <X className="w-5 h-5" />
        </button>
        <div className="w-full h-px bg-gray-600" />
        <button onClick={() => zoomAt(1.2)} className={controlButtonClasses} title="Zoom in">
          <ZoomIn className="w-4 h-4" />
        </button>
        <button onClick={() => zoomAt(1 / 1.2)} className={controlButtonClasses} title="Zoom out">
          <ZoomOut className="w-4 h-4" />
        </button>
        <button onClick={() => fitView(visiblePoints)} className={controlButtonClasses} title="Fit to what is shown">
          <Focus className="w-4 h-4" />
        </button>
        <button onClick={() => fitView([])} className={controlButtonClasses} title="Show the whole map">
          <RotateCcw className="w-4 h-4" />
        </button>
        {(onToggleNavPlan || onToggleLocalCostmap) && <div className="w-full h-px bg-gray-600" />}
        {onToggleNavPlan && (
          <>
            <button
              onClick={onToggleNavPlan}
              className={showNavPlan
                ? 'bg-green-500 hover:bg-green-600 text-white w-10 h-10 rounded-lg border border-green-600 shadow-sm transition-colors flex items-center justify-center'
                : controlButtonClasses}
              title={showNavPlan ? 'Hide planned path' : 'Show planned path'}
            >
              <Route className="w-4 h-4" />
            </button>
          </>
        )}
        {onToggleLocalCostmap && (
          <button
            onClick={onToggleLocalCostmap}
            className={showLocalCostmap
              ? 'bg-orange-500 hover:bg-orange-600 text-white w-10 h-10 rounded-lg border border-orange-600 shadow-sm transition-colors flex items-center justify-center'
              : controlButtonClasses}
            title={showLocalCostmap ? 'Hide local costmap' : 'Show local costmap'}
          >
            <Layers className="w-4 h-4" />
          </button>
        )}
      </div>

      {/* Nothing selected */}
      {occupancyGrid && visiblePoints.length === 0 && (
        <div className="absolute bottom-4 left-1/2 -translate-x-1/2 z-10 pointer-events-none">
          <div className="bg-gray-900/80 text-white text-sm px-3 py-2 rounded-lg shadow-lg">
            {emptyHint}
          </div>
        </div>
      )}

      {/* Map state */}
      {!connection.online ? (
        <div className="absolute inset-0 flex items-center justify-center pointer-events-none">
          <div className="text-center">
            <MapIcon className="w-12 h-12 mx-auto mb-2 text-gray-500" />
            <p className="text-sm text-gray-400">{t('robotOffline', 'robotDisconnected')}</p>
          </div>
        </div>
      ) : error ? (
        <div className="absolute inset-0 flex items-center justify-center pointer-events-none">
          <div className="bg-white dark:bg-gray-800 rounded-lg p-6 text-center shadow-lg max-w-sm pointer-events-auto">
            <MapIcon className="w-12 h-12 mx-auto mb-2 text-red-500" />
            <p className="text-sm text-red-500 mb-4">{error}</p>
            <button
              onClick={retry}
              className="w-full px-4 py-2 bg-blue-500 hover:bg-blue-600 text-white rounded-lg transition-colors text-sm font-medium"
            >
              Retry Loading Map
            </button>
          </div>
        </div>
      ) : isLoading && !occupancyGrid && (
        <div className="absolute inset-0 flex items-center justify-center pointer-events-none">
          <div className="bg-white dark:bg-gray-800 rounded-lg p-6 text-center shadow-lg">
            <div className="w-8 h-8 border-4 border-gray-300 border-t-blue-500 rounded-full animate-spin mb-3 mx-auto" />
            <p className="text-sm font-medium text-gray-700 dark:text-white">Loading map...</p>
          </div>
        </div>
      )}
    </div>
  );
}
