'use client';

import { useState, useEffect, useCallback, useRef } from 'react';
import { Widget } from './Widget';
import { Route, Play, Square, RefreshCw, Clock, MapPin } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { useRosMappingServices } from '@/hooks/ros/useRosMappingServices';
import useFollowWaypoints from '@/hooks/ros/useFollowWaypoints';
import { waypointsService, WaypointRouteWithWaypoints } from '@/services/waypoints';
import { useDashboard } from '@/contexts/DashboardContext';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { useActiveCommand, useCommandScreen } from '@/contexts/ActiveCommandContext';
import { cn } from '@/utils/cn';

// Helper to normalize map names for comparison
function normalizeMapName(name: string): string {
  const fileName = name.split('/').pop() || name;
  return fileName.replace(/\.db$/i, '').toLowerCase().trim();
}

// Format elapsed time as mm:ss
function formatElapsedTime(seconds: number): string {
  const mins = Math.floor(seconds / 60);
  const secs = seconds % 60;
  return `${mins}:${secs.toString().padStart(2, '0')}`;
}

interface RouteItemProps {
  route: WaypointRouteWithWaypoints;
  isSelected: boolean;
  isRunning: boolean;
  progress: { currentWaypointIndex: number; totalWaypoints: number; elapsedTime: number } | null;
  onSelect: () => void;
  disabled?: boolean;
}

function RouteItem({ route, isSelected, isRunning, progress, onSelect, disabled }: RouteItemProps) {
  const waypointCount = route.waypoints?.length || 0;

  return (
    <button
      onClick={onSelect}
      disabled={disabled}
      className={cn(
        "w-full text-left p-2 rounded-lg transition-all duration-200",
        "border border-transparent",
        "hover:bg-gray-50 dark:hover:bg-botbot-darker",
        isSelected && "bg-primary/10 border-primary dark:bg-primary/20",
        isRunning && "bg-green-50 border-green-500 dark:bg-green-900/20 dark:border-green-500",
        disabled && "opacity-50 cursor-not-allowed"
      )}
    >
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-2 min-w-0 flex-1">
          <div className={cn(
            "w-3 h-3 rounded-full border-2 flex-shrink-0",
            isSelected || isRunning
              ? "border-primary bg-primary dark:border-botbot-accent dark:bg-botbot-accent"
              : "border-gray-300 dark:border-gray-600"
          )} />
          <span className="font-medium truncate text-sm">{route.name}</span>
          {isRunning && (
            <span className="text-xs px-1.5 py-0.5 rounded bg-green-500 text-white flex-shrink-0">
              Running
            </span>
          )}
        </div>
        <span className="text-xs text-gray-500 dark:text-gray-400 flex-shrink-0 ml-2">
          {waypointCount} {waypointCount === 1 ? 'wp' : 'wps'}
        </span>
      </div>

      {/* Progress display when running */}
      {isRunning && progress && (
        <div className="mt-1.5 pl-5 flex items-center gap-3 text-xs text-gray-600 dark:text-gray-400">
          <span className="flex items-center gap-1">
            <MapPin className="w-3 h-3" />
            {progress.currentWaypointIndex + 1}/{progress.totalWaypoints}
          </span>
          <span className="flex items-center gap-1">
            <Clock className="w-3 h-3" />
            {formatElapsedTime(progress.elapsedTime)}
          </span>
        </div>
      )}
    </button>
  );
}

interface WaypointsWidgetProps {
  id: string;
  onRemove: (id: string) => void;
  onStartDrag?: (id: string) => void;
  onEndDrag?: (id: string) => void;
  initialPosition?: { x: number; y: number };
  initialSize?: { width: number; height: number };
  title?: string;
  props?: {
    title?: string;
  };
}

export function WaypointsWidget({
  id,
  onRemove,
  onStartDrag,
  onEndDrag,
  initialPosition,
  initialSize = { width: 350, height: 400 },
  title = 'Waypoints',
  props,
}: WaypointsWidgetProps) {
  const { t } = useLanguage();
  const { updateWidgetProps } = useDashboard();
  const { connectionStatus } = useRobotConnection();
  const { getCurrentDatabase, isConnected: rosConnected } = useRosMappingServices();
  const {
    startNavigation,
    cancelNavigation,
    status: navStatus,
    progress: navProgress,
    isConnected: navConnected
  } = useFollowWaypoints();
  const confirmNavigation = useConfirmNavigation();

  const [currentTitle, setCurrentTitle] = useState(props?.title || title);
  const [showSettings, setShowSettings] = useState(false);
  const [waypointRoutes, setWaypointRoutes] = useState<WaypointRouteWithWaypoints[]>([]);
  const [currentMapName, setCurrentMapName] = useState<string | null>(null);
  const [selectedRouteId, setSelectedRouteId] = useState<string | null>(null);
  const [activeRouteId, setActiveRouteId] = useState<string | null>(null);
  const [isLoading, setIsLoading] = useState(true);
  const [isRefreshing, setIsRefreshing] = useState(false);

  const isRobotConnected = connectionStatus === 'connected';

  // The hook's own status starts over when the dashboard is reopened; the
  // active command still knows the route this widget started
  const commandOrigin = `waypoints-widget-${id}`;
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(commandOrigin);
  const ownsRoute = isOwnedBy(commandOrigin);
  const isNavigating = navStatus === 'navigating' || ownsRoute;
  const runningRouteId = (ownsRoute ? command?.id : null) ?? activeRouteId;

  // Update dashboard context when settings change
  const updateSettings = (updates: { title?: string }) => {
    const newProps = { ...props, ...updates };
    updateWidgetProps(id, newProps);
    return newProps;
  };

  const handleTitleChange = (newTitle: string) => {
    setCurrentTitle(newTitle);
    updateSettings({ title: newTitle });
  };

  // Fetch waypoint routes from database
  const fetchRoutes = useCallback(async () => {
    try {
      const data = await waypointsService.getWaypointRoutes();
      setWaypointRoutes(data);

      // Check if any route is currently active
      const active = data.find(m => m.is_active);
      if (active) {
        setActiveRouteId(active.id);
        setSelectedRouteId(active.id);
      }
    } catch (error) {
      console.error('Failed to fetch waypoint routes:', error);
    }
  }, []);

  // Fetch current map name
  const fetchCurrentMap = useCallback(async () => {
    if (!rosConnected) {
      setCurrentMapName(null);
      return;
    }
    try {
      const mapName = await getCurrentDatabase();
      setCurrentMapName(mapName);
    } catch (error) {
      console.error('Failed to get current map:', error);
      setCurrentMapName(null);
    }
  }, [rosConnected, getCurrentDatabase]);

  // Initial load
  useEffect(() => {
    const load = async () => {
      setIsLoading(true);
      await Promise.all([fetchRoutes(), fetchCurrentMap()]);
      setIsLoading(false);
    };
    load();
  }, [fetchRoutes, fetchCurrentMap]);

  // Subscribe to waypoint route changes
  useEffect(() => {
    const channel = waypointsService.subscribeToWaypointRouteChanges(() => {
      fetchRoutes();
    });
    return () => {
      channel.unsubscribe();
    };
  }, [fetchRoutes]);

  // Refresh current map when connection changes
  useEffect(() => {
    if (rosConnected) {
      fetchCurrentMap();
    }
  }, [rosConnected, fetchCurrentMap]);

  // Handle navigation completion. A route that outlived a visit elsewhere ends
  // without the hook's status changing, so losing the command counts too.
  const ownedRouteRef = useRef(ownsRoute);
  useEffect(() => {
    const routeLost = ownedRouteRef.current && !ownsRoute;
    ownedRouteRef.current = ownsRoute;
    if (routeLost || navStatus === 'completed' || navStatus === 'cancelled' || navStatus === 'failed') {
      if (activeRouteId) {
        waypointsService.setActiveWaypointRoute(null).catch(console.error);
        setActiveRouteId(null);
      }
    }
  }, [navStatus, ownsRoute, activeRouteId]);

  // Filter routes by current map
  const filteredRoutes = waypointRoutes.filter(route => {
    if (!currentMapName || !route.map_name) return false;
    return normalizeMapName(route.map_name) === normalizeMapName(currentMapName);
  });

  // Get selected route
  const selectedRoute = filteredRoutes.find(m => m.id === selectedRouteId);

  // Handle refresh
  const handleRefresh = async () => {
    setIsRefreshing(true);
    await Promise.all([fetchRoutes(), fetchCurrentMap()]);
    setIsRefreshing(false);
  };

  // Handle start/stop
  const handleStartStop = async () => {
    if (isNavigating && runningRouteId) {
      cancelNavigation();
      await waypointsService.setActiveWaypointRoute(null);
      setActiveRouteId(null);
    } else if (selectedRoute && selectedRoute.waypoints.length > 0) {
      if (!(await confirmNavigation())) return;
      await waypointsService.resetWaypointsStatus(selectedRoute.id);
      await waypointsService.setActiveWaypointRoute(selectedRoute.id);
      setActiveRouteId(selectedRoute.id);

      const waypoints = selectedRoute.waypoints.map(wp => ({
        x: wp.x,
        y: wp.y,
        theta: wp.theta,
        id: wp.id,
      }));

      startNavigation(waypoints, undefined, {
        origin: commandOrigin, id: selectedRoute.id, label: selectedRoute.name,
      });
    }
  };

  // Determine button state
  const canStart = selectedRoute &&
    selectedRoute.waypoints.length > 0 &&
    isRobotConnected &&
    navConnected &&
    !isNavigating;
  const canStop = isNavigating && runningRouteId;

  return (
    <Widget
      id={id}
      title={
        <div className="flex items-center">
          <Route className="mr-2 w-4 h-4" />
          <span>{currentTitle}</span>
        </div>
      }
      onRemove={onRemove}
      onStartDrag={onStartDrag}
      onEndDrag={onEndDrag}
      initialPosition={initialPosition}
      initialSize={initialSize}
      minWidth={280}
      minHeight={300}
      onSettingsClick={() => setShowSettings(!showSettings)}
    >
      <div className="h-full flex flex-col overflow-hidden p-2">
        {/* Settings panel */}
        {showSettings && (
          <div className="bg-gray-100 dark:bg-botbot-darker rounded-md p-3 mb-2 text-sm flex-shrink-0">
            <div>
              <label className="block text-gray-700 dark:text-gray-300 mb-1">
                Widget Name
              </label>
              <input
                type="text"
                value={currentTitle}
                onChange={(e) => handleTitleChange(e.target.value)}
                className="w-full p-2 border rounded-md dark:bg-botbot-dark dark:border-botbot-darker"
                placeholder="Enter widget name"
              />
            </div>
          </div>
        )}

        {/* Refresh button */}
        <div className="flex justify-end mb-2 flex-shrink-0">
          <button
            onClick={handleRefresh}
            disabled={isRefreshing}
            className={cn(
              "p-1.5 rounded-md transition-all duration-200",
              "hover:bg-gray-100 dark:hover:bg-botbot-darker",
              isRefreshing && "animate-spin"
            )}
            title="Refresh waypoints"
          >
            <RefreshCw className="w-4 h-4" />
          </button>
        </div>

        {/* Route list */}
        <div className="flex-1 overflow-y-auto min-h-0 space-y-1">
          {isLoading ? (
            <div className="flex items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400">
              Loading...
            </div>
          ) : !isRobotConnected ? (
            <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
              <Route className="w-6 h-6 mb-1 opacity-50" />
              <span>{t('waypointsPage', 'connectToViewWaypoints')}</span>
            </div>
          ) : !currentMapName ? (
            <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
              <Route className="w-6 h-6 mb-1 opacity-50" />
              <span>{t('waypointsPage', 'loadMapToSeeWaypoints')}</span>
            </div>
          ) : filteredRoutes.length === 0 ? (
            <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
              <Route className="w-6 h-6 mb-1 opacity-50" />
              <span>{t('waypointsPage', 'noWaypointsForMap')}</span>
            </div>
          ) : (
            filteredRoutes.map(route => (
              <RouteItem
                key={route.id}
                route={route}
                isSelected={selectedRouteId === route.id}
                isRunning={runningRouteId === route.id && isNavigating}
                // Progress is only known while this widget has been open since the start
                progress={runningRouteId === route.id && navStatus === 'navigating' ? {
                  currentWaypointIndex: navProgress.currentWaypointIndex,
                  totalWaypoints: navProgress.totalWaypoints,
                  elapsedTime: navProgress.elapsedTime,
                } : null}
                onSelect={() => !isNavigating && setSelectedRouteId(route.id)}
                disabled={isNavigating && runningRouteId !== route.id}
              />
            ))
          )}
        </div>

        {/* Start/Stop button */}
        <div className="flex-shrink-0 pt-2 mt-auto border-t border-gray-100 dark:border-gray-800">
          <button
            onClick={handleStartStop}
            disabled={!canStart && !canStop}
            className={cn(
              "w-full py-2 px-4 rounded-lg font-medium text-sm transition-all duration-200",
              "flex items-center justify-center gap-2",
              canStop
                ? "bg-red-500 hover:bg-red-600 text-white"
                : canStart
                  ? "bg-primary hover:bg-primary/90 text-white dark:bg-botbot-accent dark:hover:bg-botbot-accent/90"
                  : "bg-gray-200 text-gray-400 cursor-not-allowed dark:bg-gray-700 dark:text-gray-500"
            )}
          >
            {canStop ? (
              <>
                <Square className="w-4 h-4" />
                Stop Route
              </>
            ) : (
              <>
                <Play className="w-4 h-4" />
                Start Route
              </>
            )}
          </button>
        </div>
      </div>
    </Widget>
  );
}
