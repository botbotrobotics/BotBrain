'use client';

import { memo, useState, useEffect, useCallback, useRef, useImperativeHandle, forwardRef } from 'react';
import Container from '@/components/ui/container';
import { MapPin, Navigation2, Square, RefreshCw, Lock, Route, Play, Clock, ChevronUp, ChevronDown } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { useRosMappingServices } from '@/hooks/ros/useRosMappingServices';
import useNav2Waypoints from '@/hooks/ros/useNav2Waypoints';
import useFollowWaypoints from '@/hooks/ros/useFollowWaypoints';
import { placesService, Place } from '@/services/places';
import { waypointsService, WaypointRouteWithWaypoints } from '@/services/waypoints';
import { cn } from '@/utils/cn';
import { useControlPermission } from '@/hooks/useControlPermission';
import { useNotifications } from '@/contexts/NotificationsContext';
import { useActiveWaypoint } from '@/contexts/ActiveWaypointContext';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { useActiveCommand, useCommandScreen } from '@/contexts/ActiveCommandContext';

// Screens these tabs register as the origin of their commands
const PLACES_ORIGIN = 'cockpit-places';
const WAYPOINTS_ORIGIN = 'cockpit-waypoints';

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

// ─── Place Item ─────────────────────────────────────────────────────────────

interface PlaceItemProps {
  place: Place;
  isSelected: boolean;
  isNavigating: boolean;
  onSelect: () => void;
  onNavigate: () => void;
  onStop: () => void;
  disabled?: boolean;
  canControl: boolean;
}

function PlaceItem({ place, isSelected, isNavigating, onSelect, onNavigate, onStop, disabled, canControl }: PlaceItemProps) {
  return (
    <div
      role="button"
      tabIndex={0}
      onClick={disabled ? undefined : onSelect}
      onKeyDown={(e) => { if (!disabled && (e.key === 'Enter' || e.key === ' ')) { e.preventDefault(); onSelect(); } }}
      className={cn(
        "w-full text-left p-2 rounded-lg transition-all duration-200 cursor-pointer",
        "border border-transparent",
        "hover:bg-gray-50 dark:hover:bg-botbot-darker",
        isSelected && !isNavigating && "bg-primary/10 border-primary dark:bg-primary/20",
        isNavigating && "bg-green-50 border-green-500 dark:bg-green-900/20 dark:border-green-500",
        disabled && "opacity-50 cursor-not-allowed"
      )}
    >
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-2 min-w-0 flex-1">
          <MapPin className={cn(
            "w-3 h-3 flex-shrink-0",
            isNavigating ? "text-green-500" : isSelected ? "text-primary dark:text-botbot-accent" : "text-amber-500"
          )} />
          <span className="font-medium truncate text-sm">{place.name}</span>
          {isNavigating && (
            <span className="text-xs px-1.5 py-0.5 rounded bg-green-500 text-white flex-shrink-0">
              Going...
            </span>
          )}
        </div>
        {isNavigating ? (
          <button
            onClick={(e) => { e.stopPropagation(); onStop(); }}
            className="flex items-center gap-1 px-2 py-1 rounded-md bg-red-500 hover:bg-red-600 text-white text-xs font-medium transition-colors"
          >
            <Square className="w-3 h-3" />
            Stop
          </button>
        ) : (
          <button
            onClick={(e) => { e.stopPropagation(); onNavigate(); }}
            disabled={disabled || !canControl}
            title={!canControl ? 'Control permission required' : undefined}
            className={cn(
              "flex items-center gap-1 px-2 py-1 rounded-md text-xs font-medium transition-colors",
              disabled || !canControl
                ? "bg-gray-200 text-gray-400 cursor-not-allowed dark:bg-gray-700 dark:text-gray-500"
                : "bg-green-500 hover:bg-green-600 text-white"
            )}
          >
            {!canControl ? <Lock className="w-3 h-3" /> : <Navigation2 className="w-3 h-3" />}
            Go to
          </button>
        )}
      </div>
      <div className="text-xs text-gray-500 dark:text-gray-400 pl-5 mt-1">
        ({place.x.toFixed(2)}, {place.y.toFixed(2)})
      </div>
    </div>
  );
}

// ─── Route Item ─────────────────────────────────────────────────────────────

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
          {waypointCount} {waypointCount === 1 ? 'waypoint' : 'waypoints'}
        </span>
      </div>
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

// ─── Places Content ─────────────────────────────────────────────────────────

interface ContentRef {
  refresh: () => Promise<void>;
}

const PlacesContent = forwardRef<ContentRef>(function PlacesContent(_props, ref) {
  const { t } = useLanguage();
  const { connectionStatus } = useRobotConnection();
  const { getCurrentDatabase, isConnected: rosConnected } = useRosMappingServices();
  const { publishSingleGoal, cancelNavigation } = useNav2Waypoints();
  const confirmNavigation = useConfirmNavigation();
  const { canControl } = useControlPermission();
  const { dispatch: notificationDispatch } = useNotifications();
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(PLACES_ORIGIN);

  const [places, setPlaces] = useState<Place[]>([]);
  const [currentMapName, setCurrentMapName] = useState<string | null>(null);
  const [selectedPlaceId, setSelectedPlaceId] = useState<string | null>(null);
  const [isLoading, setIsLoading] = useState(true);

  // The place this tab sent the robot to, also after the tab was reopened
  const navigatingToPlaceId = isOwnedBy(PLACES_ORIGIN) && command?.kind === 'place' ? command.id : null;
  const isNavigating = navigatingToPlaceId !== null;

  const isRobotConnected = connectionStatus === 'connected';

  const fetchPlaces = useCallback(async () => {
    try {
      const data = await placesService.getPlaces();
      setPlaces(data);
    } catch (error) {
      console.error('Failed to fetch places:', error);
    }
  }, []);

  const fetchCurrentMap = useCallback(async () => {
    if (!rosConnected) { setCurrentMapName(null); return; }
    try {
      const mapName = await getCurrentDatabase();
      setCurrentMapName(mapName);
    } catch (error) {
      console.error('Failed to get current map:', error);
      setCurrentMapName(null);
    }
  }, [rosConnected, getCurrentDatabase]);

  useEffect(() => {
    const load = async () => {
      setIsLoading(true);
      await Promise.all([fetchPlaces(), fetchCurrentMap()]);
      setIsLoading(false);
    };
    load();
  }, [fetchPlaces, fetchCurrentMap]);

  useEffect(() => {
    const channel = placesService.subscribeToPlaceChanges(() => { fetchPlaces(); });
    return () => { channel.unsubscribe(); };
  }, [fetchPlaces]);

  useEffect(() => { if (rosConnected) fetchCurrentMap(); }, [rosConnected, fetchCurrentMap]);

  const handleRefresh = useCallback(async () => {
    await Promise.all([fetchPlaces(), fetchCurrentMap()]);
  }, [fetchPlaces, fetchCurrentMap]);

  useImperativeHandle(ref, () => ({ refresh: handleRefresh }), [handleRefresh]);

  const filteredPlaces = places.filter(place => {
    if (!currentMapName || !place.map_name) return false;
    return normalizeMapName(place.map_name) === normalizeMapName(currentMapName);
  });

  const navigateToPlace = async (place: Place) => {
    if (currentMapName && place.map_name) {
      if (normalizeMapName(currentMapName) !== normalizeMapName(place.map_name)) {
        notificationDispatch({ type: 'ADD_NOTIFICATION', payload: { type: 'error', title: 'Wrong map', message: `This place requires map "${place.map_name}". Switch maps first.` } });
        return;
      }
    }
    if (!(await confirmNavigation())) return;
    if (navigatingToPlaceId) cancelNavigation();
    const success = publishSingleGoal(place.x, place.y, place.theta, {
      kind: 'place', origin: PLACES_ORIGIN, id: place.id, label: place.name,
    });
    if (success) {
      notificationDispatch({ type: 'ADD_NOTIFICATION', payload: { type: 'success', title: 'Navigation started', message: `Going to "${place.name}"` } });
    } else {
      notificationDispatch({ type: 'ADD_NOTIFICATION', payload: { type: 'error', title: 'Navigation failed', message: 'Could not start navigation' } });
    }
  };

  const stopNavigation = () => {
    cancelNavigation();
    notificationDispatch({ type: 'ADD_NOTIFICATION', payload: { type: 'info', title: 'Navigation stopped', message: 'Navigation has been cancelled' } });
  };

  return (
    <div className="flex-1 overflow-y-auto min-h-0 space-y-1">
      {isLoading ? (
        <div className="flex items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400">Loading...</div>
      ) : !isRobotConnected ? (
        <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
          <MapPin className="w-6 h-6 mb-1 opacity-50" /><span>{t('waypointsPage', 'connectToViewPlaces')}</span>
        </div>
      ) : !currentMapName ? (
        <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
          <MapPin className="w-6 h-6 mb-1 opacity-50" /><span>{t('waypointsPage', 'loadMapToSeePlaces')}</span>
        </div>
      ) : filteredPlaces.length === 0 ? (
        <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
          <MapPin className="w-6 h-6 mb-1 opacity-50" /><span>{t('waypointsPage', 'noPlacesForMap')}</span>
        </div>
      ) : (
        filteredPlaces.map(place => (
          <PlaceItem
            key={place.id}
            place={place}
            isSelected={selectedPlaceId === place.id}
            isNavigating={navigatingToPlaceId === place.id && isNavigating}
            onSelect={() => setSelectedPlaceId(place.id)}
            onNavigate={() => navigateToPlace(place)}
            onStop={stopNavigation}
            disabled={isNavigating && navigatingToPlaceId !== place.id}
            canControl={canControl}
          />
        ))
      )}
    </div>
  );
});

// ─── Waypoints Content ──────────────────────────────────────────────────────

const WaypointsContent = forwardRef<ContentRef>(function WaypointsContent(_props, ref) {
  const { t } = useLanguage();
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
  const {
    setRouteWaypoints,
    setCurrentWaypointIndex,
    setIsRouteActive,
    clearRoute
  } = useActiveWaypoint();
  const { canControl } = useControlPermission();
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(WAYPOINTS_ORIGIN);

  const [waypointRoutes, setWaypointRoutes] = useState<WaypointRouteWithWaypoints[]>([]);
  const [currentMapName, setCurrentMapName] = useState<string | null>(null);
  const [selectedRouteId, setSelectedRouteId] = useState<string | null>(null);
  const [activeRouteId, setActiveRouteId] = useState<string | null>(null);
  const [isLoading, setIsLoading] = useState(true);

  const isRobotConnected = connectionStatus === 'connected';
  // The hook's own status starts over when the tab is reopened; the active
  // command still knows the route this tab started
  const ownsRoute = isOwnedBy(WAYPOINTS_ORIGIN);
  const isNavigating = navStatus === 'navigating' || ownsRoute;
  const runningRouteId = (ownsRoute ? command?.id : null) ?? activeRouteId;

  const fetchRoutes = useCallback(async () => {
    try {
      const data = await waypointsService.getWaypointRoutes();
      setWaypointRoutes(data);
      const active = data.find(m => m.is_active);
      if (active) {
        setActiveRouteId(active.id);
        setSelectedRouteId(active.id);
      }
    } catch (error) {
      console.error('Failed to fetch waypoint routes:', error);
    }
  }, []);

  const fetchCurrentMap = useCallback(async () => {
    if (!rosConnected) { setCurrentMapName(null); return; }
    try {
      const mapName = await getCurrentDatabase();
      setCurrentMapName(mapName);
    } catch (error) {
      console.error('Failed to get current map:', error);
      setCurrentMapName(null);
    }
  }, [rosConnected, getCurrentDatabase]);

  useEffect(() => {
    const load = async () => {
      setIsLoading(true);
      await Promise.all([fetchRoutes(), fetchCurrentMap()]);
      setIsLoading(false);
    };
    load();
  }, [fetchRoutes, fetchCurrentMap]);

  useEffect(() => {
    const channel = waypointsService.subscribeToWaypointRouteChanges(() => { fetchRoutes(); });
    return () => { channel.unsubscribe(); };
  }, [fetchRoutes]);

  useEffect(() => { if (rosConnected) fetchCurrentMap(); }, [rosConnected, fetchCurrentMap]);

  useEffect(() => {
    if (navStatus === 'navigating') setCurrentWaypointIndex(navProgress.currentWaypointIndex);
  }, [navProgress.currentWaypointIndex, navStatus, setCurrentWaypointIndex]);

  // A route that outlived a tab switch ends without the hook's status changing,
  // so losing the command counts as the end too
  const ownedRouteRef = useRef(ownsRoute);
  useEffect(() => {
    const routeLost = ownedRouteRef.current && !ownsRoute;
    ownedRouteRef.current = ownsRoute;
    if (routeLost || navStatus === 'completed' || navStatus === 'cancelled' || navStatus === 'failed') {
      clearRoute();
      if (activeRouteId) {
        waypointsService.setActiveWaypointRoute(null).catch(console.error);
        setActiveRouteId(null);
      }
    }
  }, [navStatus, ownsRoute, activeRouteId, clearRoute]);

  const handleRefresh = useCallback(async () => {
    await Promise.all([fetchRoutes(), fetchCurrentMap()]);
  }, [fetchRoutes, fetchCurrentMap]);

  useImperativeHandle(ref, () => ({ refresh: handleRefresh }), [handleRefresh]);

  const filteredRoutes = waypointRoutes.filter(route => {
    if (!currentMapName || !route.map_name) return false;
    return normalizeMapName(route.map_name) === normalizeMapName(currentMapName);
  });

  const selectedRoute = filteredRoutes.find(m => m.id === selectedRouteId);

  const handleStartStop = async () => {
    if (isNavigating && runningRouteId) {
      cancelNavigation();
      clearRoute();
      await waypointsService.setActiveWaypointRoute(null);
      setActiveRouteId(null);
    } else if (selectedRoute && selectedRoute.waypoints.length > 0) {
      if (!(await confirmNavigation())) return;
      await waypointsService.resetWaypointsStatus(selectedRoute.id);
      await waypointsService.setActiveWaypointRoute(selectedRoute.id);
      setActiveRouteId(selectedRoute.id);

      const waypoints = selectedRoute.waypoints.map(wp => ({
        x: wp.x, y: wp.y, theta: wp.theta, id: wp.id,
      }));

      setRouteWaypoints(waypoints);
      setIsRouteActive(true);
      setCurrentWaypointIndex(0);
      startNavigation(waypoints, undefined, {
        origin: WAYPOINTS_ORIGIN, id: selectedRoute.id, label: selectedRoute.name,
      });
    }
  };

  const canStart = selectedRoute &&
    selectedRoute.waypoints.length > 0 &&
    isRobotConnected &&
    navConnected &&
    !isNavigating &&
    canControl;
  const canStop = isNavigating && runningRouteId && canControl;

  return (
    <>
      <div className="flex-1 overflow-y-auto min-h-0 space-y-1">
        {isLoading ? (
          <div className="flex items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400">Loading...</div>
        ) : !isRobotConnected ? (
          <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
            <Route className="w-6 h-6 mb-1 opacity-50" /><span>{t('waypointsPage', 'connectToViewWaypoints')}</span>
          </div>
        ) : !currentMapName ? (
          <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
            <Route className="w-6 h-6 mb-1 opacity-50" /><span>{t('waypointsPage', 'loadMapToSeeWaypoints')}</span>
          </div>
        ) : filteredRoutes.length === 0 ? (
          <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
            <Route className="w-6 h-6 mb-1 opacity-50" /><span>{t('waypointsPage', 'noWaypointsForMap')}</span>
          </div>
        ) : (
          filteredRoutes.map(route => (
            <RouteItem
              key={route.id}
              route={route}
              isSelected={selectedRouteId === route.id}
              isRunning={runningRouteId === route.id && isNavigating}
              // Progress is only known while this tab has been open since the start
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
      <div className="flex-shrink-0 pt-2 border-t border-gray-100 dark:border-gray-800">
        <button
          onClick={handleStartStop}
          disabled={!canStart && !canStop}
          title={!canControl ? 'Control permission required' : undefined}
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
          {!canControl ? (
            <><Lock className="w-4 h-4" />{t('waypointsPage', 'controlDisabled')}</>
          ) : canStop ? (
            <><Square className="w-4 h-4" />{t('waypointsPage', 'stopRoute')}</>
          ) : (
            <><Play className="w-4 h-4" />{t('waypointsPage', 'startRoute')}</>
          )}
        </button>
      </div>
    </>
  );
});

// ─── Combined Panel ─────────────────────────────────────────────────────────

type TabType = 'places' | 'waypoints';

interface PlacesWaypointsPanelProps {
  isCollapsed?: boolean;
  onCollapseChange?: (collapsed: boolean) => void;
}

function PlacesWaypointsPanelImpl({ isCollapsed = false, onCollapseChange }: PlacesWaypointsPanelProps) {
  const { t } = useLanguage();
  const [activeTab, setActiveTab] = useState<TabType>('places');
  const [isRefreshing, setIsRefreshing] = useState(false);
  const placesRef = useRef<ContentRef>(null);
  const waypointsRef = useRef<ContentRef>(null);

  const handleRefresh = async () => {
    setIsRefreshing(true);
    if (activeTab === 'places') {
      await placesRef.current?.refresh();
    } else {
      await waypointsRef.current?.refresh();
    }
    setIsRefreshing(false);
  };

  const handleExpand = () => onCollapseChange?.(false);
  const handleCollapse = () => onCollapseChange?.(true);

  if (isCollapsed) {
    return (
      <div className="w-full flex items-center gap-2 bg-white dark:bg-botbot-dark rounded-default-border border border-gray-200 dark:border-black px-3 py-2">
        <MapPin className="w-4 h-4 text-amber-500" />
        <span className="text-sm font-medium">{t('waypointsPage', 'placesAndWaypoints')}</span>
        <div className="flex-1" />
        <button
          onClick={handleExpand}
          className="flex-shrink-0 p-2 rounded-full hover:bg-gray-100 dark:hover:bg-botbot-darker transition-colors"
          title="Expand"
        >
          <ChevronUp className="w-4 h-4 text-gray-500 dark:text-gray-400" />
        </button>
      </div>
    );
  }

  return (
    <Container
      title={
        <div className="flex gap-1 bg-gray-100 dark:bg-botbot-darker rounded-lg p-0.5">
          <button
            onClick={() => setActiveTab('places')}
            className={cn(
              "flex items-center gap-1.5 py-1 px-3 rounded-md text-sm font-medium transition-colors",
              activeTab === 'places'
                ? "bg-white dark:bg-botbot-dark text-primary dark:text-botbot-accent shadow-sm"
                : "text-gray-500 dark:text-gray-400 hover:text-gray-700 dark:hover:text-gray-200"
            )}
          >
            <MapPin className="w-4 h-4" />
            Places
          </button>
          <button
            onClick={() => setActiveTab('waypoints')}
            className={cn(
              "flex items-center gap-1.5 py-1 px-3 rounded-md text-sm font-medium transition-colors",
              activeTab === 'waypoints'
                ? "bg-white dark:bg-botbot-dark text-primary dark:text-botbot-accent shadow-sm"
                : "text-gray-500 dark:text-gray-400 hover:text-gray-700 dark:hover:text-gray-200"
            )}
          >
            <Route className="w-4 h-4" />
            Waypoints
          </button>
        </div>
      }
      className="h-full !flex !flex-col"
      customContentClasses="!p-2 flex-1 min-h-0 flex flex-col overflow-hidden"
      customActions={
        <div className="flex items-center gap-1">
          <button
            onClick={handleRefresh}
            disabled={isRefreshing}
            className={cn(
              "p-1.5 rounded-md transition-all duration-200",
              "hover:bg-gray-100 dark:hover:bg-botbot-darker",
              isRefreshing && "animate-spin"
            )}
            title={`Refresh ${activeTab}`}
          >
            <RefreshCw className="w-4 h-4" />
          </button>
          <button
            onClick={handleCollapse}
            className="p-1.5 rounded-lg hover:bg-gray-100 dark:hover:bg-botbot-dark transition-colors"
            title="Collapse"
          >
            <ChevronDown className="w-4 h-4 text-gray-500 dark:text-gray-400" />
          </button>
        </div>
      }
    >
      {activeTab === 'places' ? (
        <PlacesContent ref={placesRef} />
      ) : (
        <WaypointsContent ref={waypointsRef} />
      )}
    </Container>
  );
}

export default memo(PlacesWaypointsPanelImpl);
