'use client';

import { useState, useEffect, useCallback, useRef } from 'react';
import {
  MapPin,
  Navigation2,
  Square,
  Route,
  Play,
  Clock,
  Lock,
  RefreshCw,
} from 'lucide-react';
import { motion, AnimatePresence } from 'framer-motion';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useRosMappingServices } from '@/hooks/ros/useRosMappingServices';
import useNav2Waypoints from '@/hooks/ros/useNav2Waypoints';
import useFollowWaypoints from '@/hooks/ros/useFollowWaypoints';
import { placesService, Place } from '@/services/places';
import {
  waypointsService,
  WaypointRouteWithWaypoints,
} from '@/services/waypoints';
import { useControlPermission } from '@/hooks/useControlPermission';
import { useNotifications } from '@/contexts/NotificationsContext';
import { useActiveWaypoint } from '@/contexts/ActiveWaypointContext';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { useActiveCommand, useCommandScreen } from '@/contexts/ActiveCommandContext';
import { cn } from '@/utils/cn';
import {
  GlassCard,
  GlassPillButton,
  EmptyState,
  StatusChip,
} from './MobileGlass';

type SubTab = 'places' | 'waypoints';

// Screens these tabs register as the origin of their commands
const PLACES_ORIGIN = 'mobile-places';
const WAYPOINTS_ORIGIN = 'mobile-waypoints';

function normalizeMapName(name: string): string {
  const fileName = name.split('/').pop() || name;
  return fileName.replace(/\.db$/i, '').toLowerCase().trim();
}

function formatElapsed(seconds: number): string {
  const m = Math.floor(seconds / 60);
  const s = seconds % 60;
  return `${m}:${s.toString().padStart(2, '0')}`;
}

function SubTabSwitcher({
  active,
  onChange,
  onRefresh,
  refreshing,
}: {
  active: SubTab;
  onChange: (t: SubTab) => void;
  onRefresh: () => void;
  refreshing: boolean;
}) {
  return (
    <div className="flex items-center gap-2 mb-3">
      <div className="relative flex items-center gap-1 p-0.5 rounded-full
        bg-white/5 border border-white/10 backdrop-blur-sm">
        {(['places', 'waypoints'] as SubTab[]).map((key) => {
          const isActive = active === key;
          const Icon = key === 'places' ? MapPin : Route;
          return (
            <button
              key={key}
              onClick={() => onChange(key)}
              className={cn(
                'relative flex items-center gap-1.5 h-7 px-3 rounded-full text-[11px] font-semibold transition-colors',
                isActive ? 'text-white' : 'text-white/55'
              )}
            >
              {isActive && (
                <motion.div
                  layoutId="places-subtab-pill"
                  className="absolute inset-0 rounded-full
                    bg-[linear-gradient(135deg,rgba(186,85,255,0.5)_0%,rgba(138,43,226,0.5)_100%)]
                    border border-white/25
                    shadow-[0_0_14px_rgba(186,85,255,0.4),inset_0_1px_0_rgba(255,255,255,0.2)]"
                  transition={{ type: 'spring', damping: 26, stiffness: 320 }}
                />
              )}
              <span className="relative flex items-center gap-1.5">
                <Icon className="w-3.5 h-3.5" />
                {key === 'places' ? 'Places' : 'Routes'}
              </span>
            </button>
          );
        })}
      </div>
      <div className="flex-1" />
      <button
        onClick={onRefresh}
        disabled={refreshing}
        className="w-8 h-8 rounded-full flex items-center justify-center
          bg-white/8 border border-white/15 text-white/75
          hover:bg-white/14 active:scale-95 transition-transform"
        title="Refresh"
      >
        <RefreshCw className={cn('w-3.5 h-3.5', refreshing && 'animate-spin')} />
      </button>
    </div>
  );
}

function MobilePlaceItem({
  place,
  isSelected,
  isNavigating,
  disabled,
  canControl,
  onSelect,
  onGo,
  onStop,
}: {
  place: Place;
  isSelected: boolean;
  isNavigating: boolean;
  disabled: boolean;
  canControl: boolean;
  onSelect: () => void;
  onGo: () => void;
  onStop: () => void;
}) {
  const state = isNavigating ? 'active' : isSelected ? 'selected' : 'idle';
  return (
    <GlassCard
      state={state}
      onClick={disabled ? undefined : onSelect}
      className={cn('p-3', disabled && 'opacity-40')}
    >
      <div className="flex items-center gap-2.5">
        <div
          className={cn(
            'flex-shrink-0 w-8 h-8 rounded-xl flex items-center justify-center border',
            isNavigating
              ? 'bg-emerald-500/30 border-emerald-400/50 shadow-[0_0_10px_rgba(34,197,94,0.4)]'
              : isSelected
                ? 'bg-botbot-purple/40 border-botbot-purple/60 shadow-[0_0_10px_rgba(186,85,255,0.35)]'
                : 'bg-white/10 border-white/15'
          )}
        >
          <MapPin
            className={cn(
              'w-4 h-4',
              isNavigating
                ? 'text-emerald-200'
                : isSelected
                  ? 'text-white'
                  : 'text-amber-300'
            )}
          />
        </div>

        <div className="min-w-0 flex-1">
          <div className="flex items-center gap-1.5">
            <span className="text-white text-sm font-semibold truncate">
              {place.name}
            </span>
            {isNavigating && <StatusChip tone="success" pulse>Going</StatusChip>}
          </div>
          <div className="text-white/45 text-[10.5px] tabular-nums mt-0.5">
            {place.x.toFixed(2)}, {place.y.toFixed(2)}
          </div>
        </div>

        {isNavigating ? (
          <GlassPillButton
            size="sm"
            variant="danger"
            onClick={(e) => {
              e.stopPropagation();
              onStop();
            }}
          >
            <Square className="w-3 h-3" />
            Stop
          </GlassPillButton>
        ) : (
          <GlassPillButton
            size="sm"
            variant={canControl ? 'success' : 'muted'}
            disabled={disabled || !canControl}
            title={!canControl ? 'Control permission required' : undefined}
            onClick={(e) => {
              e.stopPropagation();
              if (canControl) onGo();
            }}
          >
            {!canControl ? (
              <Lock className="w-3 h-3" />
            ) : (
              <Navigation2 className="w-3 h-3" />
            )}
            Go
          </GlassPillButton>
        )}
      </div>
    </GlassCard>
  );
}

function PlacesList() {
  const { connectionStatus } = useRobotConnection();
  const { getCurrentDatabase, isConnected: rosConnected } =
    useRosMappingServices();
  const { publishSingleGoal, cancelNavigation } = useNav2Waypoints();
  const confirmNavigation = useConfirmNavigation();
  const { canControl } = useControlPermission();
  const { dispatch: notify } = useNotifications();
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(PLACES_ORIGIN);

  const [places, setPlaces] = useState<Place[]>([]);
  const [mapName, setMapName] = useState<string | null>(null);
  const [selectedId, setSelectedId] = useState<string | null>(null);
  const [loading, setLoading] = useState(true);

  // The place this tab sent the robot to, also after the tab was reopened
  const navId = isOwnedBy(PLACES_ORIGIN) && command?.kind === 'place' ? command.id : null;
  const isNavigating = navId !== null;

  const connected = connectionStatus === 'connected';

  const fetchPlaces = useCallback(async () => {
    try {
      const d = await placesService.getPlaces();
      setPlaces(d);
    } catch (e) {
      console.error(e);
    }
  }, []);

  const fetchMap = useCallback(async () => {
    if (!rosConnected) {
      setMapName(null);
      return;
    }
    try {
      setMapName(await getCurrentDatabase());
    } catch {
      setMapName(null);
    }
  }, [rosConnected, getCurrentDatabase]);

  useEffect(() => {
    const run = async () => {
      setLoading(true);
      await Promise.all([fetchPlaces(), fetchMap()]);
      setLoading(false);
    };
    run();
  }, [fetchPlaces, fetchMap]);

  useEffect(() => {
    const ch = placesService.subscribeToPlaceChanges(() => fetchPlaces());
    return () => {
      ch.unsubscribe();
    };
  }, [fetchPlaces]);

  useEffect(() => {
    if (rosConnected) fetchMap();
  }, [rosConnected, fetchMap]);

  const filtered = places.filter(
    (p) =>
      mapName &&
      p.map_name &&
      normalizeMapName(p.map_name) === normalizeMapName(mapName)
  );

  const go = async (p: Place) => {
    if (mapName && p.map_name && normalizeMapName(mapName) !== normalizeMapName(p.map_name)) {
      notify({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: 'Wrong map',
          message: `Requires map "${p.map_name}".`,
        },
      });
      return;
    }
    if (!(await confirmNavigation())) return;
    if (navId) cancelNavigation();
    const ok = publishSingleGoal(p.x, p.y, p.theta, {
      kind: 'place',
      origin: PLACES_ORIGIN,
      id: p.id,
      label: p.name,
    });
    if (ok) {
      notify({
        type: 'ADD_NOTIFICATION',
        payload: { type: 'success', title: 'Going', message: `Going to "${p.name}"` },
      });
    } else {
      notify({
        type: 'ADD_NOTIFICATION',
        payload: { type: 'error', title: 'Failed', message: 'Could not start navigation' },
      });
    }
  };

  const stop = () => {
    cancelNavigation();
  };

  if (loading) {
    return (
      <div className="py-6 text-center text-white/50 text-xs">Loading…</div>
    );
  }
  if (!connected)
    return <EmptyState Icon={MapPin} title="Connect to robot" hint="Places will appear once connected" />;
  if (!mapName)
    return <EmptyState Icon={MapPin} title="Load a map" hint="No active map detected" />;
  if (filtered.length === 0)
    return <EmptyState Icon={MapPin} title="No places" hint="Create places in the map editor" />;

  return (
    <div className="flex flex-col gap-2">
      {filtered.map((p) => (
        <MobilePlaceItem
          key={p.id}
          place={p}
          isSelected={selectedId === p.id}
          isNavigating={navId === p.id && isNavigating}
          disabled={isNavigating && navId !== p.id}
          canControl={canControl}
          onSelect={() => setSelectedId(p.id)}
          onGo={() => go(p)}
          onStop={stop}
        />
      ))}
    </div>
  );
}

function MobileRouteItem({
  route,
  isSelected,
  isRunning,
  progress,
  disabled,
  onSelect,
}: {
  route: WaypointRouteWithWaypoints;
  isSelected: boolean;
  isRunning: boolean;
  progress: { currentWaypointIndex: number; totalWaypoints: number; elapsedTime: number } | null;
  disabled: boolean;
  onSelect: () => void;
}) {
  const count = route.waypoints?.length || 0;
  const state = isRunning ? 'active' : isSelected ? 'selected' : 'idle';
  const pct =
    isRunning && progress && progress.totalWaypoints > 0
      ? (progress.currentWaypointIndex / progress.totalWaypoints) * 100
      : 0;
  return (
    <GlassCard
      state={state}
      onClick={disabled ? undefined : onSelect}
      className={cn('p-3', disabled && 'opacity-40')}
    >
      <div className="flex items-center gap-2.5">
        <div
          className={cn(
            'flex-shrink-0 w-8 h-8 rounded-xl flex items-center justify-center border',
            isRunning
              ? 'bg-emerald-500/30 border-emerald-400/50 shadow-[0_0_10px_rgba(34,197,94,0.4)]'
              : isSelected
                ? 'bg-botbot-purple/40 border-botbot-purple/60 shadow-[0_0_10px_rgba(186,85,255,0.35)]'
                : 'bg-white/10 border-white/15'
          )}
        >
          <Route
            className={cn(
              'w-4 h-4',
              isRunning
                ? 'text-emerald-200'
                : isSelected
                  ? 'text-white'
                  : 'text-white/70'
            )}
          />
        </div>
        <div className="min-w-0 flex-1">
          <div className="flex items-center gap-1.5">
            <span className="text-white text-sm font-semibold truncate">
              {route.name}
            </span>
            {isRunning && <StatusChip tone="success" pulse>Running</StatusChip>}
          </div>
          <div className="text-white/45 text-[10.5px] mt-0.5">
            {count} {count === 1 ? 'waypoint' : 'waypoints'}
          </div>
        </div>
      </div>
      {isRunning && progress && (
        <div className="mt-2.5">
          <div className="flex items-center justify-between text-white/65 text-[10.5px] mb-1">
            <span className="flex items-center gap-1">
              <MapPin className="w-3 h-3" />
              {progress.currentWaypointIndex + 1}/{progress.totalWaypoints}
            </span>
            <span className="flex items-center gap-1 tabular-nums">
              <Clock className="w-3 h-3" />
              {formatElapsed(progress.elapsedTime)}
            </span>
          </div>
          <div className="h-1 rounded-full bg-white/10 overflow-hidden">
            <div
              className="h-full bg-emerald-400 shadow-[0_0_8px_rgba(34,197,94,0.6)]"
              style={{ width: `${pct}%`, transition: 'width 0.5s' }}
            />
          </div>
        </div>
      )}
    </GlassCard>
  );
}

function WaypointsList() {
  const { connectionStatus } = useRobotConnection();
  const { getCurrentDatabase, isConnected: rosConnected } =
    useRosMappingServices();
  const {
    startNavigation,
    cancelNavigation,
    status: navStatus,
    progress: navProgress,
    isConnected: navConnected,
  } = useFollowWaypoints();
  const confirmNavigation = useConfirmNavigation();
  const { setRouteWaypoints, setCurrentWaypointIndex, setIsRouteActive, clearRoute } =
    useActiveWaypoint();
  const { canControl } = useControlPermission();
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(WAYPOINTS_ORIGIN);

  const [routes, setRoutes] = useState<WaypointRouteWithWaypoints[]>([]);
  const [mapName, setMapName] = useState<string | null>(null);
  const [selectedId, setSelectedId] = useState<string | null>(null);
  const [activeId, setActiveId] = useState<string | null>(null);
  const [loading, setLoading] = useState(true);

  const connected = connectionStatus === 'connected';
  // The hook's own status starts over when the tab is reopened; the active
  // command still knows the route this tab started
  const ownsRoute = isOwnedBy(WAYPOINTS_ORIGIN);
  const isNav = navStatus === 'navigating' || ownsRoute;
  const runningId = (ownsRoute ? command?.id : null) ?? activeId;

  const fetchRoutes = useCallback(async () => {
    try {
      const d = await waypointsService.getWaypointRoutes();
      setRoutes(d);
      const active = d.find((r) => r.is_active);
      if (active) {
        setActiveId(active.id);
        setSelectedId(active.id);
      }
    } catch (e) {
      console.error(e);
    }
  }, []);

  const fetchMap = useCallback(async () => {
    if (!rosConnected) {
      setMapName(null);
      return;
    }
    try {
      setMapName(await getCurrentDatabase());
    } catch {
      setMapName(null);
    }
  }, [rosConnected, getCurrentDatabase]);

  useEffect(() => {
    const run = async () => {
      setLoading(true);
      await Promise.all([fetchRoutes(), fetchMap()]);
      setLoading(false);
    };
    run();
  }, [fetchRoutes, fetchMap]);

  useEffect(() => {
    const ch = waypointsService.subscribeToWaypointRouteChanges(() =>
      fetchRoutes()
    );
    return () => {
      ch.unsubscribe();
    };
  }, [fetchRoutes]);

  useEffect(() => {
    if (rosConnected) fetchMap();
  }, [rosConnected, fetchMap]);

  useEffect(() => {
    if (navStatus === 'navigating')
      setCurrentWaypointIndex(navProgress.currentWaypointIndex);
  }, [navProgress.currentWaypointIndex, navStatus, setCurrentWaypointIndex]);

  // A route that outlived a tab switch ends without the hook's status changing,
  // so losing the command counts as the end too
  const ownedRouteRef = useRef(ownsRoute);
  useEffect(() => {
    const routeLost = ownedRouteRef.current && !ownsRoute;
    ownedRouteRef.current = ownsRoute;
    if (
      routeLost ||
      navStatus === 'completed' ||
      navStatus === 'cancelled' ||
      navStatus === 'failed'
    ) {
      clearRoute();
      if (activeId) {
        waypointsService.setActiveWaypointRoute(null).catch(console.error);
        setActiveId(null);
      }
    }
  }, [navStatus, ownsRoute, activeId, clearRoute]);

  const filtered = routes.filter(
    (r) =>
      mapName &&
      r.map_name &&
      normalizeMapName(r.map_name) === normalizeMapName(mapName)
  );
  const selected = filtered.find((r) => r.id === selectedId);

  const handleStartStop = async () => {
    if (isNav && runningId) {
      cancelNavigation();
      clearRoute();
      await waypointsService.setActiveWaypointRoute(null);
      setActiveId(null);
      return;
    }
    if (!selected || selected.waypoints.length === 0) return;
    if (!(await confirmNavigation())) return;
    await waypointsService.resetWaypointsStatus(selected.id);
    await waypointsService.setActiveWaypointRoute(selected.id);
    setActiveId(selected.id);
    const wps = selected.waypoints.map((wp) => ({
      x: wp.x,
      y: wp.y,
      theta: wp.theta,
      id: wp.id,
    }));
    setRouteWaypoints(wps);
    setIsRouteActive(true);
    setCurrentWaypointIndex(0);
    startNavigation(wps, undefined, {
      origin: WAYPOINTS_ORIGIN,
      id: selected.id,
      label: selected.name,
    });
  };

  const canStart =
    selected && selected.waypoints.length > 0 && connected && navConnected && !isNav && canControl;
  const canStop = isNav && !!runningId && canControl;

  return (
    <div className="flex flex-col gap-2">
      {loading ? (
        <div className="py-6 text-center text-white/50 text-xs">Loading…</div>
      ) : !connected ? (
        <EmptyState Icon={Route} title="Connect to robot" />
      ) : !mapName ? (
        <EmptyState Icon={Route} title="Load a map" />
      ) : filtered.length === 0 ? (
        <EmptyState Icon={Route} title="No routes" hint="Create routes in the map editor" />
      ) : (
        filtered.map((r) => (
          <MobileRouteItem
            key={r.id}
            route={r}
            isSelected={selectedId === r.id}
            isRunning={runningId === r.id && isNav}
            // Progress is only known while this tab has been open since the start
            progress={
              runningId === r.id && navStatus === 'navigating'
                ? {
                    currentWaypointIndex: navProgress.currentWaypointIndex,
                    totalWaypoints: navProgress.totalWaypoints,
                    elapsedTime: navProgress.elapsedTime,
                  }
                : null
            }
            disabled={isNav && runningId !== r.id}
            onSelect={() => !isNav && setSelectedId(r.id)}
          />
        ))
      )}

      {filtered.length > 0 && (
        <div className="pt-1 sticky bottom-0">
          <GlassPillButton
            size="lg"
            variant={canStop ? 'danger' : canStart ? 'primary' : 'muted'}
            disabled={!canStart && !canStop}
            title={!canControl ? 'Control permission required' : undefined}
            onClick={handleStartStop}
            className="w-full"
          >
            {!canControl ? (
              <>
                <Lock className="w-4 h-4" />
                Control Disabled
              </>
            ) : canStop ? (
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
          </GlassPillButton>
        </div>
      )}
    </div>
  );
}

export default function MobilePlacesTab() {
  const [subTab, setSubTab] = useState<SubTab>('places');
  const [refreshing, setRefreshing] = useState(false);

  const handleRefresh = async () => {
    setRefreshing(true);
    // brief visual tick — underlying components refetch via realtime subscriptions
    setTimeout(() => setRefreshing(false), 600);
  };

  return (
    <div className="flex flex-col pb-3">
      <SubTabSwitcher
        active={subTab}
        onChange={setSubTab}
        onRefresh={handleRefresh}
        refreshing={refreshing}
      />
      <AnimatePresence mode="wait">
        <motion.div
          key={subTab}
          initial={{ opacity: 0, y: 4 }}
          animate={{ opacity: 1, y: 0 }}
          exit={{ opacity: 0, y: -4 }}
          transition={{ duration: 0.15 }}
        >
          {subTab === 'places' ? <PlacesList /> : <WaypointsList />}
        </motion.div>
      </AnimatePresence>
    </div>
  );
}
