'use client';

import { useState, useRef, useEffect, useMemo, useCallback } from 'react';
import Container from '@/components/ui/container';
import RosCameraImg from '@/components/ros-camera-img';
import { Menu, X, Map as MapIcon, Plus, Play, Square, Edit2, Trash2, Save, Check, Navigation2, Route, Loader2, MapPin, Spline, Pencil, Minus, Undo2, Eraser, Flag, CornerUpRight, ChevronDown, Maximize2 } from 'lucide-react';
import WaypointMapView, { PathTool, ROUTE_COMMAND_ORIGIN } from '@/components/waypoint-map-view';
import WaypointsFullscreenMap from '@/components/waypoints-fullscreen-map';
import { waypointsService, WaypointRouteWithWaypoints } from '@/services/waypoints';
import { placesService, Place } from '@/services/places';
import { pathsService, DrawnPath } from '@/services/paths';
import { useSupabase } from '@/contexts/SupabaseProvider';
import useNav2Waypoints from '@/hooks/ros/useNav2Waypoints';
import useFollowPath from '@/hooks/ros/useFollowPath';
import useMapPose from '@/hooks/ros/useMapPose';
import { simplifyPath, buildFollowPathPoses, pathLengthM, distanceToPath, PathPoint } from '@/utils/pathGeometry';
import { useNotifications } from '@/contexts/NotificationsContext';
import { usePersistedState } from '@/hooks/usePersistedState';
import { useRosMappingServices } from '@/hooks/ros/useRosMappingServices';
import { useMapWaypointCompatibility, normalizeMapName } from '@/hooks/useMapWaypointCompatibility';
import { WaypointMapWarningBanner } from '@/components/waypoint-map-warning-banner';
import { ConfirmModal } from '@/components/dashboard/ConfirmModal';
import { useLanguage } from '@/contexts/LanguageContext';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { useActiveCommand, useCommandScreen } from '@/contexts/ActiveCommandContext';
import { auditLogger } from '@/utils/audit-logger';

// Force dynamic rendering to prevent static generation issues
export const dynamic = 'force-dynamic';

// How far the robot may be from a path before following it is worth a warning
const PATH_START_WARN_DISTANCE_M = 1.5;

// Screen this page registers as the origin of its place and path commands
const COMMAND_ORIGIN = 'waypoints-page';

// The route with its active flag cleared, for local state once the robot stops
// running it
const asInactive = (route: WaypointRouteWithWaypoints): WaypointRouteWithWaypoints =>
  route.is_active ? { ...route, is_active: false } : route;

// The collapsible lists in the left panel. All three open at once leaves each
// a third of the height, so which are expanded is the operator's choice and is
// remembered between visits.
type SidebarSection = 'routes' | 'places' | 'paths';
const OPEN_SECTIONS_KEY = 'waypoints.openSections';
const DEFAULT_OPEN_SECTIONS: SidebarSection[] = ['routes'];

// Routes, places and paths are coordinates on one specific map, so the lists
// only show what belongs to the map the robot has loaded. With no map loaded
// (or no robot connected) nothing matches.
function isOnMap(itemMapName: string | null | undefined, loadedMapName: string | null): boolean {
  if (!itemMapName || !loadedMapName) return false;
  return normalizeMapName(itemMapName) === normalizeMapName(loadedMapName);
}

interface Waypoint {
  id: string;
  x: number;
  y: number;
  theta: number;
  order_index: number;
  is_reached?: boolean | null;
  mission_id: string;
  created_at: string | null;
  updated_at: string | null;
  reached_at: string | null;
}

export default function Waypoints() {
  const [showLeftPanel, setShowLeftPanel] = useState(false);
  const [openSections, setOpenSections] = useState<SidebarSection[]>(DEFAULT_OPEN_SECTIONS);
  const [showRightPanel, setShowRightPanel] = useState(false);
  const [allWaypointRoutes, setAllWaypointRoutes] = useState<WaypointRouteWithWaypoints[]>([]);
  const [waypointRoutes, setWaypointRoutes] = useState<WaypointRouteWithWaypoints[]>([]);
  const [selectedRoute, setSelectedRoute] = useState<WaypointRouteWithWaypoints | null>(null);
  const [activeRouteId, setActiveRouteId] = useState<string | null>(null);
  const [isCreatingRoute, setIsCreatingRoute] = useState(false);
  const [newRouteName, setNewRouteName] = useState('');
  const [editingRouteId, setEditingRouteId] = useState<string | null>(null);
  const [editingRouteName, setEditingRouteName] = useState('');
  const [showNavPlan, setShowNavPlan] = useState(true);
  // Shared by the editor map and the fullscreen map, and kept across visits
  const [showLocalCostmap, setShowLocalCostmap] = usePersistedState<boolean>('waypoints-map-show-local-costmap', false);
  const [isMapFullscreen, setIsMapFullscreen] = useState(false);
  const [isLoading, setIsLoading] = useState(true);
  const [isSaving, setIsSaving] = useState(false);

  // Places state
  const [places, setPlaces] = useState<Place[]>([]);
  const [selectedPlace, setSelectedPlace] = useState<Place | null>(null);
  const [isPlaceAddMode, setIsPlaceAddMode] = useState(false);
  const [tempPlacePosition, setTempPlacePosition] = useState<{ x: number; y: number; theta: number } | null>(null);
  const [newPlaceName, setNewPlaceName] = useState('');
  const [editingPlaceId, setEditingPlaceId] = useState<string | null>(null);
  const [editingPlaceName, setEditingPlaceName] = useState('');
  const [navigatingToPlaceId, setNavigatingToPlaceId] = useState<string | null>(null);
  const [isPlacesLoading, setIsPlacesLoading] = useState(false);

  // Paths state (lines drawn on the map and handed straight to the controller)
  const [paths, setPaths] = useState<DrawnPath[]>([]);
  const [selectedPathId, setSelectedPathId] = useState<string | null>(null);
  const [isPathDrawMode, setIsPathDrawMode] = useState(false);
  const [pathTool, setPathTool] = useState<PathTool>('freehand');
  // The line being drawn, kept as the strokes that built it so the last one
  // can be taken back without unpicking the rest
  const [draftStrokes, setDraftStrokes] = useState<PathPoint[][]>([]);
  // Set when the draft started life as an existing path being extended
  const [continuePathId, setContinuePathId] = useState<string | null>(null);
  const [newPathName, setNewPathName] = useState('');
  const [editingPathId, setEditingPathId] = useState<string | null>(null);
  const [editingPathName, setEditingPathName] = useState('');
  const [followingPathId, setFollowingPathId] = useState<string | null>(null);
  const [isPathsLoading, setIsPathsLoading] = useState(false);

  // Delete confirmation state
  const [pendingDeleteRoute, setPendingDeleteRoute] = useState<{ id: string; name: string } | null>(null);
  const [pendingDeletePlace, setPendingDeletePlace] = useState<{ id: string; name: string } | null>(null);
  const [pendingDeletePath, setPendingDeletePath] = useState<{ id: string; name: string } | null>(null);

  // Which lists are expanded, remembered locally. Read after mount rather than
  // in the initial state so the server and the first client render agree.
  const sectionsHydratedRef = useRef(false);
  useEffect(() => {
    try {
      const stored = window.localStorage.getItem(OPEN_SECTIONS_KEY);
      if (stored) {
        const parsed = JSON.parse(stored);
        if (Array.isArray(parsed)) {
          setOpenSections(parsed.filter((s): s is SidebarSection =>
            s === 'routes' || s === 'places' || s === 'paths'));
        }
      }
    } catch {
      // Private browsing, blocked storage: the defaults are fine
    }
    sectionsHydratedRef.current = true;
  }, []);

  useEffect(() => {
    if (!sectionsHydratedRef.current) return;
    try {
      window.localStorage.setItem(OPEN_SECTIONS_KEY, JSON.stringify(openSections));
    } catch {
      // Nothing to do if it cannot be stored
    }
  }, [openSections]);

  const isSectionOpen = (section: SidebarSection) => openSections.includes(section);

  const toggleSection = (section: SidebarSection) =>
    setOpenSections(prev => prev.includes(section)
      ? prev.filter(s => s !== section)
      : [...prev, section]);

  // Starting work in a list expands it, so its form is never hidden behind a
  // collapsed header
  const openSection = (section: SidebarSection) =>
    setOpenSections(prev => prev.includes(section) ? prev : [...prev, section]);

  const [currentWaypointCount, setCurrentWaypointCount] = useState(0);
  const { user } = useSupabase();
  const { dispatch: notificationDispatch } = useNotifications();
  const { t } = useLanguage();
  useEffect(() => {
    // Set page title
    document.title = t('pageTitles', 'waypoints');
  }, [t]);
  const { getCurrentDatabase, isConnected: rosConnected } = useRosMappingServices();

  // Navigation hook for places
  const { publishSingleGoal, cancelNavigation, isNavigating } = useNav2Waypoints();
  const confirmNavigation = useConfirmNavigation();

  // Robot pose in the map frame, to warn before sending a path the robot is
  // nowhere near
  const robotMapPose = useMapPose();

  // Nav2 FollowPath action - drives a drawn path exactly as drawn, straight to
  // the controller, with no global planner in between
  const {
    followPath,
    cancelPath,
    status: followPathStatus,
    progress: followPathProgress,
    error: followPathError,
    isActionServerAvailable: isFollowPathAvailable,
  } = useFollowPath();

  // The hooks' state starts over when the page is reopened; the active command
  // still knows a place or path this page sent
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(COMMAND_ORIGIN);
  const ownedCommand = isOwnedBy(COMMAND_ORIGIN) ? command : null;
  const ownsPlace = ownedCommand?.kind === 'place';
  const ownsPath = ownedCommand?.kind === 'path';
  const isPlaceNavigating = isNavigating || ownsPlace;

  useEffect(() => {
    if (!ownedCommand?.id) return;
    const id = ownedCommand.id;
    if (ownedCommand.kind === 'place') setNavigatingToPlaceId(prev => prev ?? id);
    if (ownedCommand.kind === 'path') setFollowingPathId(prev => prev ?? id);
  }, [ownedCommand]);

  // The same for a route, which the map view sends under an origin of its own.
  // Restored only when the command changes, so the page's Stop, which clears
  // the route just before the map view cancels it, doesn't bring it back.
  const routeCommand = isOwnedBy(ROUTE_COMMAND_ORIGIN) ? command : null;
  const ownsRoute = routeCommand !== null;
  useEffect(() => {
    if (!routeCommand?.id) return;
    const id = routeCommand.id;
    setActiveRouteId(prev => prev ?? id);
  }, [routeCommand]);

  // Route the robot is running, read by the route loading below
  const runningRouteIdRef = useRef<string | null>(null);
  useEffect(() => {
    runningRouteIdRef.current = activeRouteId ?? routeCommand?.id ?? null;
  }, [activeRouteId, routeCommand]);

  // The database flag is cleared when a route stops, but the loaded routes keep
  // their copy, and a route still flagged active reads as paused with a Resume
  // that actually starts it over
  const clearActiveRouteFlags = useCallback(() => {
    setSelectedRoute(prev => (prev ? asInactive(prev) : prev));
    setWaypointRoutes(prev => prev.map(asInactive));
    setAllWaypointRoutes(prev => prev.map(asInactive));
  }, []);

  // A route that outlived the page ends without the map view seeing it end:
  // cancelled from another screen, replaced by another command, or finished
  const ownedRouteRef = useRef(ownsRoute);
  useEffect(() => {
    const routeLost = ownedRouteRef.current && !ownsRoute;
    ownedRouteRef.current = ownsRoute;
    if (!routeLost) return;
    setActiveRouteId(null);
    clearActiveRouteFlags();
    waypointsService.setActiveWaypointRoute(null).catch(console.error);
  }, [ownsRoute, clearActiveRouteFlags]);

  // Map-waypoint route compatibility check
  const {
    currentMapName,
    isCompatible: isMapCompatible,
    switchToWaypointMap,
    isRobotConnected
  } = useMapWaypointCompatibility(selectedRoute?.map_name || null);
  const [isSwitchingMap, setIsSwitchingMap] = useState(false);

  const handleSwitchMap = async () => {
    setIsSwitchingMap(true);
    try {
      const success = await switchToWaypointMap();
      if (success) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'success',
            title: t('waypointsPage', 'mapSwitched'),
            message: t('waypointsPage', 'loadedMap').replace('{name}', selectedRoute?.map_name?.replace(/\.db$/i, '') || '')
          }
        });
      }
    } catch (error) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToSwitchMap'),
          message: t('waypointsPage', 'couldNotLoadMap')
        }
      });
    } finally {
      setIsSwitchingMap(false);
    }
  };

  // Load waypoint routes from Supabase on mount
  useEffect(() => {
    if (!user) return;

    const loadRoutes = async () => {
      try {
        setIsLoading(true);
        const data = await waypointsService.getWaypointRoutes();

        // Clean up stale is_active states on page load
        // A route marked as active in DB is stale unless the robot is still
        // running it: a route goes on after the page is closed
        const activeRoute = data.find((m: WaypointRouteWithWaypoints) => m.is_active);
        if (activeRoute && activeRoute.id !== runningRouteIdRef.current) {
          console.log('Found stale active waypoint route on page load, deactivating:', activeRoute.name);
          try {
            await waypointsService.setActiveWaypointRoute(null);
            // Update the local data to reflect the deactivation
            activeRoute.is_active = false;
          } catch (error) {
            console.error('Failed to deactivate stale waypoint route:', error);
          }
        }

        // Narrowed to the loaded map by the effect below
        setAllWaypointRoutes(data);
      } catch (error) {
        console.error('Failed to load waypoint routes:', error);
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'failedToLoadRoutes'),
            message: t('waypointsPage', 'pleaseRefresh')
          }
        });
      } finally {
        setIsLoading(false);
      }
    };

    loadRoutes();
    
    // Subscribe to real-time changes
    const subscription = waypointsService.subscribeToWaypointRouteChanges(() => {
      loadRoutes();
    });
    
    return () => {
      subscription.unsubscribe();
    };
  }, [user]);

  // Only list the routes recorded on the loaded map. Kept apart from the load
  // above so a map change doesn't re-run its stale is_active cleanup.
  useEffect(() => {
    const mapRoutes = allWaypointRoutes.filter(route => isOnMap(route.map_name, currentMapName));
    setWaypointRoutes(mapRoutes);

    // Keep the selection if it is still on this map, otherwise fall back to
    // the route the robot is running, the active one or the first one
    setSelectedRoute(prev => {
      if (prev && mapRoutes.some(route => route.id === prev.id)) return prev;
      const runningRouteId = runningRouteIdRef.current;
      return (
        mapRoutes.find(route => route.id === runningRouteId) ||
        mapRoutes.find(route => route.is_active) ||
        mapRoutes[0] ||
        null
      );
    });
  }, [allWaypointRoutes, currentMapName]);

  // Load places from Supabase
  useEffect(() => {
    if (!user) return;

    const loadPlaces = async () => {
      try {
        setIsPlacesLoading(true);
        if (!currentMapName) {
          setPlaces([]);
          return;
        }
        const data = await placesService.getPlaces();
        setPlaces(data.filter(place => isOnMap(place.map_name, currentMapName)));
      } catch (error) {
        console.error('Failed to load places:', error);
      } finally {
        setIsPlacesLoading(false);
      }
    };

    loadPlaces();

    // Subscribe to real-time changes
    const subscription = placesService.subscribeToPlaceChanges(() => {
      loadPlaces();
    });

    return () => {
      subscription.unsubscribe();
    };
  }, [user, currentMapName]);

  // Load paths from Supabase (same map filter as places: a drawn line only
  // means anything on the map it was drawn on)
  useEffect(() => {
    if (!user) return;

    const loadPaths = async () => {
      try {
        setIsPathsLoading(true);
        if (!currentMapName) {
          setPaths([]);
          return;
        }
        const data = await pathsService.getPaths();
        setPaths(data.filter(path => isOnMap(path.map_name, currentMapName)));
      } catch (error) {
        console.error('Failed to load paths:', error);
      } finally {
        setIsPathsLoading(false);
      }
    };

    loadPaths();

    // Subscribe to real-time changes
    const subscription = pathsService.subscribeToPathChanges(() => {
      loadPaths();
    });

    return () => {
      subscription.unsubscribe();
    };
  }, [user, currentMapName]);

  // React to the outcome of a FollowPath goal
  useEffect(() => {
    if (!followingPathId) return;

    const path = paths.find(p => p.id === followingPathId);
    const pathName = path?.name || 'path';

    if (followPathStatus === 'completed') {
      setFollowingPathId(null);
      auditLogger.logPathFollowCompleted(followingPathId, pathName);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'pathFollowCompleted'),
          message: t('waypointsPage', 'pathFollowCompletedMessage').replace('{name}', pathName)
        }
      });
    } else if (followPathStatus === 'failed') {
      setFollowingPathId(null);
      auditLogger.logPathFollowFailed(followingPathId, pathName, followPathError || 'unknown error');
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'pathFollowFailed'),
          message: followPathError || t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } else if (followPathStatus === 'cancelled') {
      setFollowingPathId(null);
    }
  }, [followPathStatus, followingPathId]);

  // A path that outlived a visit elsewhere ends without the hook's status
  // changing, so losing the command counts as the end too
  const ownedPathRef = useRef(ownsPath);
  useEffect(() => {
    const pathLost = ownedPathRef.current && !ownsPath;
    ownedPathRef.current = ownsPath;
    if (pathLost && followPathStatus !== 'following') setFollowingPathId(null);
  }, [ownsPath, followPathStatus]);

  // Every tool hands back a stroke to add to the draft. Freehand arrives as
  // raw mouse samples and wants thinning; line and curve points were each
  // placed deliberately, so they are kept as they are.
  const handlePathStroke = (points: PathPoint[], tool: PathTool) => {
    const stroke = tool === 'freehand' ? simplifyPath(points) : points;
    if (stroke.length === 0) return;
    setDraftStrokes(strokes => [...strokes, stroke]);
  };

  const undoLastStroke = () => setDraftStrokes(strokes => strokes.slice(0, -1));

  const clearDraft = () => setDraftStrokes([]);

  // Stop adding to the line and name it. The draft stays put -- "Continue"
  // picks the tools back up where they left off.
  const finishPathDrawing = () => setIsPathDrawMode(false);

  const startPathDrawing = () => {
    openSection('paths');
    setSelectedPlace(null);
    setIsPathDrawMode(true);
    setDraftStrokes([]);
    setContinuePathId(null);
    setNewPathName('');
    setSelectedPathId(null);
    // Both modes claim the same clicks on the map
    setIsPlaceAddMode(false);
    setTempPlacePosition(null);
  };

  // Reopen a saved path as the draft, to add to the far end of it
  const continueSavedPath = (path: DrawnPath) => {
    openSection('paths');
    setSelectedPlace(null);
    setIsPathDrawMode(true);
    setDraftStrokes([path.points]);
    setContinuePathId(path.id);
    setNewPathName(path.name);
    setSelectedPathId(path.id);
    setIsPlaceAddMode(false);
    setTempPlacePosition(null);
  };

  const cancelPathDrawing = () => {
    setIsPathDrawMode(false);
    setDraftStrokes([]);
    setContinuePathId(null);
    setNewPathName('');
  };

  const savePath = async () => {
    if (draftPathPoints.length < 2) return;
    if (!continuePathId && !newPathName.trim()) return;

    try {
      setIsSaving(true);

      // Extending a path that already exists: only its geometry changed, and
      // it already carries the map it was drawn on.
      if (continuePathId) {
        const updated = await pathsService.updatePath(continuePathId, { points: draftPathPoints });
        setPaths(paths.map(p => p.id === continuePathId ? updated : p));
        setSelectedPathId(updated.id);
        setDraftStrokes([]);
        setContinuePathId(null);
        setNewPathName('');

        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'success',
            title: t('waypointsPage', 'pathExtended'),
            message: t('waypointsPage', 'pathExtendedMessage').replace('{name}', updated.name)
          }
        });
        return;
      }

      let mapName: string | null = null;
      if (rosConnected) {
        try {
          mapName = await getCurrentDatabase();
        } catch (error) {
          console.warn('Could not get current map:', error);
        }
      }

      if (!mapName) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'cannotCreatePath'),
            message: t('waypointsPage', 'noMapLoaded')
          }
        });
        return;
      }

      const newPath = await pathsService.createPath({
        name: newPathName.trim(),
        map_name: mapName,
        points: draftPathPoints
      });

      setPaths([newPath, ...paths]);
      setSelectedPathId(newPath.id);
      setDraftStrokes([]);
      setNewPathName('');
      setIsPathDrawMode(false);

      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'pathCreated'),
          message: t('waypointsPage', 'pathCreatedMessage').replace('{name}', newPath.name)
        }
      });
    } catch (error) {
      console.error('Failed to create path:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToCreatePath'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const updatePath = async (pathId: string) => {
    if (!editingPathName.trim()) return;

    try {
      setIsSaving(true);
      const updated = await pathsService.updatePath(pathId, { name: editingPathName.trim() });

      setPaths(paths.map(p => p.id === pathId ? updated : p));
      setEditingPathId(null);
      setEditingPathName('');

      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'pathUpdated'),
          message: t('waypointsPage', 'pathUpdatedMessage').replace('{name}', updated.name)
        }
      });
    } catch (error) {
      console.error('Failed to update path:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToUpdatePath'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const deletePath = async (pathId: string) => {
    try {
      setIsSaving(true);
      await pathsService.deletePath(pathId);

      setPaths(paths.filter(p => p.id !== pathId));
      if (selectedPathId === pathId) {
        setSelectedPathId(null);
      }
      if (followingPathId === pathId) {
        cancelPath();
        setFollowingPathId(null);
      }

      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'pathDeleted'),
          message: t('waypointsPage', 'pathDeletedMessage')
        }
      });
    } catch (error) {
      console.error('Failed to delete path:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToDeletePath'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const startFollowingPath = async (path: DrawnPath) => {
    // Check map compatibility - the coordinates only mean something on the map
    // the line was drawn on
    if (currentMapName && path.map_name) {
      const normalizedCurrent = currentMapName.replace(/\.db$/i, '');
      const normalizedPath = path.map_name.replace(/\.db$/i, '');
      if (normalizedCurrent !== normalizedPath) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'wrongMap'),
            message: t('waypointsPage', 'pathWrongMapMessage').replace('{name}', path.map_name)
          }
        });
        return;
      }
    }

    if (!isFollowPathAvailable) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'followPathUnavailable'),
          message: t('waypointsPage', 'followPathUnavailableMessage')
        }
      });
      return;
    }

    // The controller picks up the path at the pose nearest the robot and has no
    // planner to get it there, so a path drawn across the room is one it will
    // refuse. Warn rather than block -- the pose estimate may be stale, and the
    // operator can see where the robot is.
    if (robotMapPose) {
      const distance = distanceToPath(robotMapPose, path.points);
      if (distance > PATH_START_WARN_DISTANCE_M) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'warning',
            title: t('waypointsPage', 'pathFarFromRobot'),
            message: t('waypointsPage', 'pathFarFromRobotMessage').replace('{distance}', distance.toFixed(1))
          }
        });
      }
    }

    // Stored points are sparse (they are the drawn shape, simplified); the
    // controller needs them dense and oriented along the direction of travel.
    const poses = buildFollowPathPoses(path.points);

    if (poses.length < 2) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'pathFollowFailed'),
          message: t('waypointsPage', 'pathTooShort')
        }
      });
      return;
    }

    if (!(await confirmNavigation())) return;

    if (!followPath(poses, { meta: { origin: COMMAND_ORIGIN, id: path.id, label: path.name } })) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'pathFollowFailed'),
          message: followPathError || t('waypointsPage', 'pleaseTryAgain')
        }
      });
      return;
    }

    setFollowingPathId(path.id);
    setSelectedPathId(path.id);
    auditLogger.logPathFollowStarted(path.id, path.name, poses.length, pathLengthM(path.points));

    notificationDispatch({
      type: 'ADD_NOTIFICATION',
      payload: {
        type: 'success',
        title: t('waypointsPage', 'pathFollowStarted'),
        message: t('waypointsPage', 'pathFollowStartedMessage').replace('{name}', path.name)
      }
    });
  };

  const stopFollowingPath = () => {
    const path = paths.find(p => p.id === followingPathId);
    cancelPath();
    if (path) {
      auditLogger.logPathFollowCancelled(path.id, path.name);
    }
    setFollowingPathId(null);

    notificationDispatch({
      type: 'ADD_NOTIFICATION',
      payload: {
        type: 'success',
        title: t('waypointsPage', 'pathFollowStopped'),
        message: t('waypointsPage', 'pathFollowStoppedMessage')
      }
    });
  };

  // Clear navigating state when navigation stops
  useEffect(() => {
    if (!isPlaceNavigating && navigatingToPlaceId) {
      // Navigation ended (completed or cancelled)
      setNavigatingToPlaceId(null);
    }
  }, [isPlaceNavigating, navigatingToPlaceId]);

  const createPlace = async () => {
    if (!newPlaceName.trim() || !tempPlacePosition) return;

    try {
      setIsSaving(true);
      let mapName: string | null = null;
      if (rosConnected) {
        try {
          mapName = await getCurrentDatabase();
        } catch (error) {
          console.warn('Could not get current map:', error);
        }
      }

      if (!mapName) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'cannotCreatePlace'),
            message: t('waypointsPage', 'noMapLoaded')
          }
        });
        return;
      }

      const newPlace = await placesService.createPlace({
        name: newPlaceName.trim(),
        map_name: mapName,
        x: tempPlacePosition.x,
        y: tempPlacePosition.y,
        theta: tempPlacePosition.theta
      });

      setPlaces([newPlace, ...places]);
      setNewPlaceName('');
      setTempPlacePosition(null);
      setIsPlaceAddMode(false);

      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'placeCreated'),
          message: t('waypointsPage', 'placeCreatedMessage').replace('{name}', newPlace.name)
        }
      });
    } catch (error) {
      console.error('Failed to create place:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToCreatePlace'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const updatePlace = async (placeId: string) => {
    if (!editingPlaceName.trim()) return;

    try {
      setIsSaving(true);
      const updated = await placesService.updatePlace(placeId, {
        name: editingPlaceName.trim()
      });

      setPlaces(places.map(p => p.id === placeId ? updated : p));
      setEditingPlaceId(null);
      setEditingPlaceName('');

      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'placeUpdated'),
          message: t('waypointsPage', 'placeUpdatedMessage').replace('{name}', updated.name)
        }
      });
    } catch (error) {
      console.error('Failed to update place:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToUpdatePlace'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const deletePlace = async (placeId: string) => {
    try {
      setIsSaving(true);
      await placesService.deletePlace(placeId);

      setPlaces(places.filter(p => p.id !== placeId));
      if (selectedPlace?.id === placeId) {
        setSelectedPlace(null);
      }
      if (navigatingToPlaceId === placeId) {
        cancelNavigation();
        setNavigatingToPlaceId(null);
      }

      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'placeDeleted'),
          message: t('waypointsPage', 'placeDeletedMessage')
        }
      });
    } catch (error) {
      console.error('Failed to delete place:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToDeletePlace'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const navigateToPlace = async (place: Place) => {
    // Check map compatibility
    if (currentMapName && place.map_name) {
      const normalizedCurrent = currentMapName.replace(/\.db$/i, '');
      const normalizedPlace = place.map_name.replace(/\.db$/i, '');
      if (normalizedCurrent !== normalizedPlace) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'wrongMap'),
            message: t('waypointsPage', 'wrongMapMessage').replace('{name}', place.map_name)
          }
        });
        return;
      }
    }

    if (!(await confirmNavigation())) return;

    // If already navigating, cancel first (auto-switch)
    if (navigatingToPlaceId) {
      cancelNavigation();
    }

    setNavigatingToPlaceId(place.id);
    const success = publishSingleGoal(place.x, place.y, place.theta, {
      kind: 'place', origin: COMMAND_ORIGIN, id: place.id, label: place.name,
    });

    if (success) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'navigationStarted'),
          message: t('waypointsPage', 'navigatingTo').replace('{name}', place.name)
        }
      });
    } else {
      setNavigatingToPlaceId(null);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'navigationFailed'),
          message: t('waypointsPage', 'couldNotStartNavigation')
        }
      });
    }
  };

  const stopPlaceNavigation = () => {
    cancelNavigation();
    setNavigatingToPlaceId(null);
    notificationDispatch({
      type: 'ADD_NOTIFICATION',
      payload: {
        type: 'info',
        title: t('waypointsPage', 'navigationStopped'),
        message: t('waypointsPage', 'navigationCancelled')
      }
    });
  };

  const handlePlacePositionSet = (position: { x: number; y: number; theta: number }) => {
    setTempPlacePosition(position);
  };

  const createRoute = async () => {
    if (!newRouteName.trim()) return;

    try {
      setIsSaving(true);

      // Capture the current map name when creating waypoint route
      let mapName: string | null = null;
      if (rosConnected) {
        try {
          mapName = await getCurrentDatabase();
        } catch (error) {
          console.warn('Could not get current map:', error);
        }
      }

      // A route without a map would never show up in the (map-filtered) list
      if (!mapName) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'cannotCreateRoute'),
            message: t('waypointsPage', 'noMapLoaded')
          }
        });
        return;
      }

      const newRoute = await waypointsService.createWaypointRoute({
        name: newRouteName.trim(),
        robot_id: null, // TODO: Get from robot connection context
        map_name: mapName
      });
      
      const routeWithWaypoints: WaypointRouteWithWaypoints = {
        ...newRoute,
        waypoints: []
      };
      
      setWaypointRoutes([routeWithWaypoints, ...waypointRoutes]);
      setSelectedRoute(routeWithWaypoints);
      setNewRouteName('');
      setIsCreatingRoute(false);
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'routeCreated'),
          message: t('waypointsPage', 'routeCreatedMessage').replace('{name}', newRoute.name)
        }
      });
    } catch (error) {
      console.error('Failed to create waypoint route:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToCreateRoute'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const updateRoute = async (routeId: string) => {
    if (!editingRouteName.trim()) return;
    
    try {
      setIsSaving(true);
      const updated = await waypointsService.updateWaypointRoute(routeId, {
        name: editingRouteName.trim()
      });
      
      setWaypointRoutes(waypointRoutes.map(m =>
        m.id === routeId
          ? { ...m, name: updated.name }
          : m
      ));
      
      if (selectedRoute?.id === routeId) {
        setSelectedRoute({ ...selectedRoute, name: updated.name });
      }
      
      setEditingRouteId(null);
      setEditingRouteName('');
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'routeUpdated'),
          message: t('waypointsPage', 'routeUpdatedMessage').replace('{name}', updated.name)
        }
      });
    } catch (error) {
      console.error('Failed to update waypoint route:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToUpdateRoute'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const deleteRoute = async (routeId: string) => {
    try {
      setIsSaving(true);
      await waypointsService.deleteWaypointRoute(routeId);
      
      const remainingRoutes = waypointRoutes.filter(m => m.id !== routeId);
      setWaypointRoutes(remainingRoutes);
      
      if (selectedRoute?.id === routeId) {
        setSelectedRoute(remainingRoutes[0] || null);
      }
      
      if (activeRouteId === routeId) {
        setActiveRouteId(null);
      }
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'routeDeleted'),
          message: t('waypointsPage', 'routeDeletedMessage')
        }
      });
    } catch (error) {
      console.error('Failed to delete waypoint route:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToDeleteRoute'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const playRoute = async (routeId: string) => {
    if (!(await confirmNavigation())) return;

    // First, ensure any pending waypoints are saved
    if (saveTimeoutRef.current) {
      clearTimeout(saveTimeoutRef.current);
      saveTimeoutRef.current = null;
      
      // Save the latest waypoints immediately
      if (latestWaypointsRef.current.length > 0) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'info',
            title: t('waypointsPage', 'savingWaypoints'),
            message: t('waypointsPage', 'savingWaypointsMessage')
          }
        });
        
        await saveWaypoints(latestWaypointsRef.current);
      }
    }
    
    // Reload waypoint route to get latest waypoints from DB
    try {
      setIsSaving(true);
      const freshRoute = await waypointsService.getWaypointRoute(routeId);
      
      if (!freshRoute || freshRoute.waypoints.length === 0) {
        console.warn('Cannot play waypoint route: no waypoints defined in database');
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: t('waypointsPage', 'noWaypointsFound'),
            message: t('waypointsPage', 'addWaypointsHint')
          }
        });
        return;
      }
      
      await waypointsService.setActiveWaypointRoute(routeId);
      await waypointsService.resetWaypointsStatus(routeId);
      
      setActiveRouteId(routeId);
      console.log('Playing waypoint route:', routeId, 'with waypoints:', freshRoute.waypoints);
      
      // Update the selected route with fresh data to ensure WaypointMapView gets the latest waypoints
      setSelectedRoute(freshRoute);
      setCurrentWaypointCount(freshRoute.waypoints.length);
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'routeStarted'),
          message: t('waypointsPage', freshRoute.waypoints.length === 1 ? 'routeStartedMessageOne' : 'routeStartedMessage').replace('{name}', freshRoute.name).replace('{count}', String(freshRoute.waypoints.length))
        }
      });
    } catch (error) {
      console.error('Failed to start waypoint route:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToStartRoute'),
          message: t('waypointsPage', 'pleaseTryAgain')
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  const stopRoute = async () => {
    try {
      setIsSaving(true);
      console.log('Attempting to stop waypoint route...');
      
      await waypointsService.setActiveWaypointRoute(null);

      setActiveRouteId(null);
      clearActiveRouteFlags();
      console.log('Waypoint route stopped successfully');
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: t('waypointsPage', 'routeStopped'),
          message: t('waypointsPage', 'routeStoppedMessage')
        }
      });
    } catch (error) {
      console.error('Failed to stop waypoint route - Full error:', error);
      console.error('Error type:', typeof error);
      console.error('Error constructor:', error?.constructor?.name);
      console.error('Error properties:', Object.keys(error || {}));
      console.error('Error stringified:', JSON.stringify(error, null, 2));
      
      // Try different ways to extract error message
      let errorMessage = 'Unknown error occurred';
      if (error instanceof Error) {
        errorMessage = error.message;
      } else if (typeof error === 'string') {
        errorMessage = error;
      } else if (error && typeof error === 'object') {
        errorMessage = (error as any).message || (error as any).error || (error as any).error_description || JSON.stringify(error);
      }
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToStopRoute'),
          message: errorMessage
        }
      });
    } finally {
      setIsSaving(false);
    }
  };

  // Use useRef to store the save timeout and latest waypoints
  const saveTimeoutRef = useRef<NodeJS.Timeout | null>(null);
  const latestWaypointsRef = useRef<any[]>([]);
  
  const handleWaypointsChange = (waypoints: any[]) => {
    console.log('handleWaypointsChange called with waypoints:', waypoints);
    
    // Store latest waypoints
    latestWaypointsRef.current = waypoints;
    
    // Update the current waypoint count immediately
    setCurrentWaypointCount(waypoints.length);
    
    if (!selectedRoute || !selectedRoute.id) return;
    
    // Don't save if waypoint route is brand new and hasn't been saved to DB yet
    if (!waypointRoutes.find(m => m.id === selectedRoute.id)) {
      console.log('Waypoint route not yet saved to database, skipping waypoint save');
      return;
    }
    
    // Clear existing timeout
    if (saveTimeoutRef.current) {
      clearTimeout(saveTimeoutRef.current);
    }
    
    // Set new timeout for debounced save
    saveTimeoutRef.current = setTimeout(() => {
      saveWaypoints(waypoints);
    }, 1000);
  };
  
  const saveWaypoints = async (waypoints: any[]) => {
    if (!selectedRoute || !selectedRoute.id) return;
    
    try {
      setIsSaving(true);
      const waypointsForSave = waypoints.map((wp, index) => ({
        x: wp.x,
        y: wp.y,
        theta: wp.theta,
        order_index: index,
        is_reached: wp.is_reached || false
      }));
      
      console.log('Saving waypoints:', waypointsForSave);
      
      const savedWaypoints = await waypointsService.updateWaypoints(
        selectedRoute.id, 
        waypointsForSave
      );
      
      console.log('Waypoints saved successfully:', savedWaypoints);
      
      // Update the waypoint routes list with the saved waypoints
      const updatedRoutes = waypointRoutes.map(m =>
        m.id === selectedRoute.id 
          ? { ...m, waypoints: savedWaypoints }
          : m
      );
      setWaypointRoutes(updatedRoutes);
      
      // Update selected route but don't trigger re-render of map
      const updatedRoute = { ...selectedRoute, waypoints: savedWaypoints };
      setSelectedRoute(updatedRoute);
      
    } catch (error) {
      console.error('Failed to update waypoints:', error);
      // Better error logging
      if (error instanceof Error) {
        console.error('Error message:', error.message);
        console.error('Error stack:', error.stack);
      }
      
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: t('waypointsPage', 'failedToSaveWaypoints'),
          message: error instanceof Error ? error.message : 'Your changes may not have been saved'
        }
      });
    } finally {
      setIsSaving(false);
    }
  };
  
  // Clean up timeout on unmount
  useEffect(() => {
    return () => {
      if (saveTimeoutRef.current) {
        clearTimeout(saveTimeoutRef.current);
      }
    };
  }, []);

  const handleNavigationComplete = async () => {
    console.log('Navigation completed - deactivating waypoint route');

    // Deactivate the waypoint route in the database
    try {
      await waypointsService.setActiveWaypointRoute(null);
    } catch (error) {
      console.error('Failed to deactivate waypoint route in database:', error);
    }

    // Update local state
    setActiveRouteId(null);
    clearActiveRouteFlags();

    notificationDispatch({
      type: 'ADD_NOTIFICATION',
      payload: {
        type: 'info',
        title: t('waypointsPage', 'navigationComplete'),
        message: t('waypointsPage', 'routeFinished')
      }
    });
  };

  
  // Memoize the waypoints transformation to prevent unnecessary re-renders
  const transformedWaypoints = useMemo(() => {
    if (!selectedRoute?.waypoints) return [];
    
    return selectedRoute.waypoints.map((wp: any) => ({
      id: wp.id,
      x: wp.x,
      y: wp.y,
      theta: wp.theta,
      order: wp.order_index,
      isReached: wp.is_reached || false
    }));
  }, [selectedRoute?.waypoints]);

  // Paths handed to the map: the saved ones plus, while it is being named, the
  // line just drawn, so the operator can see what they are about to save.
  const mapPaths = useMemo(
    () => paths
      .filter(path => path.id !== continuePathId)
      .map(path => ({ id: path.id, name: path.name, points: path.points })),
    [paths, continuePathId]
  );

  // The strokes read as one line everywhere outside the draw panel
  const draftPathPoints = useMemo(() => draftStrokes.flat(), [draftStrokes]);



  // Drawing, naming, selecting or running a path puts the map at the service
  // of the Paths section rather than the route editor.
  const isPathInFocus = isPathDrawMode || draftPathPoints.length > 0 || !!selectedPathId || !!followingPathId;
  const isPlaceInFocus = isPlaceAddMode || !!selectedPlace || !!navigatingToPlaceId;

  // Routes, places and paths all draw onto the same map, and three layers at
  // once is unreadable. Show the one being worked on. Selecting in any of the
  // three lists clears the other two, so only one of these can be true and the
  // order below never has to arbitrate between them; routes are what is left
  // when nothing else is selected.
  const mapFocus: SidebarSection = isPathInFocus ? 'paths' : (isPlaceInFocus ? 'places' : 'routes');

  // The route/map mismatch gate belongs to the waypoint route editor: it dims
  // the map so waypoints cannot be placed against coordinates from another
  // map. Places and paths each carry their own map check -- both stamp the map
  // they were created on, and both refuse to run against a different one -- so
  // while either has the map, the route's mismatch is not this map's problem.
  // Selecting a route again brings the gate straight back, because that clears
  // the other two selections.
  const routeMapMismatch = !!selectedRoute?.map_name && !isMapCompatible && isRobotConnected && mapFocus === 'routes';

  // Update waypoint count when route changes
  useEffect(() => {
    setCurrentWaypointCount(transformedWaypoints.length);
  }, [transformedWaypoints]);

  // Opens a read-only view of the map filling the screen. The editor map stays
  // mounted underneath, since it is what drives a running route.
  const fullscreenButton = (
    <button
      onClick={() => setIsMapFullscreen(true)}
      className="absolute bottom-3 right-3 z-20 bg-white dark:bg-gray-800 text-gray-700 dark:text-white w-10 h-10 md:w-8 md:h-8 rounded-lg border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-gray-50 dark:hover:bg-gray-700 transition-colors flex items-center justify-center"
      title="Fullscreen map"
    >
      <Maximize2 className="w-4 h-4" />
    </button>
  );

  return (
    <div className="flex flex-col h-full">
      {/* Main Content Area */}
      <div className="flex-1 flex overflow-hidden relative">
        {/* Mobile drawer backdrop */}
        {(showLeftPanel || showRightPanel) && (
          <div
            className="md:hidden absolute inset-0 z-10 bg-black/40"
            onClick={() => {
              setShowLeftPanel(false);
              setShowRightPanel(false);
            }}
          />
        )}
        {/* Left Sidebar - Waypoint Routes List & Places */}
        <div className={`
          absolute md:relative md:translate-x-0 z-20 h-full
          w-[85vw] max-w-[36rem] md:w-[36rem] border-r border-gray-200 dark:border-black
          bg-gray-50 dark:bg-botbot-darkest overflow-hidden flex flex-col
          transition-transform duration-300 ease-in-out
          ${showLeftPanel ? 'translate-x-0' : '-translate-x-full'}
        `}>
          {/* Mobile Close Button */}
          <button
            onClick={() => setShowLeftPanel(false)}
            className="md:hidden absolute top-2 right-2 p-1 rounded-lg bg-gray-200 dark:bg-botbot-dark z-10"
          >
            <X className="w-4 h-4" />
          </button>

          {/* Waypoint Routes Section */}
          <div className={`flex flex-col min-h-0 ${isSectionOpen('routes') ? 'flex-1' : 'flex-none'}`}>
            {/* Waypoint Routes Header */}
            <div className="flex items-center justify-between gap-2 p-4 pr-12 md:pr-4 border-b border-gray-200 dark:border-gray-700">
              <button
                onClick={() => toggleSection('routes')}
                className="flex items-center gap-2 min-w-0 flex-1 text-left text-lg font-semibold text-gray-800 dark:text-white"
                title={isSectionOpen('routes') ? 'Collapse' : 'Expand'}
              >
                <ChevronDown className={`w-4 h-4 flex-shrink-0 text-gray-500 transition-transform ${isSectionOpen('routes') ? '' : '-rotate-90'}`} />
                <Navigation2 className="w-5 h-5 flex-shrink-0" />
                <span className="truncate">{t('waypointsPage', 'sectionRoutes')}</span>
                <span className="flex-shrink-0 px-2 py-0.5 text-xs font-medium rounded-full bg-gray-200 dark:bg-botbot-dark text-gray-600 dark:text-gray-300">
                  {waypointRoutes.length}
                </span>
                {activeRouteId && (
                  <span className="flex-shrink-0 w-2 h-2 rounded-full bg-green-500 animate-pulse" title="Route running" />
                )}
              </button>
              <button
                onClick={() => {
                  openSection('routes');
                  setIsCreatingRoute(true);
                }}
                className="flex-shrink-0 p-2 bg-primary hover:bg-primary/90 text-white rounded-lg transition-colors"
                title="Create new waypoint route"
              >
                <Plus className="w-4 h-4" />
              </button>
            </div>

            {/* Waypoint Routes Content */}
            {isSectionOpen('routes') && (
            <div className="flex-1 overflow-y-auto p-4">
            {isLoading ? (
              <div className="flex items-center justify-center py-8">
                <Loader2 className="w-8 h-8 animate-spin text-gray-400" />
              </div>
            ) : (
              <>
            {/* New Waypoint Route Form */}
            {isCreatingRoute && (
              <div className="mb-4 p-3 bg-white dark:bg-botbot-dark rounded-lg shadow-sm border border-gray-200 dark:border-gray-700">
                <input
                  type="text"
                  value={newRouteName}
                  onChange={(e) => setNewRouteName(e.target.value)}
                  placeholder={t('waypointsPage', 'routeNamePlaceholder')}
                  className="w-full px-3 py-2 bg-gray-50 dark:bg-botbot-darker text-gray-800 dark:text-white rounded-md border border-gray-300 dark:border-gray-600 focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple mb-2"
                  autoFocus
                  onKeyPress={(e) => e.key === 'Enter' && createRoute()}
                />
                <div className="flex gap-2">
                  <button
                    onClick={createRoute}
                    disabled={!newRouteName.trim() || isSaving}
                    className="flex-1 px-3 py-1.5 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium"
                  >
                    {isSaving ? (
                      <Loader2 className="w-4 h-4 inline mr-1 animate-spin" />
                    ) : (
                      <Check className="w-4 h-4 inline mr-1" />
                    )}
                    Create
                  </button>
                  <button
                    onClick={() => {
                      setIsCreatingRoute(false);
                      setNewRouteName('');
                    }}
                    className="flex-1 px-3 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium"
                  >
                    <X className="w-4 h-4 inline mr-1" />
                    Cancel
                  </button>
                </div>
              </div>
            )}

            {/* Waypoint Routes List */}
            <div className="space-y-2">
              {waypointRoutes.length === 0 && !isCreatingRoute ? (
                <div className="text-center py-8">
                  <Navigation2 className="w-12 h-12 mx-auto text-gray-400 dark:text-gray-600 mb-3" />
                  <p className="text-sm text-gray-600 dark:text-gray-400 mb-3">
                    {currentMapName ? 'No waypoint routes yet' : t('waypointsPage', 'noMapLoaded')}
                  </p>
                  {currentMapName && <button
                    onClick={() => setIsCreatingRoute(true)}
                    className="px-4 py-2 bg-primary hover:bg-primary/90 text-white rounded-lg transition-colors text-sm font-medium"
                  >
                    <Plus className="w-4 h-4 inline mr-1" />
                    Create First Waypoint Route
                  </button>}
                </div>
              ) : (
                waypointRoutes.map((route) => (
                  <div
                    key={route.id}
                    onClick={() => {
                      setSelectedRoute(route);
                      // Hand the map back to the route editor, mismatch gate
                      // and all. A line still being named keeps it, since it
                      // needs the live map to be saved.
                      setSelectedPathId(null);
                      setSelectedPlace(null);
                    }}
                    className={`p-3 rounded-lg border transition-all cursor-pointer ${
                      selectedRoute?.id === route.id
                        ? 'bg-primary/10 border-primary dark:border-botbot-purple'
                        : 'bg-white dark:bg-botbot-dark border-gray-200 dark:border-gray-700 hover:bg-gray-50 dark:hover:bg-botbot-darker'
                    }`}
                  >
                    {editingRouteId === route.id ? (
                      <div className="space-y-2">
                        <input
                          type="text"
                          value={editingRouteName}
                          onChange={(e) => setEditingRouteName(e.target.value)}
                          className="w-full px-2 py-1 bg-gray-50 dark:bg-botbot-darker text-gray-800 dark:text-white rounded border border-gray-300 dark:border-gray-600 focus:outline-none focus:ring-1 focus:ring-primary dark:focus:ring-botbot-purple"
                          autoFocus
                          onKeyPress={(e) => {
                            if (e.key === 'Enter') updateRoute(route.id);
                            if (e.key === 'Escape') {
                              setEditingRouteId(null);
                              setEditingRouteName('');
                            }
                          }}
                          onClick={(e) => e.stopPropagation()}
                        />
                        <div className="flex gap-2">
                          <button
                            onClick={(e) => {
                              e.stopPropagation();
                              updateRoute(route.id);
                            }}
                            disabled={isSaving}
                            className="flex-1 px-2 py-1 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded text-xs"
                          >
                            {isSaving ? (
                              <Loader2 className="w-3 h-3 inline animate-spin" />
                            ) : (
                              <Save className="w-3 h-3 inline" />
                            )}
                          </button>
                          <button
                            onClick={(e) => {
                              e.stopPropagation();
                              setEditingRouteId(null);
                              setEditingRouteName('');
                            }}
                            className="flex-1 px-2 py-1 bg-gray-500 hover:bg-gray-600 text-white rounded text-xs"
                          >
                            <X className="w-3 h-3 inline" />
                          </button>
                        </div>
                      </div>
                    ) : (
                      <>
                        <div className="flex items-center justify-between gap-2 mb-1">
                          <h4 className="font-medium text-gray-800 dark:text-white truncate min-w-0">
                            {route.name}
                          </h4>
                          {activeRouteId === route.id ? (
                            <span className="flex-shrink-0 px-2 py-0.5 bg-green-500 text-white text-xs rounded-full animate-pulse">
                              Active
                            </span>
                          ) : route.is_active ? (
                            <span className="flex-shrink-0 px-2 py-0.5 bg-yellow-500 text-white text-xs rounded-full">
                              Paused
                            </span>
                          ) : null}
                        </div>
                        <div className="space-y-1 mb-2">
                          <p className="text-xs text-gray-500 dark:text-gray-400">
                            Created {route.created_at ? new Date(route.created_at).toLocaleDateString() : 'Unknown'}
                          </p>
                          <p className="text-xs text-gray-600 dark:text-gray-300 flex items-center gap-1">
                            <Route className="w-3 h-3" />
                            {route.waypoints?.length || 0} waypoints
                          </p>
                          {route.map_name && (
                            <p className="text-xs text-gray-500 dark:text-gray-400 flex items-center gap-1">
                              <MapIcon className="w-3 h-3" />
                              {route.map_name.replace(/\.db$/i, '').replace(/_/g, ' ')}
                            </p>
                          )}
                        </div>
                        <div className="flex gap-2 mt-2">
                          <button
                            onClick={(e) => {
                              e.stopPropagation();
                              setEditingRouteId(route.id);
                              setEditingRouteName(route.name);
                            }}
                            className="flex-1 px-3 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                          >
                            <Edit2 className="w-3 h-3" />
                            Edit
                          </button>
                          <button
                            onClick={(e) => {
                              e.stopPropagation();
                              setPendingDeleteRoute({ id: route.id, name: route.name });
                            }}
                            className="flex-1 px-3 py-1.5 bg-red-500 hover:bg-red-600 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                          >
                            <Trash2 className="w-3 h-3" />
                            Delete
                          </button>
                        </div>
                      </>
                    )}
                  </div>
                ))
              )}
            </div>
              </>
            )}
          </div>
          )}
          </div>

          {/* Places Section */}
          <div className={`flex flex-col min-h-0 border-t border-gray-200 dark:border-gray-700 ${isSectionOpen('places') ? 'flex-1' : 'flex-none'}`}>
            {/* Places Header */}
            <div className="flex items-center justify-between gap-2 p-4 border-b border-gray-200 dark:border-gray-700">
              <button
                onClick={() => toggleSection('places')}
                className="flex items-center gap-2 min-w-0 flex-1 text-left text-lg font-semibold text-gray-800 dark:text-white"
                title={isSectionOpen('places') ? 'Collapse' : 'Expand'}
              >
                <ChevronDown className={`w-4 h-4 flex-shrink-0 text-gray-500 transition-transform ${isSectionOpen('places') ? '' : '-rotate-90'}`} />
                <MapPin className="w-5 h-5 flex-shrink-0" />
                <span className="truncate">{t('waypointsPage', 'sectionPlaces')}</span>
                <span className="flex-shrink-0 px-2 py-0.5 text-xs font-medium rounded-full bg-gray-200 dark:bg-botbot-dark text-gray-600 dark:text-gray-300">
                  {places.length}
                </span>
                {navigatingToPlaceId && (
                  <span className="flex-shrink-0 w-2 h-2 rounded-full bg-green-500 animate-pulse" title="Navigating to a place" />
                )}
              </button>
              <button
                onClick={() => {
                  openSection('places');
                  setSelectedPathId(null);
                  setIsPlaceAddMode(true);
                  setTempPlacePosition(null);
                  setNewPlaceName('');
                  // Both modes claim the same clicks on the map
                  cancelPathDrawing();
                }}
                disabled={isPlaceAddMode}
                className={`flex-shrink-0 p-2 rounded-lg transition-colors ${
                  isPlaceAddMode
                    ? 'bg-amber-500 text-white'
                    : 'bg-primary hover:bg-primary/90 text-white'
                }`}
                title="Add new place"
              >
                <Plus className="w-4 h-4" />
              </button>
            </div>

            {/* Places Content */}
            {isSectionOpen('places') && (
            <div className="flex-1 overflow-y-auto p-4">
              {isPlacesLoading ? (
                <div className="flex items-center justify-center py-8">
                  <Loader2 className="w-8 h-8 animate-spin text-gray-400" />
                </div>
              ) : (
                <>
                  {/* Place Add Mode Instructions */}
                  {isPlaceAddMode && !tempPlacePosition && (
                    <div className="mb-4 p-3 bg-amber-50 dark:bg-amber-900/20 rounded-lg border border-amber-200 dark:border-amber-800">
                      <p className="text-sm text-amber-700 dark:text-amber-300">
                        Click on the map to set the place position, then drag to set orientation
                      </p>
                      <button
                        onClick={() => {
                          setIsPlaceAddMode(false);
                          setTempPlacePosition(null);
                        }}
                        className="mt-2 text-xs text-amber-600 hover:underline"
                      >
                        Cancel
                      </button>
                    </div>
                  )}

                  {/* New Place Name Form (shown after position is set) */}
                  {isPlaceAddMode && tempPlacePosition && (
                    <div className="mb-4 p-3 bg-white dark:bg-botbot-dark rounded-lg shadow-sm border border-gray-200 dark:border-gray-700">
                      <input
                        type="text"
                        value={newPlaceName}
                        onChange={(e) => setNewPlaceName(e.target.value)}
                        placeholder={t('waypointsPage', 'placeNamePlaceholder')}
                        className="w-full px-3 py-2 bg-gray-50 dark:bg-botbot-darker text-gray-800 dark:text-white rounded-md border border-gray-300 dark:border-gray-600 focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple mb-2"
                        autoFocus
                        onKeyPress={(e) => e.key === 'Enter' && createPlace()}
                      />
                      <p className="text-xs text-gray-500 dark:text-gray-400 mb-2">
                        Position: ({tempPlacePosition.x.toFixed(2)}, {tempPlacePosition.y.toFixed(2)})
                      </p>
                      <div className="flex gap-2">
                        <button
                          onClick={createPlace}
                          disabled={!newPlaceName.trim() || isSaving}
                          className="flex-1 px-3 py-1.5 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium"
                        >
                          {isSaving ? (
                            <Loader2 className="w-4 h-4 inline mr-1 animate-spin" />
                          ) : (
                            <Check className="w-4 h-4 inline mr-1" />
                          )}
                          Create
                        </button>
                        <button
                          onClick={() => {
                            setIsPlaceAddMode(false);
                            setTempPlacePosition(null);
                            setNewPlaceName('');
                          }}
                          className="flex-1 px-3 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium"
                        >
                          <X className="w-4 h-4 inline mr-1" />
                          Cancel
                        </button>
                      </div>
                    </div>
                  )}

                  {/* Places List */}
                  <div className="space-y-2">
                    {places.length === 0 && !isPlaceAddMode ? (
                      <div className="text-center py-8">
                        <MapPin className="w-12 h-12 mx-auto text-gray-400 dark:text-gray-600 mb-3" />
                        <p className="text-sm text-gray-600 dark:text-gray-400 mb-3">
                          {currentMapName ? 'No places saved yet' : t('waypointsPage', 'noMapLoaded')}
                        </p>
                        {currentMapName && <button
                          onClick={() => {
                            setIsPlaceAddMode(true);
                            setTempPlacePosition(null);
                            setNewPlaceName('');
                            cancelPathDrawing();
                          }}
                          className="px-4 py-2 bg-primary hover:bg-primary/90 text-white rounded-lg transition-colors text-sm font-medium"
                        >
                          <Plus className="w-4 h-4 inline mr-1" />
                          Add First Place
                        </button>}
                      </div>
                    ) : (
                      places.map((place) => (
                        <div
                          key={place.id}
                          onClick={() => {
                            setSelectedPlace(place);
                            setSelectedPathId(null);
                          }}
                          className={`p-3 rounded-lg border transition-all cursor-pointer ${
                            selectedPlace?.id === place.id
                              ? 'bg-primary/10 border-primary dark:border-botbot-purple'
                              : navigatingToPlaceId === place.id
                              ? 'bg-green-50 dark:bg-green-900/20 border-green-500'
                              : 'bg-white dark:bg-botbot-dark border-gray-200 dark:border-gray-700 hover:bg-gray-50 dark:hover:bg-botbot-darker'
                          }`}
                        >
                          {editingPlaceId === place.id ? (
                            <div className="space-y-2">
                              <input
                                type="text"
                                value={editingPlaceName}
                                onChange={(e) => setEditingPlaceName(e.target.value)}
                                className="w-full px-2 py-1 bg-gray-50 dark:bg-botbot-darker text-gray-800 dark:text-white rounded border border-gray-300 dark:border-gray-600 focus:outline-none focus:ring-1 focus:ring-primary dark:focus:ring-botbot-purple"
                                autoFocus
                                onClick={(e) => e.stopPropagation()}
                                onKeyPress={(e) => {
                                  if (e.key === 'Enter') updatePlace(place.id);
                                  if (e.key === 'Escape') {
                                    setEditingPlaceId(null);
                                    setEditingPlaceName('');
                                  }
                                }}
                              />
                              <div className="flex gap-2">
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    updatePlace(place.id);
                                  }}
                                  disabled={isSaving}
                                  className="flex-1 px-2 py-1 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded text-xs"
                                >
                                  {isSaving ? (
                                    <Loader2 className="w-3 h-3 inline animate-spin" />
                                  ) : (
                                    <Save className="w-3 h-3 inline" />
                                  )}
                                </button>
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    setEditingPlaceId(null);
                                    setEditingPlaceName('');
                                  }}
                                  className="flex-1 px-2 py-1 bg-gray-500 hover:bg-gray-600 text-white rounded text-xs"
                                >
                                  <X className="w-3 h-3 inline" />
                                </button>
                              </div>
                            </div>
                          ) : (
                            <>
                              <div className="flex items-center justify-between gap-2 mb-1">
                                <h4 className="font-medium text-gray-800 dark:text-white truncate min-w-0">
                                  {place.name}
                                </h4>
                                {navigatingToPlaceId === place.id && (
                                  <span className="flex-shrink-0 px-2 py-0.5 bg-green-500 text-white text-xs rounded-full animate-pulse">
                                    Navigating
                                  </span>
                                )}
                              </div>
                              <div className="space-y-1 mb-2">
                                <p className="text-xs text-gray-500 dark:text-gray-400">
                                  Position: ({place.x.toFixed(2)}, {place.y.toFixed(2)})
                                </p>
                              </div>
                              <div className="flex gap-2 mt-2">
                                {navigatingToPlaceId === place.id ? (
                                  <button
                                    onClick={(e) => {
                                      e.stopPropagation();
                                      stopPlaceNavigation();
                                    }}
                                    className="flex-1 px-3 py-1.5 bg-red-500 hover:bg-red-600 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                                  >
                                    <Square className="w-3 h-3" />
                                    Stop
                                  </button>
                                ) : (
                                  <button
                                    onClick={(e) => {
                                      e.stopPropagation();
                                      navigateToPlace(place);
                                    }}
                                    className="flex-1 px-3 py-1.5 bg-green-500 hover:bg-green-600 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                                  >
                                    <Navigation2 className="w-3 h-3" />
                                    Go to
                                  </button>
                                )}
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    setEditingPlaceId(place.id);
                                    setEditingPlaceName(place.name);
                                  }}
                                  className="px-2 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium"
                                >
                                  <Edit2 className="w-3 h-3" />
                                </button>
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    setPendingDeletePlace({ id: place.id, name: place.name });
                                  }}
                                  className="px-2 py-1.5 bg-red-500 hover:bg-red-600 text-white rounded-md transition-colors text-sm font-medium"
                                >
                                  <Trash2 className="w-3 h-3" />
                                </button>
                              </div>
                            </>
                          )}
                        </div>
                      ))
                    )}
                  </div>
                </>
              )}
            </div>
            )}
          </div>

          {/* Paths Section - drawn lines the robot follows literally */}
          <div className={`flex flex-col min-h-0 border-t border-gray-200 dark:border-gray-700 ${isSectionOpen('paths') ? 'flex-1' : 'flex-none'}`}>
            {/* Paths Header */}
            <div className="flex items-center justify-between gap-2 p-4 border-b border-gray-200 dark:border-gray-700">
              <button
                onClick={() => toggleSection('paths')}
                className="flex items-center gap-2 min-w-0 flex-1 text-left text-lg font-semibold text-gray-800 dark:text-white"
                title={isSectionOpen('paths') ? 'Collapse' : 'Expand'}
              >
                <ChevronDown className={`w-4 h-4 flex-shrink-0 text-gray-500 transition-transform ${isSectionOpen('paths') ? '' : '-rotate-90'}`} />
                <Spline className="w-5 h-5 flex-shrink-0" />
                <span className="truncate">{t('waypointsPage', 'sectionPaths')}</span>
                <span className="flex-shrink-0 px-2 py-0.5 text-xs font-medium rounded-full bg-gray-200 dark:bg-botbot-dark text-gray-600 dark:text-gray-300">
                  {paths.length}
                </span>
                {followingPathId ? (
                  <span className="flex-shrink-0 w-2 h-2 rounded-full bg-amber-500 animate-pulse" title="Following a path" />
                ) : (isPathDrawMode || draftPathPoints.length > 0) && (
                  <span className="flex-shrink-0 w-2 h-2 rounded-full bg-pink-500 animate-pulse" title="Unsaved path in progress" />
                )}
              </button>
              <button
                onClick={startPathDrawing}
                disabled={isPathDrawMode || draftPathPoints.length > 0}
                className={`flex-shrink-0 p-2 rounded-lg transition-colors ${
                  isPathDrawMode || draftPathPoints.length > 0
                    ? 'bg-amber-500 text-white'
                    : 'bg-primary hover:bg-primary/90 text-white'
                }`}
                title="Draw a new path"
              >
                <Plus className="w-4 h-4" />
              </button>
            </div>

            {/* Paths Content */}
            {isSectionOpen('paths') && (
            <div className="flex-1 overflow-y-auto p-4">
              {isPathsLoading ? (
                <div className="flex items-center justify-center py-8">
                  <Loader2 className="w-8 h-8 animate-spin text-gray-400" />
                </div>
              ) : (
                <>
                  {/* Drawing panel: tools, what has been drawn, and how to end */}
                  {isPathDrawMode && (
                    <div className="mb-4 p-3 bg-pink-50 dark:bg-pink-900/20 rounded-lg border border-pink-200 dark:border-pink-800">
                      <div className="flex gap-1 mb-2">
                        {([
                          { tool: 'freehand', icon: Pencil, label: 'Freehand' },
                          { tool: 'line', icon: Minus, label: 'Line' },
                          { tool: 'curve', icon: Spline, label: 'Curve' },
                        ] as const).map(({ tool, icon: Icon, label }) => (
                          <button
                            key={tool}
                            onClick={() => setPathTool(tool)}
                            className={`flex-1 px-2 py-1.5 rounded-md transition-colors text-xs font-medium flex items-center justify-center gap-1 ${
                              pathTool === tool
                                ? 'bg-pink-500 text-white'
                                : 'bg-white dark:bg-botbot-dark text-gray-700 dark:text-gray-300 hover:bg-gray-100 dark:hover:bg-botbot-darker'
                            }`}
                            title={
                              tool === 'freehand'
                                ? 'Drag on the map to trace the line by hand'
                                : tool === 'line'
                                  ? 'Click to add a straight segment'
                                  : "Click to curve on from the path's current heading"
                            }
                          >
                            <Icon className="w-3 h-3" />
                            {label}
                          </button>
                        ))}
                      </div>

                      <p className="text-xs text-pink-700 dark:text-pink-300 mb-2">
                        {pathTool === 'freehand'
                          ? 'Drag on the map to trace the path, as many strokes as you like. Shift+drag pans.'
                          : 'Click on the map to extend the path; drag to pan.'}
                      </p>

                      <p className="text-xs text-gray-600 dark:text-gray-400 mb-2">
                        {continuePathId ? 'Extending: ' : ''}
                        Length: {pathLengthM(draftPathPoints).toFixed(2)} m
                        {' '}({draftPathPoints.length} points, {draftStrokes.length} stroke{draftStrokes.length === 1 ? '' : 's'})
                      </p>

                      <div className="flex gap-2">
                        <button
                          onClick={finishPathDrawing}
                          disabled={draftPathPoints.length < 2}
                          className="flex-1 px-3 py-1.5 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                          title={draftPathPoints.length < 2 ? 'Draw a line first' : 'Stop drawing and name the path'}
                        >
                          <Flag className="w-3 h-3" />
                          Done
                        </button>
                        <button
                          onClick={undoLastStroke}
                          disabled={draftStrokes.length === 0}
                          className="px-2 py-1.5 bg-gray-500 hover:bg-gray-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium"
                          title="Undo the last stroke"
                        >
                          <Undo2 className="w-3 h-3" />
                        </button>
                        <button
                          onClick={clearDraft}
                          disabled={draftStrokes.length === 0}
                          className="px-2 py-1.5 bg-gray-500 hover:bg-gray-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium"
                          title="Clear the whole line"
                        >
                          <Eraser className="w-3 h-3" />
                        </button>
                        <button
                          onClick={cancelPathDrawing}
                          className="px-2 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium"
                          title="Cancel"
                        >
                          <X className="w-3 h-3" />
                        </button>
                      </div>
                    </div>
                  )}

                  {/* Name and save, once the line is drawn */}
                  {!isPathDrawMode && draftPathPoints.length > 0 && (
                    <div className="mb-4 p-3 bg-white dark:bg-botbot-dark rounded-lg shadow-sm border border-gray-200 dark:border-gray-700">
                      {continuePathId ? (
                        <p className="text-sm font-medium text-gray-800 dark:text-white mb-2 truncate">
                          Extending &ldquo;{newPathName}&rdquo;
                        </p>
                      ) : (
                        <input
                          type="text"
                          value={newPathName}
                          onChange={(e) => setNewPathName(e.target.value)}
                          placeholder={t('waypointsPage', 'pathNamePlaceholder')}
                          className="w-full px-3 py-2 bg-gray-50 dark:bg-botbot-darker text-gray-800 dark:text-white rounded-md border border-gray-300 dark:border-gray-600 focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple mb-2"
                          autoFocus
                          onKeyPress={(e) => e.key === 'Enter' && savePath()}
                        />
                      )}
                      <p className="text-xs text-gray-500 dark:text-gray-400 mb-2">
                        Length: {pathLengthM(draftPathPoints).toFixed(2)} m ({draftPathPoints.length} points)
                      </p>
                      <div className="flex gap-2">
                        <button
                          onClick={savePath}
                          disabled={(!continuePathId && !newPathName.trim()) || isSaving}
                          className="flex-1 px-3 py-1.5 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium"
                        >
                          {isSaving ? (
                            <Loader2 className="w-4 h-4 inline mr-1 animate-spin" />
                          ) : (
                            <Check className="w-4 h-4 inline mr-1" />
                          )}
                          Save
                        </button>
                        <button
                          onClick={() => setIsPathDrawMode(true)}
                          className="px-3 py-1.5 bg-pink-500 hover:bg-pink-600 text-white rounded-md transition-colors text-sm font-medium flex items-center gap-1"
                          title="Add more to this line"
                        >
                          <Pencil className="w-3 h-3" />
                          Continue
                        </button>
                        <button
                          onClick={cancelPathDrawing}
                          className="px-3 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium"
                          title="Discard this line"
                        >
                          <X className="w-4 h-4 inline" />
                        </button>
                      </div>
                    </div>
                  )}

                  {/* Paths List */}
                  <div className="space-y-2">
                    {paths.length === 0 && !isPathDrawMode && draftPathPoints.length === 0 ? (
                      <div className="text-center py-8">
                        <Spline className="w-12 h-12 mx-auto text-gray-400 dark:text-gray-600 mb-3" />
                        <p className="text-sm text-gray-600 dark:text-gray-400 mb-3">
                          {currentMapName ? 'No paths drawn yet' : t('waypointsPage', 'noMapLoaded')}
                        </p>
                        {currentMapName && <button
                          onClick={startPathDrawing}
                          className="px-4 py-2 bg-primary hover:bg-primary/90 text-white rounded-lg transition-colors text-sm font-medium"
                        >
                          <Plus className="w-4 h-4 inline mr-1" />
                          Draw First Path
                        </button>}
                      </div>
                    ) : (
                      paths.map((path) => (
                        <div
                          key={path.id}
                          onClick={() => {
                            setSelectedPathId(path.id);
                            setSelectedPlace(null);
                          }}
                          className={`p-3 rounded-lg border transition-all cursor-pointer ${
                            followingPathId === path.id
                              ? 'bg-amber-50 dark:bg-amber-900/20 border-amber-500'
                              : selectedPathId === path.id
                              ? 'bg-primary/10 border-primary dark:border-botbot-purple'
                              : 'bg-white dark:bg-botbot-dark border-gray-200 dark:border-gray-700 hover:bg-gray-50 dark:hover:bg-botbot-darker'
                          }`}
                        >
                          {editingPathId === path.id ? (
                            <div className="space-y-2">
                              <input
                                type="text"
                                value={editingPathName}
                                onChange={(e) => setEditingPathName(e.target.value)}
                                className="w-full px-2 py-1 bg-gray-50 dark:bg-botbot-darker text-gray-800 dark:text-white rounded border border-gray-300 dark:border-gray-600 focus:outline-none focus:ring-1 focus:ring-primary dark:focus:ring-botbot-purple"
                                autoFocus
                                onClick={(e) => e.stopPropagation()}
                                onKeyPress={(e) => {
                                  if (e.key === 'Enter') updatePath(path.id);
                                  if (e.key === 'Escape') {
                                    setEditingPathId(null);
                                    setEditingPathName('');
                                  }
                                }}
                              />
                              <div className="flex gap-2">
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    updatePath(path.id);
                                  }}
                                  disabled={isSaving}
                                  className="flex-1 px-2 py-1 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded text-xs"
                                >
                                  {isSaving ? (
                                    <Loader2 className="w-3 h-3 inline animate-spin" />
                                  ) : (
                                    <Save className="w-3 h-3 inline" />
                                  )}
                                </button>
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    setEditingPathId(null);
                                    setEditingPathName('');
                                  }}
                                  className="flex-1 px-2 py-1 bg-gray-500 hover:bg-gray-600 text-white rounded text-xs"
                                >
                                  <X className="w-3 h-3 inline" />
                                </button>
                              </div>
                            </div>
                          ) : (
                            <>
                              <div className="flex items-center justify-between gap-2 mb-1">
                                <h4 className="font-medium text-gray-800 dark:text-white truncate min-w-0">
                                  {path.name}
                                </h4>
                                {followingPathId === path.id && (
                                  <span className="flex-shrink-0 px-2 py-0.5 bg-amber-500 text-white text-xs rounded-full animate-pulse">
                                    Following
                                  </span>
                                )}
                              </div>
                              <div className="space-y-1 mb-2">
                                <p className="text-xs text-gray-500 dark:text-gray-400">
                                  Length: {pathLengthM(path.points).toFixed(2)} m ({path.points.length} points)
                                </p>
                                {followingPathId === path.id && (
                                  <p className="text-xs text-amber-600 dark:text-amber-400">
                                    {followPathProgress.distanceToGoal.toFixed(2)} m to go &middot; {followPathProgress.speed.toFixed(2)} m/s
                                  </p>
                                )}
                              </div>
                              <div className="flex gap-2 mt-2">
                                {followingPathId === path.id ? (
                                  <button
                                    onClick={(e) => {
                                      e.stopPropagation();
                                      stopFollowingPath();
                                    }}
                                    className="flex-1 px-3 py-1.5 bg-red-500 hover:bg-red-600 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                                  >
                                    <Square className="w-3 h-3" />
                                    Stop
                                  </button>
                                ) : (
                                  <button
                                    onClick={(e) => {
                                      e.stopPropagation();
                                      startFollowingPath(path);
                                    }}
                                    disabled={!!followingPathId}
                                    className="flex-1 px-3 py-1.5 bg-green-500 hover:bg-green-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium flex items-center justify-center gap-1"
                                    title={followingPathId ? 'Another path is running' : 'Follow this path'}
                                  >
                                    <Play className="w-3 h-3" />
                                    Follow
                                  </button>
                                )}
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    continueSavedPath(path);
                                  }}
                                  disabled={!!followingPathId || isPathDrawMode || draftPathPoints.length > 0}
                                  className="px-2 py-1.5 bg-pink-500 hover:bg-pink-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium"
                                  title="Add more to the end of this path"
                                >
                                  <CornerUpRight className="w-3 h-3" />
                                </button>
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    setEditingPathId(path.id);
                                    setEditingPathName(path.name);
                                  }}
                                  className="px-2 py-1.5 bg-gray-500 hover:bg-gray-600 text-white rounded-md transition-colors text-sm font-medium"
                                  title="Rename"
                                >
                                  <Edit2 className="w-3 h-3" />
                                </button>
                                <button
                                  onClick={(e) => {
                                    e.stopPropagation();
                                    setPendingDeletePath({ id: path.id, name: path.name });
                                  }}
                                  className="px-2 py-1.5 bg-red-500 hover:bg-red-600 text-white rounded-md transition-colors text-sm font-medium"
                                >
                                  <Trash2 className="w-3 h-3" />
                                </button>
                              </div>
                            </>
                          )}
                        </div>
                      ))
                    )}
                  </div>
                </>
              )}
            </div>
            )}
          </div>
        </div>

        {/* Center - Main Waypoint Route Editor */}
        <div className="flex-1 bg-gray-100 dark:bg-botbot-darker p-2 md:p-4 overflow-hidden flex flex-col">
          <Container className="w-full h-full flex flex-col" customContentClasses="p-0 flex flex-col h-full">
            <div className="flex flex-col h-full">
              {/* Route Header */}
              <div className="flex items-center justify-between gap-2 px-4 pt-4 pb-2">
                <h3 className="font-semibold text-gray-700 dark:text-gray-300 flex items-center gap-2 min-w-0">
                  <MapIcon className="w-5 h-5 flex-shrink-0" />
                  <span className="truncate">
                    {selectedRoute ? t('waypointsPage', 'routeTitle').replace('{name}', selectedRoute.name) : t('waypointsPage', 'routeEditor')}
                  </span>
                </h3>
                {activeRouteId && (
                  <div className="flex-shrink-0 flex items-center gap-2 px-3 py-1 bg-green-500/20 text-green-600 dark:text-green-400 rounded-full text-sm whitespace-nowrap">
                    <div className="w-2 h-2 bg-green-500 rounded-full animate-pulse" />
                    Route Running
                  </div>
                )}
                {!activeRouteId && selectedRoute?.is_active && (
                  <div className="flex-shrink-0 flex items-center gap-2 px-3 py-1 bg-yellow-500/20 text-yellow-600 dark:text-yellow-400 rounded-full text-sm whitespace-nowrap">
                    <div className="w-2 h-2 bg-yellow-500 rounded-full" />
                    Route Paused
                  </div>
                )}
              </div>
              
              {/* Waypoint Toolbar */}
              {selectedRoute && (
                <div className="px-4 pb-2">
                  <div className="bg-gray-100 dark:bg-botbot-dark rounded-lg p-2 md:p-3 flex flex-wrap items-center justify-between gap-2">
                    <div className="flex flex-wrap items-center gap-x-4 gap-y-1">
                      <div className="flex items-center gap-2">
                        <Route className="w-4 h-4 text-gray-600 dark:text-gray-400" />
                        <span className="text-sm font-medium text-gray-700 dark:text-gray-300">
                          Waypoints: {currentWaypointCount}
                        </span>
                      </div>
                      
                      <div className="flex items-center gap-2">
                        <div className="w-3 h-3 bg-blue-500 rounded-full" />
                        <span className="text-xs text-gray-600 dark:text-gray-400">{t('waypointsPage', 'statusPending')}</span>
                        <div className="w-3 h-3 bg-orange-500 rounded-full animate-pulse" />
                        <span className="text-xs text-gray-600 dark:text-gray-400">{t('dashboardPage', 'active')}</span>
                        <div className="w-3 h-3 bg-green-500 rounded-full" />
                        <span className="text-xs text-gray-600 dark:text-gray-400">{t('waypointsPage', 'statusReached')}</span>
                      </div>
                    </div>
                    
                    <div className="flex items-center gap-2">
                      {isSaving && (
                        <span className="text-xs text-gray-500 dark:text-gray-400 mr-2">
                          <Loader2 className="w-3 h-3 inline animate-spin mr-1" />
                          Saving waypoints...
                        </span>
                      )}
                      {activeRouteId === selectedRoute.id ? (
                        <button
                          onClick={stopRoute}
                          disabled={isSaving}
                          className="px-3 py-1.5 bg-red-500 hover:bg-red-600 disabled:bg-gray-400 text-white rounded-md transition-colors text-sm font-medium flex items-center gap-1"
                        >
                          <Square className="w-3 h-3" />
                          Stop
                        </button>
                      ) : (
                        <button
                          onClick={() => playRoute(selectedRoute.id)}
                          disabled={
                            currentWaypointCount === 0 ||
                            isSaving ||
                            !!(selectedRoute.map_name && !isMapCompatible && isRobotConnected)
                          }
                          className={`px-3 py-1.5 rounded-md transition-colors text-sm font-medium flex items-center gap-1 ${
                            currentWaypointCount > 0 && !isSaving && (isMapCompatible || !selectedRoute.map_name || !isRobotConnected)
                              ? 'bg-green-500 hover:bg-green-600 text-white'
                              : 'bg-gray-400 cursor-not-allowed text-gray-200'
                          }`}
                          title={
                            selectedRoute.map_name && !isMapCompatible && isRobotConnected
                              ? 'Switch to the correct map first'
                              : currentWaypointCount > 0
                                ? (selectedRoute.is_active ? 'Resume waypoint route' : 'Start waypoint route')
                                : 'Add waypoints first'
                          }
                        >
                          <Play className="w-3 h-3" />
                          {selectedRoute.is_active ? 'Resume' : 'Start'}
                        </button>
                      )}
                    </div>
                  </div>
                </div>
              )}
              
              {/* Map Container */}
              <div className="flex-1 px-4 pb-4 min-h-0">
                {selectedRoute ? (
                  <div className="w-full h-full relative overflow-hidden rounded-lg flex flex-col">
                    {/* Map Mismatch Warning Banner */}
                    {routeMapMismatch && selectedRoute.map_name && (
                      <WaypointMapWarningBanner
                        waypointMapName={selectedRoute.map_name}
                        currentMapName={currentMapName}
                        onSwitchMap={handleSwitchMap}
                        isLoading={isSwitchingMap}
                        className="mb-2 flex-shrink-0"
                      />
                    )}

                    {/* Map View - with dimming when map mismatched */}
                    <div className={`flex-1 min-h-0 ${routeMapMismatch ? 'opacity-50 pointer-events-none' : ''}`}>
                      <WaypointMapView
                        key={selectedRoute.id}  // Force re-render when route changes
                        className="w-full h-full"
                        onWaypointsChange={handleWaypointsChange}
                        activeRouteId={activeRouteId}
                        activeRouteName={selectedRoute.name}
                        onNavigationComplete={handleNavigationComplete}
                        initialWaypoints={transformedWaypoints}
                        showNavPlan={showNavPlan}
                        onToggleNavPlan={() => setShowNavPlan(!showNavPlan)}
                        showLocalCostmap={showLocalCostmap}
                        onToggleLocalCostmap={() => setShowLocalCostmap(v => !v)}
                        isPlaceAddMode={isPlaceAddMode}
                        onPlacePositionSet={handlePlacePositionSet}
                        places={places}
                        navigatingToPlaceId={navigatingToPlaceId}
                        pathTool={isPathDrawMode ? pathTool : null}
                        onPathStroke={handlePathStroke}
                        draftPathPoints={draftPathPoints}
                        showWaypoints={mapFocus === 'routes'}
                        showPlaces={mapFocus === 'places'}
                        showPaths={mapFocus === 'paths'}
                        paths={mapPaths}
                        selectedPathId={selectedPathId}
                        followingPathId={followingPathId}
                      />
                    </div>
                    {fullscreenButton}
                  </div>
                ) : (
                  <div className="w-full h-full relative overflow-hidden rounded-lg flex flex-col">
                    {/* Show map even without route for places */}
                    <div className="flex-1 min-h-0">
                      <WaypointMapView
                        className="w-full h-full"
                        showNavPlan={showNavPlan}
                        onToggleNavPlan={() => setShowNavPlan(!showNavPlan)}
                        showLocalCostmap={showLocalCostmap}
                        onToggleLocalCostmap={() => setShowLocalCostmap(v => !v)}
                        isPlaceAddMode={isPlaceAddMode}
                        onPlacePositionSet={handlePlacePositionSet}
                        places={places}
                        navigatingToPlaceId={navigatingToPlaceId}
                        pathTool={isPathDrawMode ? pathTool : null}
                        onPathStroke={handlePathStroke}
                        draftPathPoints={draftPathPoints}
                        showWaypoints={mapFocus === 'routes'}
                        showPlaces={mapFocus === 'places'}
                        showPaths={mapFocus === 'paths'}
                        paths={mapPaths}
                        selectedPathId={selectedPathId}
                        followingPathId={followingPathId}
                      />
                    </div>
                    {/* Overlay message when no route is selected */}
                    {!isPlaceAddMode && places.length === 0 && !isPathDrawMode && draftPathPoints.length === 0 && paths.length === 0 && (
                      <div className="absolute inset-0 flex items-center justify-center bg-black/30 pointer-events-none">
                        <div className="bg-white dark:bg-botbot-darkest rounded-lg p-6 text-center pointer-events-auto">
                          <Navigation2 className="w-12 h-12 mx-auto text-gray-400 dark:text-gray-600 mb-3" />
                          <h3 className="text-lg font-medium text-gray-700 dark:text-gray-300 mb-2">
                            {t('waypointsPage', 'noRouteSelected')}
                          </h3>
                          <p className="text-sm text-gray-500 dark:text-gray-400 mb-3">
                            {t('waypointsPage', 'noRouteSelectedHint')}
                          </p>
                          <button
                            onClick={() => setShowLeftPanel(true)}
                            className="md:hidden px-4 py-2 bg-primary hover:bg-primary/90 text-white rounded-lg transition-colors text-sm font-medium"
                          >
                            Open Waypoint Route List
                          </button>
                        </div>
                      </div>
                    )}
                    {fullscreenButton}
                  </div>
                )}
              </div>
            </div>
          </Container>
        </div>

        {/* Right Sidebar - Camera Feed */}
        <div className={`
          absolute md:relative md:translate-x-0 z-20 h-full right-0
          w-72 max-w-[85vw] border-l border-gray-200 dark:border-black
          bg-gray-50 dark:bg-botbot-darkest overflow-hidden flex flex-col
          transition-transform duration-300 ease-in-out
          ${showRightPanel ? 'translate-x-0' : 'translate-x-full'}
        `}>
          {/* Mobile Close Button */}
          <button
            onClick={() => setShowRightPanel(false)}
            className="md:hidden absolute top-2 left-2 p-1 rounded-lg bg-gray-200 dark:bg-botbot-dark z-10"
          >
            <X className="w-4 h-4" />
          </button>

          {/* Camera Feed at Top */}
          <div className="p-2 pl-10 md:pl-2 border-b border-gray-200 dark:border-gray-700">
            <h3 className="text-sm font-semibold text-gray-700 dark:text-gray-300 mb-2">{t('waypointsPage', 'cameraView')}</h3>
            <div className="w-full h-48 rounded-lg overflow-hidden border border-gray-300 dark:border-gray-700">
              <RosCameraImg cameraType="camera" overlay="none" />
            </div>
          </div>
        </div>
      </div>

      {/* Mobile Toggle Buttons */}
      <div className="md:hidden flex justify-between p-2 border-t border-gray-200 dark:border-black bg-white dark:bg-botbot-dark">
        <button
          onClick={() => {
            setShowLeftPanel(!showLeftPanel);
            setShowRightPanel(false);
          }}
          className="p-2 rounded-lg bg-gray-100 dark:bg-botbot-darker flex items-center gap-2"
        >
          <Navigation2 className="w-5 h-5" />
          <span className="text-sm font-medium">Routes, Places & Paths</span>
        </button>
        <button
          onClick={() => {
            setShowRightPanel(!showRightPanel);
            setShowLeftPanel(false);
          }}
          className="p-2 rounded-lg bg-gray-100 dark:bg-botbot-darker flex items-center gap-2"
        >
          <Menu className="w-5 h-5" />
          <span className="text-sm font-medium">{t('myUI', 'camera')}</span>
        </button>
      </div>

      <ConfirmModal
        isOpen={!!pendingDeleteRoute}
        onClose={() => setPendingDeleteRoute(null)}
        onConfirm={() => {
          if (pendingDeleteRoute) deleteRoute(pendingDeleteRoute.id);
        }}
        title="Delete Route"
        message={`Are you sure you want to delete "${pendingDeleteRoute?.name}"? This action cannot be undone.`}
        confirmText="Delete"
        variant="danger"
      />

      <ConfirmModal
        isOpen={!!pendingDeletePlace}
        onClose={() => setPendingDeletePlace(null)}
        onConfirm={() => {
          if (pendingDeletePlace) deletePlace(pendingDeletePlace.id);
        }}
        title="Delete Place"
        message={`Are you sure you want to delete "${pendingDeletePlace?.name}"? This action cannot be undone.`}
        confirmText="Delete"
        variant="danger"
      />

      <ConfirmModal
        isOpen={!!pendingDeletePath}
        onClose={() => setPendingDeletePath(null)}
        onConfirm={() => {
          if (pendingDeletePath) deletePath(pendingDeletePath.id);
        }}
        title="Delete Path"
        message={`Are you sure you want to delete "${pendingDeletePath?.name}"? This action cannot be undone.`}
        confirmText="Delete"
        variant="danger"
      />

      {isMapFullscreen && (
        <WaypointsFullscreenMap
          onClose={() => setIsMapFullscreen(false)}
          places={places}
          paths={paths}
          routes={waypointRoutes}
          currentMapName={currentMapName}
          // Open on whatever the editor map is showing now
          initialLayer={mapFocus}
          initialPathId={followingPathId ?? selectedPathId}
          initialRouteIds={activeRouteId ? [activeRouteId] : (selectedRoute ? [selectedRoute.id] : [])}
          navigatingToPlaceId={navigatingToPlaceId}
          followingPathId={followingPathId}
          activeRouteId={activeRouteId}
          showNavPlan={showNavPlan}
          onToggleNavPlan={() => setShowNavPlan(!showNavPlan)}
          showLocalCostmap={showLocalCostmap}
          onToggleLocalCostmap={() => setShowLocalCostmap(v => !v)}
          onGoToPlace={(placeId) => {
            const place = places.find(p => p.id === placeId);
            if (place) navigateToPlace(place);
          }}
          onStopPlace={stopPlaceNavigation}
          onFollowPath={(pathId) => {
            const path = paths.find(p => p.id === pathId);
            if (path) startFollowingPath(path);
          }}
          onStopPath={stopFollowingPath}
          onStartRoute={playRoute}
          onStopRoute={stopRoute}
        />
      )}
    </div>
  );
}