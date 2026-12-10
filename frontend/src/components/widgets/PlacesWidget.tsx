'use client';

import { useState, useEffect, useCallback } from 'react';
import { Widget } from './Widget';
import { MapPin, Navigation2, Square, Trash2, RefreshCw } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useLanguage } from '@/contexts/LanguageContext';
import { useRosMappingServices } from '@/hooks/ros/useRosMappingServices';
import useNav2Waypoints from '@/hooks/ros/useNav2Waypoints';
import { placesService, Place } from '@/services/places';
import { useDashboard } from '@/contexts/DashboardContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { useActiveCommand, useCommandScreen } from '@/contexts/ActiveCommandContext';
import { cn } from '@/utils/cn';

// Helper to normalize map names for comparison
function normalizeMapName(name: string): string {
  const fileName = name.split('/').pop() || name;
  return fileName.replace(/\.db$/i, '').toLowerCase().trim();
}

interface PlaceItemProps {
  place: Place;
  isSelected: boolean;
  isNavigating: boolean;
  onSelect: () => void;
  onNavigate: () => void;
  onStop: () => void;
  onDelete: () => void;
  disabled?: boolean;
}

function PlaceItem({
  place,
  isSelected,
  isNavigating,
  onSelect,
  onNavigate,
  onStop,
  onDelete,
  disabled,
}: PlaceItemProps) {
  return (
    <div
      onClick={!disabled ? onSelect : undefined}
      className={cn(
        "p-2 rounded-lg transition-all duration-200",
        "border border-transparent",
        !disabled && "cursor-pointer hover:bg-gray-50 dark:hover:bg-botbot-darker",
        isSelected && !isNavigating && "bg-primary/10 border-primary dark:bg-primary/20",
        isNavigating && "bg-green-50 border-green-500 dark:bg-green-900/20 dark:border-green-500",
        disabled && "opacity-50 cursor-not-allowed"
      )}
    >
      {/* Header row */}
      <div className="flex items-center justify-between mb-1">
        <div className="flex items-center gap-2 min-w-0 flex-1">
          <div className={cn(
            "w-3 h-3 flex-shrink-0",
            isNavigating
              ? "text-green-500"
              : isSelected
                ? "text-primary dark:text-botbot-accent"
                : "text-amber-500"
          )}>
            <MapPin className="w-3 h-3" />
          </div>
          <span className="font-medium truncate text-sm">{place.name}</span>
          {isNavigating && (
            <span className="text-xs px-1.5 py-0.5 rounded bg-green-500 text-white flex-shrink-0">
              Navigating
            </span>
          )}
        </div>
      </div>

      {/* Position info */}
      <div className="text-xs text-gray-500 dark:text-gray-400 pl-5 mb-2">
        ({place.x.toFixed(2)}, {place.y.toFixed(2)})
      </div>

      {/* Action buttons */}
      <div className="flex items-center gap-1 pl-5">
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
            disabled={disabled}
            className={cn(
              "flex items-center gap-1 px-2 py-1 rounded-md text-xs font-medium transition-colors",
              disabled
                ? "bg-gray-200 text-gray-400 cursor-not-allowed dark:bg-gray-700 dark:text-gray-500"
                : "bg-green-500 hover:bg-green-600 text-white"
            )}
          >
            <Navigation2 className="w-3 h-3" />
            Go to
          </button>
        )}
        <button
          onClick={(e) => { e.stopPropagation(); onDelete(); }}
          disabled={isNavigating}
          className={cn(
            "p-1.5 rounded-md transition-colors",
            isNavigating
              ? "text-gray-300 cursor-not-allowed"
              : "text-gray-500 hover:text-red-600 hover:bg-red-50 dark:text-gray-400 dark:hover:text-red-400 dark:hover:bg-red-900/20"
          )}
          title="Delete"
        >
          <Trash2 className="w-3.5 h-3.5" />
        </button>
      </div>
    </div>
  );
}

interface PlacesWidgetProps {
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

export function PlacesWidget({
  id,
  onRemove,
  onStartDrag,
  onEndDrag,
  initialPosition,
  initialSize = { width: 320, height: 400 },
  title = 'Places',
  props,
}: PlacesWidgetProps) {
  const { t } = useLanguage();
  const { updateWidgetProps } = useDashboard();
  const { connectionStatus } = useRobotConnection();
  const { getCurrentDatabase, isConnected: rosConnected } = useRosMappingServices();
  const { publishSingleGoal, cancelNavigation, isNavigating } = useNav2Waypoints();
  const confirmNavigation = useConfirmNavigation();
  const { user } = useSupabase();
  const { dispatch: notificationDispatch } = useNotifications();

  const [currentTitle, setCurrentTitle] = useState(props?.title || title);
  const [showSettings, setShowSettings] = useState(false);
  const [places, setPlaces] = useState<Place[]>([]);
  const [currentMapName, setCurrentMapName] = useState<string | null>(null);
  const [selectedPlace, setSelectedPlace] = useState<Place | null>(null);
  const [navigatingToPlaceId, setNavigatingToPlaceId] = useState<string | null>(null);
  const [isLoading, setIsLoading] = useState(true);
  const [isRefreshing, setIsRefreshing] = useState(false);

  // The hook's state starts over when the dashboard is reopened; the active
  // command still knows a place this widget sent
  const commandOrigin = `places-widget-${id}`;
  const { command, isOwnedBy } = useActiveCommand();
  useCommandScreen(commandOrigin);
  const ownedPlaceId = isOwnedBy(commandOrigin) && command?.kind === 'place' ? command.id : null;
  const isPlaceNavigating = isNavigating || ownedPlaceId !== null;

  useEffect(() => {
    if (ownedPlaceId) setNavigatingToPlaceId(prev => prev ?? ownedPlaceId);
  }, [ownedPlaceId]);

  const isRobotConnected = connectionStatus === 'connected';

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

  // Fetch current map name
  const fetchCurrentMap = useCallback(async () => {
    if (!rosConnected) {
      setCurrentMapName(null);
      return null;
    }
    try {
      const mapName = await getCurrentDatabase();
      setCurrentMapName(mapName);
      return mapName;
    } catch (error) {
      console.error('Failed to get current map:', error);
      setCurrentMapName(null);
      return null;
    }
  }, [rosConnected, getCurrentDatabase]);

  // Fetch places from database
  const fetchPlaces = useCallback(async () => {
    if (!user) return;

    try {
      const mapName = await fetchCurrentMap();

      if (mapName) {
        const data = await placesService.getPlacesByMap(mapName);
        setPlaces(data);
      } else {
        // Load all places if no map
        const data = await placesService.getPlaces();
        setPlaces(data);
      }
    } catch (error) {
      console.error('Failed to fetch places:', error);
    }
  }, [user, fetchCurrentMap]);

  // Initial load
  useEffect(() => {
    const load = async () => {
      setIsLoading(true);
      await fetchPlaces();
      setIsLoading(false);
    };
    load();
  }, [fetchPlaces]);

  // Subscribe to place changes
  useEffect(() => {
    if (!user) return;

    const channel = placesService.subscribeToPlaceChanges(() => {
      fetchPlaces();
    });

    return () => {
      channel.unsubscribe();
    };
  }, [user, fetchPlaces]);

  // Refresh current map when connection changes
  useEffect(() => {
    if (rosConnected) {
      fetchCurrentMap();
    }
  }, [rosConnected, fetchCurrentMap]);

  // Clear navigating state when navigation ends
  useEffect(() => {
    if (!isPlaceNavigating && navigatingToPlaceId) {
      setNavigatingToPlaceId(null);
    }
  }, [isPlaceNavigating, navigatingToPlaceId]);

  // Filter places by current map
  const filteredPlaces = places.filter(place => {
    if (!currentMapName || !place.map_name) return true; // Show all if no map
    return normalizeMapName(place.map_name) === normalizeMapName(currentMapName);
  });

  // Handle refresh
  const handleRefresh = async () => {
    setIsRefreshing(true);
    await fetchPlaces();
    setIsRefreshing(false);
  };

  // Navigate to place
  const navigateToPlace = async (place: Place) => {
    // Check map compatibility
    if (currentMapName && place.map_name) {
      const normalizedCurrent = normalizeMapName(currentMapName);
      const normalizedPlace = normalizeMapName(place.map_name);
      if (normalizedCurrent !== normalizedPlace) {
        notificationDispatch({
          type: 'ADD_NOTIFICATION',
          payload: {
            type: 'error',
            title: 'Wrong map',
            message: `This place requires map "${place.map_name}". Switch maps first.`
          }
        });
        return;
      }
    }

    if (!(await confirmNavigation())) return;

    // Cancel any existing navigation
    if (navigatingToPlaceId) {
      cancelNavigation();
    }

    setNavigatingToPlaceId(place.id);
    const success = publishSingleGoal(place.x, place.y, place.theta, {
      kind: 'place', origin: commandOrigin, id: place.id, label: place.name,
    });

    if (success) {
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'success',
          title: 'Navigation started',
          message: `Going to "${place.name}"`
        }
      });
    } else {
      setNavigatingToPlaceId(null);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: 'Navigation failed',
          message: 'Could not start navigation'
        }
      });
    }
  };

  // Stop navigation
  const stopNavigation = () => {
    cancelNavigation();
    setNavigatingToPlaceId(null);
    notificationDispatch({
      type: 'ADD_NOTIFICATION',
      payload: {
        type: 'info',
        title: 'Navigation stopped',
        message: 'Navigation has been cancelled'
      }
    });
  };

  // Delete place
  const deletePlace = async (placeId: string) => {
    const placeToDelete = places.find(p => p.id === placeId);

    try {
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
          title: 'Place deleted',
          message: placeToDelete ? `"${placeToDelete.name}" has been removed` : 'Place has been removed'
        }
      });
    } catch (error) {
      console.error('Failed to delete place:', error);
      notificationDispatch({
        type: 'ADD_NOTIFICATION',
        payload: {
          type: 'error',
          title: 'Failed to delete',
          message: 'Please try again'
        }
      });
    }
  };

  return (
    <Widget
      id={id}
      title={
        <div className="flex items-center">
          <MapPin className="mr-2 w-4 h-4" />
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

        {/* Header with map info and controls */}
        <div className="flex items-center justify-between mb-2 flex-shrink-0">
          <span className="text-xs text-gray-500 dark:text-gray-400 truncate">
            {currentMapName ? `Map: ${currentMapName}` : 'No map loaded'}
          </span>
          <button
            onClick={handleRefresh}
            disabled={isRefreshing}
            className={cn(
              "p-1.5 rounded-md transition-all duration-200",
              "hover:bg-gray-100 dark:hover:bg-botbot-darker",
              isRefreshing && "animate-spin"
            )}
            title="Refresh places"
          >
            <RefreshCw className="w-4 h-4" />
          </button>
        </div>

        {/* Places list */}
        <div className="flex-1 overflow-y-auto min-h-0 space-y-1">
          {isLoading ? (
            <div className="flex items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400">
              Loading...
            </div>
          ) : !isRobotConnected ? (
            <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
              <MapPin className="w-6 h-6 mb-1 opacity-50" />
              <span>{t('waypointsPage', 'connectToViewPlaces')}</span>
            </div>
          ) : !currentMapName ? (
            <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
              <MapPin className="w-6 h-6 mb-1 opacity-50" />
              <span>{t('waypointsPage', 'loadMapToSeePlaces')}</span>
            </div>
          ) : filteredPlaces.length === 0 ? (
            <div className="flex flex-col items-center justify-center py-4 text-sm text-gray-500 dark:text-gray-400 text-center px-2">
              <MapPin className="w-6 h-6 mb-1 opacity-50" />
              <span>{t('waypointsPage', 'noPlacesSaved')}</span>
            </div>
          ) : (
            filteredPlaces.map(place => (
              <PlaceItem
                key={place.id}
                place={place}
                isSelected={selectedPlace?.id === place.id}
                isNavigating={navigatingToPlaceId === place.id}
                onSelect={() => setSelectedPlace(place)}
                onNavigate={() => navigateToPlace(place)}
                onStop={stopNavigation}
                onDelete={() => deletePlace(place.id)}
                disabled={isPlaceNavigating && navigatingToPlaceId !== place.id}
              />
            ))
          )}
        </div>
      </div>
    </Widget>
  );
}
