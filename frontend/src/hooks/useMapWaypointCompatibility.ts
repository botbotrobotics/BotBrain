'use client';

import { useState, useEffect, useCallback } from 'react';
import { useRosMappingServices } from '@/hooks/ros/useRosMappingServices';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

interface MapWaypointCompatibility {
  currentMapName: string | null;
  waypointMapName: string | null;
  isCompatible: boolean;
  isLoading: boolean;
  isRobotConnected: boolean;
  switchToWaypointMap: () => Promise<boolean>;
  refreshCurrentMap: () => Promise<void>;
}

// Helper to normalize map names for comparison
export function normalizeMapName(name: string): string {
  // Remove path prefix if present, remove .db extension
  const fileName = name.split('/').pop() || name;
  return fileName
    .replace(/\.db$/i, '')
    .toLowerCase()
    .trim();
}

export function useMapWaypointCompatibility(waypointMapName: string | null): MapWaypointCompatibility {
  const { connectionStatus } = useRobotConnection();
  const { getCurrentDatabase, loadDatabase, isConnected } = useRosMappingServices();
  const [currentMapName, setCurrentMapName] = useState<string | null>(null);
  const [isLoading, setIsLoading] = useState(true);

  const isRobotConnected = connectionStatus === 'connected';

  const refreshCurrentMap = useCallback(async () => {
    if (!isConnected) {
      setCurrentMapName(null);
      setIsLoading(false);
      return;
    }

    try {
      setIsLoading(true);
      const mapName = await getCurrentDatabase();
      setCurrentMapName(mapName);
    } catch (error) {
      console.error('Failed to get current map:', error);
      setCurrentMapName(null);
    } finally {
      setIsLoading(false);
    }
  }, [isConnected, getCurrentDatabase]);

  // Fetch current map on mount and when connection changes
  useEffect(() => {
    refreshCurrentMap();
  }, [refreshCurrentMap]);

  // Check compatibility - compatible if:
  // - No waypoint map specified (legacy route)
  // - No current map loaded (can't verify)
  // - Robot not connected (can't verify)
  // - Map names match (normalized comparison)
  const isCompatible =
    !waypointMapName ||
    !currentMapName ||
    !isRobotConnected ||
    normalizeMapName(waypointMapName) === normalizeMapName(currentMapName);

  const switchToWaypointMap = useCallback(async (): Promise<boolean> => {
    if (!waypointMapName || !isConnected) return false;

    try {
      await loadDatabase(waypointMapName, false);
      await refreshCurrentMap();
      return true;
    } catch (error) {
      console.error('Failed to switch map:', error);
      return false;
    }
  }, [waypointMapName, isConnected, loadDatabase, refreshCurrentMap]);

  return {
    currentMapName,
    waypointMapName,
    isCompatible,
    isLoading,
    isRobotConnected,
    switchToWaypointMap,
    refreshCurrentMap,
  };
}
