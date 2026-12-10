'use client';

import { createContext, useContext, useState, ReactNode, useCallback } from 'react';

interface RouteWaypoint {
  id: string;
  x: number;
  y: number;
  theta: number;
}

interface ActiveWaypointContextType {
  routeWaypoints: RouteWaypoint[];
  currentWaypointIndex: number;
  isRouteActive: boolean;
  setRouteWaypoints: (waypoints: RouteWaypoint[]) => void;
  setCurrentWaypointIndex: (index: number) => void;
  setIsRouteActive: (active: boolean) => void;
  clearRoute: () => void;
}

const ActiveWaypointContext = createContext<ActiveWaypointContextType | null>(null);

// Default values when no provider is present (for components used outside cockpit)
const defaultValue: ActiveWaypointContextType = {
  routeWaypoints: [],
  currentWaypointIndex: 0,
  isRouteActive: false,
  setRouteWaypoints: () => {},
  setCurrentWaypointIndex: () => {},
  setIsRouteActive: () => {},
  clearRoute: () => {},
};

export function ActiveWaypointProvider({ children }: { children: ReactNode }) {
  const [routeWaypoints, setRouteWaypoints] = useState<RouteWaypoint[]>([]);
  const [currentWaypointIndex, setCurrentWaypointIndex] = useState(0);
  const [isRouteActive, setIsRouteActive] = useState(false);

  const clearRoute = useCallback(() => {
    setRouteWaypoints([]);
    setCurrentWaypointIndex(0);
    setIsRouteActive(false);
  }, []);

  return (
    <ActiveWaypointContext.Provider value={{
      routeWaypoints,
      currentWaypointIndex,
      isRouteActive,
      setRouteWaypoints,
      setCurrentWaypointIndex,
      setIsRouteActive,
      clearRoute,
    }}>
      {children}
    </ActiveWaypointContext.Provider>
  );
}

export function useActiveWaypoint() {
  const context = useContext(ActiveWaypointContext);
  // Return default values if no provider, allowing component to work everywhere
  return context ?? defaultValue;
}
