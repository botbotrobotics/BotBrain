'use client';

import { createContext, useContext, useState, useEffect, ReactNode, useCallback, useMemo } from 'react';
import { useActiveWaypoint } from './ActiveWaypointContext';

export interface NavigationTarget {
  id: string;
  x: number;
  y: number;
  theta: number;
  type: 'waypoint_route' | 'single_goal';
  index?: number;        // For route waypoints (0-based)
  isCurrent: boolean;    // Is this the current active target?
  isReached: boolean;    // Has this target been reached?
}

export interface SingleGoal {
  x: number;
  y: number;
  theta: number;
}

interface NavigationTargetsContextType {
  targets: NavigationTarget[];
  currentTarget: NavigationTarget | null;
  isNavigating: boolean;
  singleGoal: SingleGoal | null;
  setSingleGoal: (goal: SingleGoal | null) => void;
}

const NavigationTargetsContext = createContext<NavigationTargetsContextType | null>(null);

// Default values when no provider is present
const defaultValue: NavigationTargetsContextType = {
  targets: [],
  currentTarget: null,
  isNavigating: false,
  singleGoal: null,
  setSingleGoal: () => {},
};

export function NavigationTargetsProvider({ children }: { children: ReactNode }) {
  // Get route waypoints from ActiveWaypointContext
  const {
    routeWaypoints,
    currentWaypointIndex,
    isRouteActive,
  } = useActiveWaypoint();

  // Track single "Go To" goals
  const [singleGoal, setSingleGoal] = useState<SingleGoal | null>(null);

  // Clear single goal when a route becomes active
  useEffect(() => {
    if (isRouteActive) {
      setSingleGoal(null);
    }
  }, [isRouteActive]);

  // Compute unified targets list
  const targets = useMemo<NavigationTarget[]>(() => {
    const result: NavigationTarget[] = [];

    // Add route waypoints if route is active
    if (isRouteActive && routeWaypoints.length > 0) {
      routeWaypoints.forEach((wp, index) => {
        result.push({
          id: wp.id,
          x: wp.x,
          y: wp.y,
          theta: wp.theta,
          type: 'waypoint_route',
          index,
          isCurrent: index === currentWaypointIndex,
          isReached: index < currentWaypointIndex,
        });
      });
    }

    // Add single goal if set and no active route
    if (singleGoal && !isRouteActive) {
      result.push({
        id: 'single-goal',
        x: singleGoal.x,
        y: singleGoal.y,
        theta: singleGoal.theta,
        type: 'single_goal',
        isCurrent: true,
        isReached: false,
      });
    }

    return result;
  }, [routeWaypoints, currentWaypointIndex, isRouteActive, singleGoal]);

  // Get the current target (the one being navigated to)
  const currentTarget = useMemo<NavigationTarget | null>(() => {
    return targets.find(t => t.isCurrent) || null;
  }, [targets]);

  // Determine if navigation is active
  const isNavigating = isRouteActive || singleGoal !== null;

  // Memoize the setSingleGoal callback
  const setSingleGoalCallback = useCallback((goal: SingleGoal | null) => {
    setSingleGoal(goal);
  }, []);

  const value = useMemo<NavigationTargetsContextType>(() => ({
    targets,
    currentTarget,
    isNavigating,
    singleGoal,
    setSingleGoal: setSingleGoalCallback,
  }), [targets, currentTarget, isNavigating, singleGoal, setSingleGoalCallback]);

  return (
    <NavigationTargetsContext.Provider value={value}>
      {children}
    </NavigationTargetsContext.Provider>
  );
}

export function useNavigationTargets() {
  const context = useContext(NavigationTargetsContext);
  // Return default values if no provider, allowing component to work everywhere
  return context ?? defaultValue;
}
