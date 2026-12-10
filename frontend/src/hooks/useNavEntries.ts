'use client';

import type React from 'react';
import { usePathname } from 'next/navigation';
import {
  Network,
  Layout,
  Sparkles,
  MapIcon,
  Heart,
  Settings,
  LayoutDashboard,
  Navigation,
  SlidersHorizontal,
} from 'lucide-react';
import useMenuActions from '@/hooks/useMenuActions';
import { useHeader, ExtrasAnchor } from '@/contexts/HeaderContext';
import { MenuActionType } from '@/types/RobotActionTypes';

export type NavIcon = React.ComponentType<{ className?: string; size?: number }>;

export interface NavEntry {
  /** Stable key, also what nav_preferences.favorites stores */
  key: string;
  action: MenuActionType;
  /** Lucide icon, or null to use the legacy SVG named by action.icon */
  icon: NavIcon | null;
  /** Routes that light this entry up; empty for panel entries */
  routes: string[];
  /** 'panel' entries open a panel instead of navigating (Extras) */
  kind: 'page' | 'panel';
}

// Lucide icon per entry; null keeps the custom SVG (the Cockpit robot head)
const ICONS: Record<string, NavIcon | null> = {
  dashboard: LayoutDashboard,
  fleet: Network,
  home: null,
  myUi: Layout,
  ai: Sparkles,
  maps: MapIcon,
  waypoints: Navigation,
  botbrain: Heart,
  settings: Settings,
  extras: SlidersHorizontal,
};

const ROUTES: Record<string, string[]> = {
  dashboard: ['/dashboard'],
  fleet: ['/fleet'],
  home: ['/cockpit'],
  myUi: ['/my-ui'],
  settings: ['/settings'],
  ai: ['/ai'],
  maps: ['/maps'],
  waypoints: ['/waypoints'],
  botbrain: ['/botbrain'],
};

/** Top-nav targets worth warming in the router cache */
export const NAV_PREFETCH_ROUTES = [
  '/dashboard',
  '/fleet',
  '/cockpit',
  '/my-ui',
  '/maps',
  '/waypoints',
  '/botbrain',
  '/ai',
  '/settings',
];

export function isRouteActive(routes: string[], pathname: string): boolean {
  return routes.some((route) => pathname === route || pathname.startsWith(route + '/'));
}

/**
 * Every top-nav entry, in menu order. The header tabs, the ☰ tabs menu and
 * the mobile control center all read from here so they never disagree.
 */
export default function useNavEntries() {
  const menuActions = useMenuActions();
  const { extrasBarVisible, setExtrasBarVisible, setExtrasAnchor } = useHeader();
  const pathname = usePathname();

  const page = (key: keyof typeof menuActions): NavEntry => ({
    key,
    action: menuActions[key],
    icon: ICONS[key] ?? null,
    routes: ROUTES[key] ?? [],
    kind: 'page',
  });

  const entries: NavEntry[] = [
    page('dashboard'),
    page('fleet'),
    page('home'),
    page('myUi'),
    page('maps'),
    page('waypoints'),
    page('botbrain'),
    page('ai'),
    page('settings'),
    {
      key: 'extras',
      action: menuActions.extras,
      icon: ICONS.extras,
      routes: [],
      kind: 'panel',
    },
  ];

  const isActive = (entry: NavEntry): boolean =>
    entry.kind === 'panel' ? extrasBarVisible : isRouteActive(entry.routes, pathname);

  /**
   * Opens the entry. `from` says where it was clicked, so the Extras panel
   * can open next to that spot.
   */
  const activate = (entry: NavEntry, from: ExtrasAnchor) => {
    if (entry.kind === 'panel') {
      setExtrasAnchor(from);
      setExtrasBarVisible(!extrasBarVisible);
      return;
    }
    entry.action.action();
  };

  return { entries, isActive, activate };
}
