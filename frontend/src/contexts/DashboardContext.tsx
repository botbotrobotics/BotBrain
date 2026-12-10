'use client';

import React, { createContext, useContext, useState, useEffect, useRef } from 'react';
import { auditLogger } from '@/utils/audit-logger';
import { findFreePosition } from '@/utils/my-ui/placement';

// Add a simple uuid generator
export function generateId() {
  return 'xxxxxxxx-xxxx-4xxx-yxxx-xxxxxxxxxxxx'.replace(/[xy]/g, function (c) {
    const r = (Math.random() * 16) | 0;
    const v = c === 'x' ? r : (r & 0x3) | 0x8;
    return v.toString(16);
  });
}

export type WidgetType =
  | 'camera'
  | 'gauge'
  | 'visualization3d'
  | 'info'
  | 'chat'
  | 'button'
  | 'buttonGroup'
  | 'sidewaysgauge'
  | 'joystick'
  | 'map'
  | 'aiStream'
  | 'recentDetections'
  | 'mapsManagement'
  | 'recorder'
  | 'waypoints'
  | 'places';

export interface Widget {
  id: string;
  type: WidgetType;
  position: { x: number; y: number };  // Made position required
  size: { width: number; height: number };
  props?: Record<string, any>;
}

interface DashboardContextType {
  widgets: Widget[];
  addWidget: (type: WidgetType, initialProps?: Record<string, any>) => void;
  removeWidget: (id: string) => void;
  updateWidgetPosition: (
    id: string,
    position: { x: number; y: number }
  ) => void;
  updateWidgetSize: (
    id: string,
    size: { width: number; height: number }
  ) => void;
  updateWidgetProps: (id: string, props: Record<string, any>) => void;
  duplicateWidget: (id: string) => void;
  clearWidgets: () => void;
  saveLayout: () => boolean;
  loadLayout: () => boolean;
  isEditMode: boolean;
  setEditMode: (value: boolean) => void;
  focusedWidgetId: string | null;
  focusWidget: (id: string) => void;
}

const DashboardContext = createContext<DashboardContextType | undefined>(
  undefined
);

const DEFAULT_STORAGE_KEY = 'dashboard-widgets';
const EDIT_MODE_STORAGE_KEY = 'dashboard-edit-mode';

export function DashboardProvider({ children, storageKey = DEFAULT_STORAGE_KEY }: { children: React.ReactNode; storageKey?: string }) {
  const [widgets, setWidgets] = useState<Widget[]>([]);
  const [isEditMode, setIsEditMode] = useState(true);
  const [focusedWidgetId, setFocusedWidgetId] = useState<string | null>(null);
  const hasLoadedRef = useRef(false);

  // Load widgets and edit-mode preference from localStorage on initial render
  useEffect(() => {
    loadSavedWidgets();
    try {
      const savedEditMode = localStorage.getItem(EDIT_MODE_STORAGE_KEY);
      if (savedEditMode !== null) {
        setIsEditMode(savedEditMode === 'true');
      }
    } catch {
      // localStorage unavailable; keep default
    }
  }, []);

  // Auto-save widgets to localStorage whenever they change (after initial load,
  // so an empty dashboard persists as empty instead of resurrecting old widgets)
  useEffect(() => {
    if (!hasLoadedRef.current) {
      hasLoadedRef.current = true;
      return;
    }
    try {
      localStorage.setItem(storageKey, JSON.stringify(widgets));
    } catch (error) {
      console.error('Failed to auto-save widgets to localStorage', error);
    }
  }, [widgets]);

  const setEditMode = (value: boolean) => {
    setIsEditMode(value);
    try {
      localStorage.setItem(EDIT_MODE_STORAGE_KEY, String(value));
    } catch {
      // localStorage unavailable; state still updates for this session
    }
  };

  const focusWidget = (id: string) => {
    setFocusedWidgetId(id);
  };

  const loadSavedWidgets = () => {
    try {
      const savedWidgets = localStorage.getItem(storageKey);
      if (savedWidgets) {
        const parsed: Widget[] = JSON.parse(savedWidgets);
        // Deduplicate widgets by ID to prevent React key errors
        const uniqueWidgets = parsed.filter(
          (widget, index, self) =>
            index === self.findIndex((w) => w.id === widget.id)
        );
        // If duplicates were found, save the cleaned version
        if (uniqueWidgets.length !== parsed.length) {
          console.warn('Removed duplicate widgets from saved layout');
          localStorage.setItem(storageKey, JSON.stringify(uniqueWidgets));
        }
        setWidgets(uniqueWidgets);
        return true;
      }
      return false;
    } catch (error) {
      console.error('Failed to load widgets from localStorage', error);
    }

    return false;
  };

  const addWidget = (type: WidgetType, widgetData?: Record<string, any>) => {
    // Default position and size
    let defaultPosition = { x: 50, y: 50 };
    let defaultSize = { width: 400, height: 300 };
    
    // If no position provided, find a free spot that doesn't overlap existing widgets
    if (!widgetData?.position) {
      const container = document.querySelector('[data-dashboard-container]');
      if (container) {
        const rect = container.getBoundingClientRect();
        defaultPosition = findFreePosition(
          widgets,
          widgetData?.size ?? defaultSize,
          { width: rect.width, height: rect.height }
        );
      }
    }

    const newWidget: Widget = {
      id: widgetData?.id ?? generateId(),
      type,
      position: widgetData?.position ?? defaultPosition,
      size: widgetData?.size ?? defaultSize,
      props: widgetData?.props,
    };

    setWidgets((prev) => [...prev, newWidget]);
    
    // Log widget addition
    auditLogger.log({
      event_type: 'system',
      event_action: 'settings_updated',
      event_details: {
        action: 'widget_added',
        widget_type: type,
        widget_id: newWidget.id,
        widget_props: widgetData?.props
      }
    });
  };

  const removeWidget = (id: string) => {
    const widgetToRemove = widgets.find(w => w.id === id);
    setWidgets((prev) => prev.filter((widget) => widget.id !== id));
    
    // Log widget removal
    if (widgetToRemove) {
      auditLogger.log({
        event_type: 'system',
        event_action: 'settings_updated',
        event_details: {
          action: 'widget_removed',
          widget_type: widgetToRemove.type,
          widget_id: id
        }
      });
    }
  };

  const updateWidgetPosition = (
    id: string,
    position: { x: number; y: number }
  ) => {
    setWidgets((prev) =>
      prev.map((widget) =>
        widget.id === id ? { ...widget, position } : widget
      )
    );
  };

  const updateWidgetSize = (
    id: string,
    size: { width: number; height: number }
  ) => {
    setWidgets((prev) =>
      prev.map((widget) => (widget.id === id ? { ...widget, size } : widget))
    );
  };

  const updateWidgetProps = (id: string, props: Record<string, any>) => {
    setWidgets((prev) =>
      prev.map((widget) =>
        widget.id === id
          ? { ...widget, props: { ...widget.props, ...props } }
          : widget
      )
    );
  };

  const duplicateWidget = (id: string) => {
    const source = widgets.find((w) => w.id === id);
    if (!source) return;

    let position = { x: source.position.x + 24, y: source.position.y + 24 };
    const container = document.querySelector('[data-dashboard-container]');
    if (container) {
      const rect = container.getBoundingClientRect();
      position = {
        x: Math.max(0, Math.min(position.x, rect.width - source.size.width)),
        y: Math.max(0, Math.min(position.y, rect.height - source.size.height)),
      };
    }

    const clone: Widget = {
      id: generateId(),
      type: source.type,
      position,
      size: { ...source.size },
      props: source.props ? JSON.parse(JSON.stringify(source.props)) : undefined,
    };
    setWidgets((prev) => [...prev, clone]);
    setFocusedWidgetId(clone.id);

    auditLogger.log({
      event_type: 'system',
      event_action: 'settings_updated',
      event_details: {
        action: 'widget_added',
        widget_type: source.type,
        widget_id: clone.id,
        duplicated_from: id,
      },
    });
  };

  const clearWidgets = () => {
    setWidgets([]);
  };

  const saveLayout = () => {
    try {
      localStorage.setItem(storageKey, JSON.stringify(widgets));
      return true;
    } catch (error) {
      console.error('Failed to save widgets to localStorage', error);
    }
    return false;
  };

  const loadLayout = () => {
    return loadSavedWidgets();
  };

  return (
    <DashboardContext.Provider
      value={{
        widgets,
        addWidget,
        removeWidget,
        updateWidgetPosition,
        updateWidgetSize,
        updateWidgetProps,
        duplicateWidget,
        clearWidgets,
        saveLayout,
        loadLayout,
        isEditMode,
        setEditMode,
        focusedWidgetId,
        focusWidget,
      }}
    >
      {children}
    </DashboardContext.Provider>
  );
}

export function useDashboard() {
  const context = useContext(DashboardContext);
  if (context === undefined) {
    throw new Error('useDashboard must be used within a DashboardProvider');
  }
  return context;
}
