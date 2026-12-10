'use client';

import { useCallback, useRef } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import * as ROSLIB from 'roslib';

interface MappingDatabase {
  name: string;
  path: string;
  size?: string;
  lastModified?: string;
}

/**
 * Graph statistics and quality heuristic for one map, as returned in the
 * `data` field of /analyze_map.
 *
 * Fields are optional because the robot may add metrics over time and the
 * interface deliberately carries them as JSON so it need not change. Read
 * defensively rather than assuming any given key is present.
 */
export interface MapAnalysis {
  /** Database filename, e.g. "office.db". */
  map?: string;
  size_mb?: number;
  /** RTAB-Map version that produced the map. */
  version?: string;
  /** Keyframes: poses captured along the trajectory. */
  nodes?: number;
  /** How many mapping runs were merged into this map. */
  map_sessions?: number;
  /** Counts per rtabmap Link::Type (Neighbor, GlobalLoopClosure, ...). */
  links?: Record<string, number>;
  total_links?: number;
  /** Global + local loop closures. */
  loop_closures?: number;
  /** Appearance-based closures — the strongest robustness signal. */
  global_loop_closures?: number;
  /** loop_closures / nodes. Above 1 means heavy revisiting, a well-tied map. */
  lc_ratio?: number;
  path_length_m?: number;
  extent_m?: { x?: number; y?: number; z?: number };
  quality?: {
    score?: number;
    max?: number;
    reasons?: string[];
  };
  /** Pre-formatted multi-line report, for a details view. */
  report?: string;
}

interface ServiceResponse {
  success: boolean;
  message: string;
  db_files?: string[];
}

/** Cap for services an older robot image may not offer (rosbridge never calls back). */
const PARAM_SERVICE_TIMEOUT_MS = 5000;

export function useRosMappingServices() {
  const { connection, connectionStatus } = useRobotConnection();
  const { dispatch } = useNotifications();
  const ros = connection.ros;
  const isConnected = connectionStatus === 'connected';
  const servicesRef = useRef<{ [key: string]: ROSLIB.Service<unknown, unknown> }>({});
  const servicesRosRef = useRef<ROSLIB.Ros | null>(null);

  const addNotification = useCallback((notification: { type: 'success' | 'error' | 'info' | 'warning'; title: string; message: string }) => {
    dispatch({
      type: 'ADD_NOTIFICATION',
      payload: notification,
    });
  }, [dispatch]);

  const getService = useCallback((serviceName: string, serviceType: string) => {
    if (!ros || !isConnected) {
      throw new Error('ROS is not connected');
    }

    // A reconnect creates a new Ros instance; services bound to the old one
    // would queue requests forever, so drop the cache when it changes.
    if (servicesRosRef.current !== ros) {
      servicesRef.current = {};
      servicesRosRef.current = ros;
    }

    const key = `${serviceName}_${serviceType}`;
    if (!servicesRef.current[key]) {
      servicesRef.current[key] = new ROSLIB.Service({
        ros,
        name: serviceName,
        serviceType,
      });
    }
    return servicesRef.current[key];
  }, [ros, isConnected]);

  const listDatabaseFiles = useCallback(async (): Promise<string[]> => {
    try {
      const service = getService(
        '/list_db_files',
        'bot_custom_interfaces/srv/ListDbFiles'
      );

      return new Promise((resolve, reject) => {
        const request = {};

        service.callService(request, (res: unknown) => {
          const response = res as ServiceResponse;
          if (response.success) {
            resolve(response.db_files || []);
          } else {
            reject(new Error(response.message || 'Failed to list database files'));
          }
        }, (error: unknown) => {
          reject(new Error(String(error)));
        });
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : 'Failed to list maps';
      addNotification({
        type: 'error',
        title: 'List Maps Failed',
        message,
      });
      throw error;
    }
  }, [getService, addNotification]);

  const loadDatabase = useCallback(async (databasePath: string, clearDb: boolean = false): Promise<void> => {
    try {
      const service = getService(
        '/load_database',
        'bot_custom_interfaces/srv/LoadDB'
      );

      return new Promise((resolve, reject) => {
        const request = {
          database_path: databasePath,
          clear_db: clearDb,
        };

        service.callService(request, (res: unknown) => {
          const response = res as ServiceResponse;
          if (response.success) {
            addNotification({
              type: 'success',
              title: 'Map Loaded',
              message: `Successfully loaded map: ${databasePath}`,
            });
            resolve();
          } else {
            reject(new Error(response.message || 'Failed to load database'));
          }
        }, (error: unknown) => {
          reject(new Error(String(error)));
        });
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : 'Failed to load map';
      addNotification({
        type: 'error',
        title: 'Load Map Failed',
        message,
      });
      throw error;
    }
  }, [getService, addNotification]);

  const setMappingMode = useCallback(async (
    databasePath?: string,
    clearDb: boolean = false,
    notification?: { successTitle?: string; successMessage?: string }
  ): Promise<void> => {
    try {
      const service = getService(
        '/set_mapping',
        'bot_custom_interfaces/srv/SetMapping'
      );

      return new Promise((resolve, reject) => {
        const request = {
          database_path: databasePath || '',
          clear_db: clearDb,
        };

        service.callService(request, (res: unknown) => {
          const response = res as ServiceResponse;
          if (response.success) {
            const mapName = databasePath || 'current database';
            addNotification({
              type: 'success',
              title: notification?.successTitle ?? 'Mapping Mode Started',
              message: notification?.successMessage ?? `Now mapping with ${mapName}`,
            });
            resolve();
          } else {
            reject(new Error(response.message || 'Failed to set mapping mode'));
          }
        }, (error: unknown) => {
          reject(new Error(String(error)));
        });
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : 'Failed to start mapping';
      addNotification({
        type: 'error',
        title: 'Start Mapping Failed',
        message,
      });
      throw error;
    }
  }, [getService, addNotification]);

  const setLocalizationMode = useCallback(async (): Promise<void> => {
    try {
      const service = getService(
        '/set_localization',
        'bot_custom_interfaces/srv/SetLocalization'
      );

      return new Promise((resolve, reject) => {
        const request = {};

        service.callService(request, (res: unknown) => {
          const response = res as ServiceResponse;
          if (response.success) {
            addNotification({
              type: 'success',
              title: 'Localization Mode',
              message: 'Switched to localization mode',
            });
            resolve();
          } else {
            reject(new Error(response.message || 'Failed to set localization mode'));
          }
        }, (error: unknown) => {
          reject(new Error(String(error)));
        });
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : 'Failed to switch to localization';
      addNotification({
        type: 'error',
        title: 'Localization Failed',
        message,
      });
      throw error;
    }
  }, [getService, addNotification]);

  const saveDatabase = useCallback(async (): Promise<void> => {
    try {
      const service = getService(
        '/save_database',
        'bot_custom_interfaces/srv/SaveDatabase'
      );

      return new Promise((resolve, reject) => {
        const request = {};

        service.callService(request, (res: unknown) => {
          const response = res as ServiceResponse;
          if (response.success) {
            addNotification({
              type: 'success',
              title: 'Map Saved',
              message: 'Map has been saved successfully',
            });
            resolve();
          } else {
            reject(new Error(response.message || 'Failed to save database'));
          }
        }, (error: unknown) => {
          reject(new Error(String(error)));
        });
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : 'Failed to save map';
      addNotification({
        type: 'error',
        title: 'Save Map Failed',
        message,
      });
      throw error;
    }
  }, [getService, addNotification]);

  const deleteDatabase = useCallback(async (databasePath: string): Promise<void> => {
    try {
      const service = getService(
        '/delete_database',
        'bot_custom_interfaces/srv/DeleteDB'
      );

      return new Promise((resolve, reject) => {
        const request = {
          database_path: databasePath,
        };

        service.callService(request, (res: unknown) => {
          const response = res as ServiceResponse;
          if (response.success) {
            addNotification({
              type: 'success',
              title: 'Map Deleted',
              message: `Successfully deleted map: ${databasePath}`,
            });
            resolve();
          } else {
            reject(new Error(response.message || 'Failed to delete database'));
          }
        }, (error: unknown) => {
          reject(new Error(String(error)));
        });
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : 'Failed to delete map';
      addNotification({
        type: 'error',
        title: 'Delete Map Failed',
        message,
      });
      throw error;
    }
  }, [getService, addNotification]);

  const getCurrentDatabase = useCallback(async (): Promise<string | null> => {
    try {
      const service = getService(
        '/get_current_database',
        'std_srvs/srv/Trigger'
      );

      return new Promise((resolve) => {
        service.callService({}, (res: unknown) => {
          const response = res as { success: boolean; message: string };
          if (response.success) {
            // message contains the database name/path
            resolve(response.message || null);
          } else {
            resolve(null); // No active database, not an error
          }
        }, (error: unknown) => {
          // Service unavailable - resolve null (no active map)
          console.warn('get_current_database service unavailable:', error);
          resolve(null);
        });
      });
    } catch {
      return null;
    }
  }, [getService]);

  /**
   * The map the robot loads on boot (robot_config.yaml `default_map`, e.g.
   * "office.db"), via rtab_manager's /get_default_map.
   *
   * Resolves null when unset or when the service is unavailable. Capped with a
   * timeout because rosbridge never calls back for a service nobody offers,
   * and older robots do not have this one.
   */
  const getDefaultMap = useCallback(async (): Promise<string | null> => {
    try {
      const service = getService(
        '/get_default_map',
        'std_srvs/srv/Trigger'
      );

      return new Promise((resolve) => {
        const timeoutId = setTimeout(() => resolve(null), PARAM_SERVICE_TIMEOUT_MS);
        service.callService({}, (res: unknown) => {
          clearTimeout(timeoutId);
          const response = res as { success: boolean; message: string };
          resolve(response?.success && response.message ? response.message : null);
        }, (error: unknown) => {
          clearTimeout(timeoutId);
          console.warn('get_default_map service unavailable:', error);
          resolve(null);
        });
      });
    } catch {
      return null;
    }
  }, [getService]);

  /**
   * Makes `databasePath` (a .db filename from /list_db_files) the map the robot
   * loads on boot. Only writes robot_config.yaml; the map that is loaded right
   * now does not change.
   */
  const setDefaultMap = useCallback(async (databasePath: string): Promise<void> => {
    const service = getService(
      '/set_default_map',
      'bot_custom_interfaces/srv/SetDefaultMap'
    );

    return new Promise((resolve, reject) => {
      const timeoutId = setTimeout(
        () => reject(new Error('Timed out waiting for /set_default_map')),
        PARAM_SERVICE_TIMEOUT_MS
      );
      service.callService({ map_name: databasePath }, (res: unknown) => {
        clearTimeout(timeoutId);
        const response = res as ServiceResponse;
        if (response.success) {
          resolve();
        } else {
          reject(new Error(response.message || 'Failed to set default map'));
        }
      }, (error: unknown) => {
        clearTimeout(timeoutId);
        reject(new Error(String(error)));
      });
    });
  }, [getService]);

  /**
   * Reads a map's graph statistics and quality heuristic. Analysis is read-only
   * and runs against the .db directly, so it is safe to call on any map —
   * including one that is not loaded.
   *
   * Resolves null when the service is unavailable (older robot) or the analysis
   * fails, so callers can simply hide the panel rather than surface an error.
   */
  const analyzeMap = useCallback(async (databasePath: string): Promise<MapAnalysis | null> => {
    try {
      const service = getService(
        '/analyze_map',
        'bot_custom_interfaces/srv/AnalyzeMap'
      );

      return new Promise((resolve) => {
        service.callService(
          { database_path: databasePath },
          (res: unknown) => {
            const response = res as { success: boolean; message: string; data: string };
            if (!response?.success || !response.data) {
              resolve(null);
              return;
            }
            try {
              // Every metric lives in `data`; `message` is only a one-line summary.
              resolve(JSON.parse(response.data) as MapAnalysis);
            } catch {
              console.warn('analyze_map returned unparseable data');
              resolve(null);
            }
          },
          (error: unknown) => {
            console.warn('analyze_map service unavailable:', error);
            resolve(null);
          }
        );
      });
    } catch {
      return null;
    }
  }, [getService]);

  const formatDatabaseInfo = useCallback((dbFiles: string[]): MappingDatabase[] => {
    return dbFiles.map(file => ({
      name: file.replace('.db', ''),
      path: file,
      size: 'Unknown',
      lastModified: 'Unknown',
    }));
  }, []);

  return {
    isConnected,
    listDatabaseFiles,
    loadDatabase,
    setMappingMode,
    setLocalizationMode,
    saveDatabase,
    deleteDatabase,
    getCurrentDatabase,
    getDefaultMap,
    setDefaultMap,
    analyzeMap,
    formatDatabaseInfo,
  };
}