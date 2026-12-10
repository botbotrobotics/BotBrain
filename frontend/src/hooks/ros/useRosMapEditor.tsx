'use client';

import { useCallback, useRef, useState } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useNotifications } from '@/contexts/NotificationsContext';
import { OccupancyGrid } from '@/interfaces/ros/OccupancyGrid';
import { OccupancyGridMessage } from '@/utils/ros/occupancyGridConversion';
import * as ROSLIB from 'roslib';

export type MapEditorRosStatus = 'idle' | 'loading' | 'publishing' | 'saving' | 'reloading' | 'error';

const GET_MAP_TIMEOUT_MS = 10000;
const SAVE_MAP_TIMEOUT_MS = 15000;
// Temp topic the browser publishes the edited grid on; map_saver reads it back.
const EDITED_MAP_TOPIC = '/edited_map';
// Thresholds map_saver uses to quantize the published grid AND writes into
// the map yaml. Unknown cells are stored as gray 205 (occupancy ratio
// ~0.19607), so a yaml free_thresh at or above that makes every unknown cell
// reload as free — and with track_unknown_space the planner would then route
// through never-seen space. 0.1 keeps free (254 -> 0.004) and unknown clearly
// apart; it is also what rtab_manager passes when it writes these files.
const SAVE_FREE_THRESH = 0.1;
const SAVE_OCCUPIED_THRESH = 0.65;

interface SaveMapResponse {
  result: boolean;
}

interface LoadMapResponse {
  map: OccupancyGrid;
  result: number;
}

interface GetParametersResponse {
  values: { type: number; string_value: string }[];
}

interface TriggerResponse {
  success: boolean;
  message: string;
}

export function useRosMapEditor() {
  const { connection, connectionStatus } = useRobotConnection();
  const { dispatch } = useNotifications();
  const ros = connection.ros;
  const isConnected = connectionStatus === 'connected';
  const [status, setStatus] = useState<MapEditorRosStatus>('idle');
  const [error, setError] = useState<string | null>(null);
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

  const callService = useCallback(<T,>(serviceName: string, serviceType: string, request: unknown, timeoutMs: number): Promise<T> => {
    const service = getService(serviceName, serviceType);

    return new Promise<T>((resolve, reject) => {
      const timer = setTimeout(() => {
        reject(new Error(`${serviceName} timed out after ${timeoutMs / 1000}s`));
      }, timeoutMs);

      service.callService(request, (res: unknown) => {
        clearTimeout(timer);
        resolve(res as T);
      }, (err: unknown) => {
        clearTimeout(timer);
        reject(new Error(String(err)));
      });
    });
  }, [getService]);

  // Path of the map the robot is actually serving. rtab_manager's
  // /get_current_database is the source of truth: map_server's yaml_filename
  // is only set at boot and goes stale after a map switch (load_map does not
  // update it), so it is used here only to locate the maps/ root.
  const getCurrentMapPath = useCallback(async (): Promise<string> => {
    const dbResponse = await callService<TriggerResponse>(
      '/get_current_database',
      'std_srvs/srv/Trigger',
      {},
      GET_MAP_TIMEOUT_MS
    );
    const dbName = dbResponse.success ? dbResponse.message?.trim() : '';
    if (!dbName) {
      throw new Error('Could not confirm the current map on the robot (/get_current_database)');
    }
    const stem = dbName.split('/').pop()!.replace(/\.db$/, '');

    const response = await callService<GetParametersResponse>(
      '/map_server/get_parameters',
      'rcl_interfaces/srv/GetParameters',
      { names: ['yaml_filename'] },
      GET_MAP_TIMEOUT_MS
    );
    const serverYaml = response.values?.[0]?.string_value;
    if (!serverYaml) {
      throw new Error('Could not read the maps directory from map_server');
    }

    // Maps live flat at <robot>_pkg/maps/<stem>.yaml; refuse to guess otherwise.
    const parts = serverYaml.split('/');
    if (parts.length < 2 || parts[parts.length - 2] !== 'maps') {
      throw new Error(`Unexpected map path layout on the robot: ${serverYaml}`);
    }
    const mapsRoot = parts.slice(0, -1).join('/');
    const yamlPath = `${mapsRoot}/${stem}.yaml`;

    if (yamlPath !== serverYaml) {
      console.warn(`map_server yaml_filename is stale (${serverYaml}); current map is ${yamlPath}`);
    }
    return yamlPath;
  }, [callService]);

  const loadMapFromRobot = useCallback(async (): Promise<OccupancyGrid> => {
    setStatus('loading');
    setError(null);

    try {
      try {
        const response = await callService<{ map: OccupancyGrid }>(
          '/map_server/map',
          'nav_msgs/srv/GetMap',
          {},
          GET_MAP_TIMEOUT_MS
        );
        if (!response.map?.info?.width) {
          throw new Error('map_server returned an empty map');
        }
        setStatus('idle');
        return response.map;
      } catch (serviceError) {
        // Fall back to the latched /map topic if the GetMap service is unavailable.
        console.warn('GetMap service failed, falling back to /map topic:', serviceError);
        if (!ros || !isConnected) {
          throw serviceError;
        }

        const grid = await new Promise<OccupancyGrid>((resolve, reject) => {
          const topic = new ROSLIB.Topic<OccupancyGrid>({
            ros,
            name: '/map',
            messageType: 'nav_msgs/OccupancyGrid',
          });
          const timer = setTimeout(() => {
            topic.unsubscribe();
            reject(new Error('Timed out waiting for a map on /map'));
          }, GET_MAP_TIMEOUT_MS);

          topic.subscribe((message) => {
            clearTimeout(timer);
            topic.unsubscribe();
            resolve(message);
          });
        });
        setStatus('idle');
        return grid;
      }
    } catch (err) {
      const message = err instanceof Error ? err.message : 'Failed to load map from robot';
      setStatus('error');
      setError(message);
      addNotification({
        type: 'error',
        title: 'Load Map Failed',
        message,
      });
      throw err;
    }
  }, [callService, ros, isConnected, addNotification]);

  const callSaveMap = useCallback((mapTopic: string, mapUrl: string): Promise<SaveMapResponse> => {
    return callService<SaveMapResponse>(
      '/map_saver/save_map',
      'nav2_msgs/srv/SaveMap',
      {
        map_topic: mapTopic,
        map_url: mapUrl,
        image_format: 'pgm',
        map_mode: 'trinary',
        free_thresh: SAVE_FREE_THRESH,
        occupied_thresh: SAVE_OCCUPIED_THRESH,
      },
      SAVE_MAP_TIMEOUT_MS
    );
  }, [callService]);

  // Full round-trip: backup the robot's current map, publish the edited grid
  // on a temp topic, have map_saver write it over the current map files, then
  // load_map so nav2 serves the edited map immediately. Resolves with the
  // saved yaml path. expectedYamlPath is the path the grid was loaded from;
  // the save is refused if the robot has switched maps since.
  const saveMapToRobot = useCallback(async (grid: OccupancyGridMessage, expectedYamlPath?: string | null): Promise<string> => {
    setError(null);

    let publishInterval: ReturnType<typeof setInterval> | null = null;
    let topic: ROSLIB.Topic<OccupancyGridMessage> | null = null;

    try {
      if (!ros || !isConnected) {
        throw new Error('ROS is not connected');
      }

      const yamlPath = await getCurrentMapPath();
      if (expectedYamlPath && expectedYamlPath !== yamlPath) {
        throw new Error(`The robot's active map changed since you loaded it (now ${yamlPath}). Reload the map before saving.`);
      }
      const base = yamlPath.replace(/\.ya?ml$/, '');

      // Best-effort rolling backup of the current map before overwriting it.
      // A fixed name keeps exactly one backup on the robot, restorable via
      // restoreBackupOnRobot.
      setStatus('saving');
      try {
        const backup = await callSaveMap('/map', `${base}_backup`);
        if (!backup.result) {
          throw new Error('map_saver returned failure');
        }
      } catch (backupError) {
        console.warn('Map backup failed, continuing with save:', backupError);
        addNotification({
          type: 'warning',
          title: 'Backup Skipped',
          message: 'Could not back up the current map; saving anyway',
        });
      }

      // map_saver subscribes with transient_local durability; latch:true makes
      // rosbridge advertise the publisher as transient_local so it matches.
      setStatus('publishing');
      topic = new ROSLIB.Topic<OccupancyGridMessage>({
        ros,
        name: EDITED_MAP_TOPIC,
        messageType: 'nav_msgs/OccupancyGrid',
        latch: true,
      });
      topic.advertise();
      topic.publish(grid);
      await new Promise((resolve) => setTimeout(resolve, 1000));
      // Re-publish while the saver waits, in case the first message was
      // dropped before its subscription matched.
      publishInterval = setInterval(() => topic?.publish(grid), 1500);

      setStatus('saving');
      const saveResponse = await callSaveMap(EDITED_MAP_TOPIC, base);
      if (!saveResponse.result) {
        throw new Error('The robot failed to save the edited map (map_saver returned failure)');
      }

      setStatus('reloading');
      const loadResponse = await callService<LoadMapResponse>(
        '/map_server/load_map',
        'nav2_msgs/srv/LoadMap',
        { map_url: yamlPath },
        SAVE_MAP_TIMEOUT_MS
      );
      if (loadResponse.result !== 0) {
        throw new Error(`The map was saved but map_server failed to load it (code ${loadResponse.result})`);
      }

      setStatus('idle');
      addNotification({
        type: 'success',
        title: 'Map Saved to Robot',
        message: `Updated ${yamlPath} and reloaded it live`,
      });
      return yamlPath;
    } catch (err) {
      const message = err instanceof Error ? err.message : 'Failed to save map to robot';
      setStatus('error');
      setError(message);
      addNotification({
        type: 'error',
        title: 'Save Map Failed',
        message,
      });
      throw err;
    } finally {
      if (publishInterval) {
        clearInterval(publishInterval);
      }
      try {
        topic?.unadvertise();
      } catch {
        // The connection may already be gone; nothing to clean up.
      }
    }
  }, [ros, isConnected, getCurrentMapPath, callSaveMap, callService, addNotification]);

  // Swap the rolling backup back in: serve the backup, write it over the
  // main map files, then serve the main path again so everything is
  // consistent. Resolves with the restored yaml path.
  const restoreBackupOnRobot = useCallback(async (): Promise<string> => {
    setError(null);

    try {
      const yamlPath = await getCurrentMapPath();
      const base = yamlPath.replace(/\.ya?ml$/, '');

      setStatus('reloading');
      const loadBackup = await callService<LoadMapResponse>(
        '/map_server/load_map',
        'nav2_msgs/srv/LoadMap',
        { map_url: `${base}_backup.yaml` },
        SAVE_MAP_TIMEOUT_MS
      );
      if (loadBackup.result !== 0) {
        throw new Error(loadBackup.result === 3
          ? 'No backup found on the robot (a backup is created when you save)'
          : `map_server failed to load the backup (code ${loadBackup.result})`);
      }

      // /map now serves the backup; write it over the main map files.
      setStatus('saving');
      const save = await callSaveMap('/map', base);
      if (!save.result) {
        throw new Error('The robot failed to write the restored map (map_saver returned failure)');
      }

      setStatus('reloading');
      const loadMain = await callService<LoadMapResponse>(
        '/map_server/load_map',
        'nav2_msgs/srv/LoadMap',
        { map_url: yamlPath },
        SAVE_MAP_TIMEOUT_MS
      );
      if (loadMain.result !== 0) {
        throw new Error(`The backup was restored but map_server failed to reload ${yamlPath} (code ${loadMain.result})`);
      }

      setStatus('idle');
      addNotification({
        type: 'success',
        title: 'Backup Restored',
        message: `Restored the previous map to ${yamlPath}`,
      });
      return yamlPath;
    } catch (err) {
      const message = err instanceof Error ? err.message : 'Failed to restore the backup';
      setStatus('error');
      setError(message);
      addNotification({
        type: 'error',
        title: 'Restore Backup Failed',
        message,
      });
      throw err;
    }
  }, [getCurrentMapPath, callService, callSaveMap, addNotification]);

  return {
    isConnected,
    status,
    error,
    loadMapFromRobot,
    getCurrentMapPath,
    saveMapToRobot,
    restoreBackupOnRobot,
  };
}
