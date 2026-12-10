'use client';

import { useCallback, useEffect, useState } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import * as ROSLIB from 'roslib';

export type NetworkMode = 'wifi' | '4g' | 'hotspot' | 'offline';

export interface NetworkModeStatus {
  mode: NetworkMode;
  ssid?: string;
  interface?: string;
  ip?: string;
  timestamp?: Date;
  rawMessage?: string;
}

export interface UseNetworkModeStatusResult extends NetworkModeStatus {
  isRefreshing: boolean;
  lastUpdated: Date | null;
  error: string | null;
  refresh: () => Promise<NetworkModeStatus | null>;
}

// Module-level shared store — all hook instances read from it, so any number
// of mounted consumers share a single /update_network_status call per
// connection instead of each firing their own.
let storeStatus: NetworkModeStatus = { mode: 'offline' };
let storeIsRefreshing = false;
let storeLastUpdated: Date | null = null;
let storeError: string | null = null;
let inFlight: Promise<NetworkModeStatus | null> | null = null;
let fetchedForRos: ROSLIB.Ros | null = null;
const listeners = new Set<() => void>();

function notifyListeners() {
  listeners.forEach((listener) => listener());
}

function resetStore() {
  const alreadyReset =
    storeStatus.mode === 'offline' &&
    !storeStatus.rawMessage &&
    !storeIsRefreshing &&
    !storeLastUpdated &&
    !storeError;
  fetchedForRos = null;
  if (alreadyReset) return;

  storeStatus = { mode: 'offline' };
  storeIsRefreshing = false;
  storeLastUpdated = null;
  storeError = null;
  notifyListeners();
}

// The Trigger response message is a JSON string, e.g.
// {"timestamp": "2026-05-07 10:43:41", "mode": "wifi", "interface": "wlan0",
//  "ssid": "MyNetwork", "ip": "192.168.1.50"}
function parseServiceMessage(message: string): NetworkModeStatus | null {
  let data: Record<string, unknown>;
  try {
    data = JSON.parse(message);
  } catch (e) {
    console.warn('Failed to parse network status message:', message);
    return null;
  }

  const rawMode = typeof data.mode === 'string' ? data.mode.toLowerCase() : '';
  let mode: NetworkMode = 'offline';
  if (rawMode === 'wifi' || rawMode === '4g' || rawMode === 'hotspot') {
    mode = rawMode;
  } else if (rawMode) {
    console.warn('Unknown network mode from robot:', rawMode);
  }

  const status: NetworkModeStatus = { mode, rawMessage: message };
  if (typeof data.ssid === 'string' && data.ssid) {
    status.ssid = data.ssid;
  }
  if (typeof data.interface === 'string' && data.interface) {
    status.interface = data.interface;
  }
  if (typeof data.ip === 'string' && data.ip) {
    status.ip = data.ip;
  }
  if (typeof data.timestamp === 'string' && data.timestamp) {
    const parsed = new Date(data.timestamp.replace(' ', 'T'));
    if (!isNaN(parsed.getTime())) {
      status.timestamp = parsed;
    }
  }
  return status;
}

// Never rejects: resolves with the new status, or null on any failure
// (timeout, transport error, success=false, bad payload). On failure the
// previous status is kept so consumers don't flash back to "offline".
function refreshNetworkStatus(ros: ROSLIB.Ros): Promise<NetworkModeStatus | null> {
  if (inFlight) return inFlight;

  storeIsRefreshing = true;
  notifyListeners();

  inFlight = new Promise<NetworkModeStatus | null>((resolve) => {
    const service = new ROSLIB.Service({
      ros,
      name: '/update_network_status',
      serviceType: 'std_srvs/srv/Trigger',
    });

    let settled = false;
    const finish = (status: NetworkModeStatus | null, error: string | null) => {
      if (settled) return;
      settled = true;
      inFlight = null;
      storeIsRefreshing = false;
      storeError = error;
      if (status) {
        storeStatus = status;
        storeLastUpdated = new Date();
      }
      notifyListeners();
      resolve(status);
    };

    const timeoutId = setTimeout(() => {
      console.log('Network status timeout - service not responding');
      finish(null, 'Network status service timeout');
    }, 10000); // 10 second timeout

    service.callService(
      {},
      (response: any) => {
        clearTimeout(timeoutId);
        if (!response?.success || typeof response.message !== 'string') {
          finish(null, response?.message || 'Failed to get network status');
          return;
        }
        const status = parseServiceMessage(response.message);
        if (status) {
          finish(status, null);
        } else {
          finish(null, 'Invalid network status payload');
        }
      },
      (error: string) => {
        clearTimeout(timeoutId);
        finish(null, `Failed to get network status: ${error}`);
      }
    );
  });

  return inFlight;
}

export default function useNetworkModeStatus(): UseNetworkModeStatusResult {
  const { connection } = useRobotConnection();
  const [, forceUpdate] = useState(0);

  useEffect(() => {
    const listener = () => forceUpdate((n) => n + 1);
    listeners.add(listener);
    return () => {
      listeners.delete(listener);
    };
  }, []);

  useEffect(() => {
    if (!connection.online || !connection.ros) {
      resetStore();
      return;
    }

    // Fetch once per connection instance; auto-reconnect creates a new
    // ROSLIB.Ros, which naturally triggers a fresh fetch.
    if (fetchedForRos !== connection.ros) {
      fetchedForRos = connection.ros;
      refreshNetworkStatus(connection.ros);
    }
  }, [connection.online, connection.ros]);

  const refresh = useCallback((): Promise<NetworkModeStatus | null> => {
    if (!connection.online || !connection.ros) {
      return Promise.resolve(null);
    }
    return refreshNetworkStatus(connection.ros);
  }, [connection.online, connection.ros]);

  return {
    ...storeStatus,
    isRefreshing: storeIsRefreshing,
    lastUpdated: storeLastUpdated,
    error: storeError,
    refresh,
  };
}
