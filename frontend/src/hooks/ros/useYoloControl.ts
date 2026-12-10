'use client';

import { useCallback, useEffect, useState } from 'react';
import * as ROSLIB from 'roslib';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import {
  SetYoloFilterRequest,
  SetYoloFilterResponse,
  YoloFilterCommand,
  YoloRuntimeState,
  YOLO_BOOT_DEFAULTS,
} from '@/types/YoloControl';

export interface YoloPendingState {
  inference: boolean;
  tracking: boolean;
  upload: boolean;
  snapshot: boolean;
  apply: boolean;
}

const IDLE_PENDING: YoloPendingState = {
  inference: false,
  tracking: false,
  upload: false,
  snapshot: false,
  apply: false,
};

// Module-level shared store — the YOLO node has no state-query service, so the
// front seeds the node's boot defaults and moves only on confirmed service
// responses. Sharing it across hook instances keeps the settings panel, the
// stream badge, etc. consistent and survives tab switches/navigation.
//
// Known limitation: if the YOLO node restarts while the dashboard stays
// connected, the robot silently returns to its boot defaults and this mirror
// diverges until the next confirmed command.
let storeState: YoloRuntimeState = { ...YOLO_BOOT_DEFAULTS };
let storePending: YoloPendingState = { ...IDLE_PENDING };
let storeLastError: string | null = null;
// 'robot:<id>' for saved robots (state kept across reconnects to the same
// robot); manual-IP connections have no stable identity, so each new ros
// instance is treated as a potentially different robot.
let storeIdentity: string | null = null;
let storeManualRos: ROSLIB.Ros | null = null;
const listeners = new Set<() => void>();

function notifyListeners() {
  listeners.forEach((listener) => listener());
}

function patchState(patch: Partial<YoloRuntimeState>) {
  storeState = { ...storeState, ...patch };
  notifyListeners();
}

function setPending(key: keyof YoloPendingState, value: boolean) {
  storePending = { ...storePending, [key]: value };
  notifyListeners();
}

function resetStore() {
  storeState = { ...YOLO_BOOT_DEFAULTS };
  storePending = { ...IDLE_PENDING };
  storeLastError = null;
  notifyListeners();
}

function syncStoreIdentity(robotId: string | null, ros: ROSLIB.Ros) {
  if (robotId) {
    const identity = `robot:${robotId}`;
    if (storeIdentity === identity) return;
    storeIdentity = identity;
    storeManualRos = null;
    resetStore();
  } else {
    if (storeIdentity === 'manual' && storeManualRos === ros) return;
    storeIdentity = 'manual';
    storeManualRos = ros;
    resetStore();
  }
}

function callSetYoloFilter(
  ros: ROSLIB.Ros,
  request: SetYoloFilterRequest
): Promise<SetYoloFilterResponse> {
  return new Promise((resolve, reject) => {
    const service = new ROSLIB.Service({
      ros,
      name: '/yolo/set_filter',
      serviceType: 'bot_custom_interfaces/srv/SetYoloFilter',
    });

    let settled = false;
    const finish = (error: string | null, response?: SetYoloFilterResponse) => {
      if (settled) return;
      settled = true;
      clearTimeout(timeoutId);
      if (error) {
        reject(new Error(error));
      } else {
        resolve(response as SetYoloFilterResponse);
      }
    };

    const timeoutId = setTimeout(() => finish('Service timeout'), 10000);

    service.callService(
      request as any,
      (rawResponse: any) => {
        const response = rawResponse as SetYoloFilterResponse;
        if (response?.success) {
          finish(null, response);
        } else {
          finish(response?.message || 'YOLO node rejected the command');
        }
      },
      (error: any) => {
        finish(typeof error === 'string' ? error : 'Service call failed');
      }
    );
  });
}

/** The service reads only the fields relevant to the command, but always
 *  expects the full request. */
function buildRequest(fields: {
  command: YoloFilterCommand;
  conf?: number;
  classes?: string[];
  value?: boolean;
}): SetYoloFilterRequest {
  return {
    command: fields.command,
    conf: fields.conf ?? 0.0,
    classes: fields.classes ?? [],
    value: fields.value ?? false,
  };
}

async function runCommand(
  ros: ROSLIB.Ros,
  pendingKey: keyof YoloPendingState,
  request: SetYoloFilterRequest,
  onConfirmed: (response: SetYoloFilterResponse) => void
): Promise<SetYoloFilterResponse> {
  if (storePending[pendingKey]) {
    throw new Error('Command already in flight');
  }
  const identityAtStart = storeIdentity;
  storeLastError = null;
  setPending(pendingKey, true);
  try {
    const response = await callSetYoloFilter(ros, request);
    // Ignore confirmations that arrive after the store was reset for another robot
    if (storeIdentity === identityAtStart) {
      onConfirmed(response);
    }
    return response;
  } catch (err) {
    if (storeIdentity === identityAtStart) {
      storeLastError = err instanceof Error ? err.message : 'Service call failed';
    }
    throw err;
  } finally {
    setPending(pendingKey, false);
  }
}

function sameClassSet(a: string[], b: string[]): boolean {
  if (a.length !== b.length) return false;
  const setB = new Set(b);
  return a.every((name) => setB.has(name));
}

export interface UseYoloControlResult {
  state: YoloRuntimeState;
  pending: YoloPendingState;
  lastError: string | null;
  isConnected: boolean;
  setInference: (on: boolean) => Promise<SetYoloFilterResponse>;
  setTracking: (on: boolean) => Promise<SetYoloFilterResponse>;
  setContinuousUpload: (on: boolean) => Promise<SetYoloFilterResponse>;
  takeSnapshot: () => Promise<SetYoloFilterResponse>;
  applyFilterSettings: (settings: {
    minConfidence?: number;
    classFilter?: string[];
  }) => Promise<void>;
  clearError: () => void;
}

export function useYoloControl(): UseYoloControlResult {
  const { connection } = useRobotConnection();
  const [, forceUpdate] = useState(0);

  useEffect(() => {
    const listener = () => forceUpdate((n) => n + 1);
    listeners.add(listener);
    return () => {
      listeners.delete(listener);
    };
  }, []);

  const robotId = connection.connectedRobot?.id ?? null;

  useEffect(() => {
    // Keep the last confirmed state through disconnects — the node keeps its
    // state while the bridge is down; only a different robot resets the store.
    if (!connection.online || !connection.ros) return;
    syncStoreIdentity(robotId, connection.ros);
  }, [connection.online, connection.ros, robotId]);

  const getRosOrThrow = useCallback((): ROSLIB.Ros => {
    if (!connection.ros || !connection.online) {
      throw new Error('Robot not connected');
    }
    return connection.ros;
  }, [connection.ros, connection.online]);

  const setInference = useCallback(
    async (on: boolean) =>
      runCommand(
        getRosOrThrow(),
        'inference',
        buildRequest({ command: YoloFilterCommand.SET_INFERENCE, value: on }),
        () => patchState({ inferenceOn: on })
      ),
    [getRosOrThrow]
  );

  const setTracking = useCallback(
    async (on: boolean) => {
      const ros = getRosOrThrow();
      const response = await runCommand(
        ros,
        'tracking',
        buildRequest({ command: YoloFilterCommand.SET_TRACKING, value: on }),
        () => patchState({ trackingOn: on })
      );
      // Robot behavior for "tracking turned off while continuous upload is on"
      // is undocumented — explicitly disable the uploader so both sides agree.
      // TODO(robot-team): drop this once the node defines that combination.
      if (!on && storeState.uploadOn) {
        try {
          await runCommand(
            ros,
            'upload',
            buildRequest({ command: YoloFilterCommand.SET_UPLOAD, value: false }),
            () => patchState({ uploadOn: false })
          );
        } catch (err) {
          console.warn('Failed to disable upload after tracking off:', err);
          patchState({ uploadOn: false });
          storeLastError = 'Tracking disabled, but the uploader may still be enabled on the robot';
          notifyListeners();
        }
      }
      return response;
    },
    [getRosOrThrow]
  );

  const setContinuousUpload = useCallback(
    async (on: boolean) =>
      runCommand(
        getRosOrThrow(),
        'upload',
        buildRequest({ command: YoloFilterCommand.SET_UPLOAD, value: on }),
        () => patchState({ uploadOn: on })
      ),
    [getRosOrThrow]
  );

  const takeSnapshot = useCallback(
    async () =>
      runCommand(
        getRosOrThrow(),
        'snapshot',
        buildRequest({ command: YoloFilterCommand.SET_UPLOAD, value: true }),
        () => {
          // With tracking off the robot takes one snapshot and auto-disables
          // the uploader, so the local state stays off.
        }
      ),
    [getRosOrThrow]
  );

  const applyFilterSettings = useCallback(
    async (settings: { minConfidence?: number; classFilter?: string[] }) => {
      const ros = getRosOrThrow();
      if (storePending.apply) {
        throw new Error('Command already in flight');
      }

      const conf =
        settings.minConfidence !== undefined
          ? Math.round(settings.minConfidence * 100) / 100
          : undefined;
      const confChanged =
        conf !== undefined && Math.abs(conf - storeState.minConfidence) > 0.001;
      const classesChanged =
        settings.classFilter !== undefined &&
        !sameClassSet(settings.classFilter, storeState.classFilter);
      if (!confChanged && !classesChanged) return;

      const identityAtStart = storeIdentity;
      storeLastError = null;
      setPending('apply', true);
      try {
        if (confChanged) {
          try {
            await callSetYoloFilter(
              ros,
              buildRequest({ command: YoloFilterCommand.SET_CONFIDENCE, conf })
            );
          } catch (err) {
            const msg = err instanceof Error ? err.message : 'Service call failed';
            throw new Error(`Failed to set confidence: ${msg}`);
          }
          if (storeIdentity === identityAtStart) {
            patchState({ minConfidence: conf as number });
          }
        }
        if (classesChanged) {
          try {
            await callSetYoloFilter(
              ros,
              buildRequest({
                command: YoloFilterCommand.SET_CLASS_FILTER,
                classes: settings.classFilter,
              })
            );
          } catch (err) {
            const msg = err instanceof Error ? err.message : 'Service call failed';
            throw new Error(`Failed to set class filter: ${msg}`);
          }
          if (storeIdentity === identityAtStart) {
            patchState({ classFilter: [...(settings.classFilter as string[])] });
          }
        }
      } catch (err) {
        if (storeIdentity === identityAtStart) {
          storeLastError = err instanceof Error ? err.message : 'Service call failed';
        }
        throw err;
      } finally {
        setPending('apply', false);
      }
    },
    [getRosOrThrow]
  );

  const clearError = useCallback(() => {
    if (storeLastError === null) return;
    storeLastError = null;
    notifyListeners();
  }, []);

  return {
    state: storeState,
    pending: storePending,
    lastError: storeLastError,
    isConnected: connection.online,
    setInference,
    setTracking,
    setContinuousUpload,
    takeSnapshot,
    applyFilterSettings,
    clearError,
  };
}
