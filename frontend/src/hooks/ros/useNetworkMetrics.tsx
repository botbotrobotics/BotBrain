'use client';

import { useState, useEffect } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import * as ROSLIB from 'roslib';

interface NetworkMetrics {
  latency: number; // in milliseconds
  dataIn: number; // in bytes per second
  dataOut: number; // in bytes per second
  packetLoss: number; // in percentage (0-100)
}

// Module-level shared engine — all hook instances read from one store fed by a
// single 1s interval and a single /rosapi/get_time ping, instead of each
// instance running its own (the header alone mounts 8 of them). Follows the
// shared-store pattern of useNetworkModeStatus.

const TICK_MS = 1000;
const PING_TIMEOUT_MS = 5000;

let storeMetrics: NetworkMetrics = {
  latency: -1, // -1 shows the "Measuring..." state
  dataIn: 0,
  dataOut: 0,
  packetLoss: 0,
};
const listeners = new Set<() => void>();
let consumerCount = 0;

let engineRos: ROSLIB.Ros | null = null;
let intervalId: ReturnType<typeof setInterval> | null = null;
let pingService: ROSLIB.Service<object, object> | null = null;
let pingSeq = 0;
let pingInFlightSince: number | null = null;
let totalPings = 0;
let failedPings = 0;
let lastBytesIn = 0;
let lastBytesOut = 0;

// WebSocket byte counters (one patch per socket)
let sharedBytesIn = 0;
let sharedBytesOut = 0;
let patchedSocket: WebSocket | null = null;
let messageListener: ((event: MessageEvent) => void) | null = null;
let originalSend: WebSocket['send'] | null = null;

function notifyListeners() {
  listeners.forEach((listener) => listener());
}

function setStore(next: NetworkMetrics) {
  if (
    next.latency === storeMetrics.latency &&
    next.dataIn === storeMetrics.dataIn &&
    next.dataOut === storeMetrics.dataOut &&
    next.packetLoss === storeMetrics.packetLoss
  ) {
    return;
  }
  storeMetrics = next;
  notifyListeners();
}

function installPatch(ws: WebSocket): void {
  if (patchedSocket === ws) return; // already patched this socket

  // Clean up any previous patch on a different socket (e.g. reconnect)
  removePatch();

  patchedSocket = ws;

  // Outgoing: patch ws.send
  originalSend = ws.send.bind(ws);
  ws.send = function (data: string | ArrayBufferLike | Blob | ArrayBufferView) {
    if (typeof data === 'string') {
      sharedBytesOut += data.length;
    } else if (data instanceof ArrayBuffer) {
      sharedBytesOut += data.byteLength;
    } else if (data instanceof Blob) {
      sharedBytesOut += data.size;
    } else if (ArrayBuffer.isView(data)) {
      sharedBytesOut += data.byteLength;
    }
    return originalSend!.call(ws, data);
  };

  // Incoming: addEventListener avoids conflicting with transport's onmessage
  messageListener = (event: MessageEvent) => {
    if (event.data) {
      if (typeof event.data === 'string') {
        sharedBytesIn += event.data.length;
      } else if (event.data instanceof ArrayBuffer) {
        sharedBytesIn += event.data.byteLength;
      } else if (event.data instanceof Blob) {
        sharedBytesIn += event.data.size;
      }
    }
  };
  ws.addEventListener('message', messageListener);
}

function removePatch(): void {
  if (!patchedSocket) return;

  if (originalSend) {
    patchedSocket.send = originalSend as any;
    originalSend = null;
  }

  if (messageListener) {
    patchedSocket.removeEventListener('message', messageListener);
    messageListener = null;
  }

  patchedSocket = null;
}

function computePacketLoss(): number {
  return totalPings > 0 ? Math.round((failedPings / totalPings) * 100) : 0;
}

function measureLatency() {
  if (!pingService) return;

  const now = Date.now();
  if (pingInFlightSince !== null) {
    if (now - pingInFlightSince <= PING_TIMEOUT_MS) {
      return; // previous ping still pending — don't stack requests
    }
    // Previous ping got lost: count it as failed and issue a new one
    failedPings += 1;
    pingInFlightSince = null;
    setStore({ ...storeMetrics, latency: -1, packetLoss: computePacketLoss() });
  }

  const seq = ++pingSeq;
  const sentAt = now;
  pingInFlightSince = now;
  totalPings += 1;

  try {
    pingService.callService(
      {},
      () => {
        if (seq !== pingSeq) return; // superseded (timed out or engine restarted)
        pingInFlightSince = null;
        setStore({
          ...storeMetrics,
          latency: Date.now() - sentAt,
          packetLoss: computePacketLoss(),
        });
      },
      () => {
        if (seq !== pingSeq) return;
        pingInFlightSince = null;
        failedPings += 1;
        setStore({ ...storeMetrics, latency: -1, packetLoss: computePacketLoss() });
      }
    );
  } catch (error) {
    console.error('Error measuring latency:', error);
    pingInFlightSince = null;
    failedPings += 1;
  }
}

function tick() {
  measureLatency();

  const elapsedSec = TICK_MS / 1000;
  const dataIn = (sharedBytesIn - lastBytesIn) / elapsedSec;
  const dataOut = (sharedBytesOut - lastBytesOut) / elapsedSec;
  lastBytesIn = sharedBytesIn;
  lastBytesOut = sharedBytesOut;

  setStore({ ...storeMetrics, dataIn, dataOut });
}

function startEngine(ros: ROSLIB.Ros) {
  if (engineRos === ros && intervalId) return; // already running for this connection

  stopEngine(false);

  engineRos = ros;
  pingService = new ROSLIB.Service({
    ros,
    name: '/rosapi/get_time',
    serviceType: 'rosapi/GetTime',
  });

  // Access the WebSocket through roslib 2.x transport layer
  const ws = (ros as any).transport?.socket as WebSocket | undefined;
  if (ws && ws.readyState === WebSocket.OPEN) {
    installPatch(ws);
  }

  lastBytesIn = sharedBytesIn;
  lastBytesOut = sharedBytesOut;
  intervalId = setInterval(tick, TICK_MS);
  measureLatency();
}

// resetMetrics=true on disconnect (back to "Measuring..."); false when the
// last consumer briefly unmounts during navigation, so the remounted header
// paints the last real values instead of flashing the placeholder.
function stopEngine(resetMetrics: boolean) {
  if (intervalId) {
    clearInterval(intervalId);
    intervalId = null;
  }
  pingSeq += 1; // invalidate any in-flight ping callback
  pingInFlightSince = null;
  pingService = null;
  engineRos = null;
  removePatch();
  sharedBytesIn = 0;
  sharedBytesOut = 0;
  lastBytesIn = 0;
  lastBytesOut = 0;
  totalPings = 0;
  failedPings = 0;

  if (resetMetrics) {
    setStore({ latency: -1, dataIn: 0, dataOut: 0, packetLoss: 0 });
  }
}

// refreshInterval is accepted for backward compatibility but ignored — the
// shared engine ticks at a fixed 1s cadence for all consumers.
export default function useNetworkMetrics(
  _refreshInterval: number = 1000
): NetworkMetrics {
  const { connection } = useRobotConnection();
  const [, forceUpdate] = useState(0);

  useEffect(() => {
    const listener = () => forceUpdate((n) => n + 1);
    listeners.add(listener);
    consumerCount += 1;
    return () => {
      listeners.delete(listener);
      consumerCount -= 1;
      if (consumerCount <= 0) {
        consumerCount = 0;
        stopEngine(false);
      }
    };
  }, []);

  useEffect(() => {
    if (!connection.ros || !connection.online) {
      stopEngine(true);
      return;
    }
    startEngine(connection.ros);
  }, [connection.ros, connection.online]);

  return storeMetrics;
}
