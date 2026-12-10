'use client';

import { useEffect, useRef, useState } from 'react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { decodePng16Gray } from '@/utils/png16-decode';
import type { CameraIntrinsics } from './useCameraInfo';

const BOOTSTRAP_TIMEOUT_MS = 3000;
/** Server-side rosbridge throttle. 200ms = 5 fps — realtime-feel for
 *  walking/panning without saturating the JSON-parse + decode pipeline. */
const THROTTLE_MS = 200;
/** If a decode cycle takes longer than this, force-reset the lock so the
 *  next frame can proceed. Catches rare decode stalls that would otherwise
 *  freeze the stream indefinitely. */
const DECODE_SAFETY_MS = 1500;

/**
 * Single-shot subscription to the robot's rtabmap-compressed RGBD stream —
 * bundles JPEG color, PNG depth, and per-frame camera intrinsics. Unlike the
 * raw sensor_msgs/Image topics (which are BEST_EFFORT QoS and don't flow
 * through rosbridge), /rgbd_image/compressed* is RELIABLE and delivers
 * cleanly. ~250KB/frame at 6Hz.
 */

function topicFor(side: 'front' | 'back'): string {
  return side === 'front' ? '/rgbd_image/compressed0' : '/rgbd_image/compressed1';
}

interface RgbdImageMsg {
  header: { stamp: { sec: number; nanosec: number }; frame_id: string };
  rgb_camera_info: {
    width: number;
    height: number;
    k?: number[];
    K?: number[];
  };
  rgb_compressed: {
    format: string;
    data: Uint8Array | ArrayBuffer | number[] | string;
  };
  depth_compressed: {
    format: string;
    data: Uint8Array | ArrayBuffer | number[] | string;
  };
}

export interface RgbdFrame {
  /** Decoded color image, ready to upload as a WebGL texture. */
  color: ImageBitmap;
  /** Depth in millimeters, full 16-bit precision. */
  depthMm: Uint16Array;
  width: number;
  height: number;
  intrinsics: CameraIntrinsics;
  /** Monotonically increasing id so consumers can detect new frames. */
  frameId: number;
}

function toUint8(data: RgbdImageMsg['rgb_compressed']['data']): Uint8Array {
  if (data instanceof Uint8Array) return data;
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  if (Array.isArray(data)) return Uint8Array.from(data);
  if (typeof data === 'string') {
    const bin = atob(data);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  return new Uint8Array(0);
}

export default function useRgbdFrame(side: 'front' | 'back' | null): RgbdFrame | null {
  const { connection, topicManager } = useRobotConnection();
  const [frame, setFrame] = useState<RgbdFrame | null>(null);
  const [bounceTick, setBounceTick] = useState(0);
  const receivedRef = useRef(false);
  const bouncedForSideRef = useRef<string | null>(null);
  // Guard against out-of-order decodes when a newer frame arrives mid-decode.
  const latestFrameIdRef = useRef(0);
  // Drop incoming messages while a decode is in flight — but *remember* the
  // latest one so we can process it the instant decode finishes. This is the
  // critical real-time property: always render the freshest frame, never a
  // backlog.
  const decodingRef = useRef(false);
  const pendingLatestRef = useRef<RgbdImageMsg | null>(null);
  const decodeWatchdogRef = useRef<number | null>(null);

  // Reset bounce tracking whenever the target side changes.
  useEffect(() => {
    bouncedForSideRef.current = null;
    setBounceTick(0);
  }, [side]);

  useEffect(() => {
    setFrame(null);
    receivedRef.current = false;

    if (!connection.online || !topicManager || !side) return;

    const topic = topicFor(side);

    const startDecode = (msg: RgbdImageMsg) => {
      if (!msg?.rgb_compressed?.data || !msg?.depth_compressed?.data) {
        decodingRef.current = false;
        drainPending();
        return;
      }
      const info = msg.rgb_camera_info;
      const k = info?.k ?? info?.K;
      if (!k || k.length < 9 || !info.width || !info.height) {
        decodingRef.current = false;
        drainPending();
        return;
      }

      decodingRef.current = true;
      const frameId = ++latestFrameIdRef.current;

      // Safety timer: if decode never resolves, release the lock after
      // DECODE_SAFETY_MS so the pipeline doesn't freeze.
      if (decodeWatchdogRef.current !== null) {
        window.clearTimeout(decodeWatchdogRef.current);
      }
      decodeWatchdogRef.current = window.setTimeout(() => {
        decodingRef.current = false;
        decodeWatchdogRef.current = null;
        drainPending();
      }, DECODE_SAFETY_MS);

      const jpegBytes = toUint8(msg.rgb_compressed.data);
      const pngBytes = toUint8(msg.depth_compressed.data);
      const jpegBlob = new Blob([jpegBytes as BlobPart], { type: 'image/jpeg' });

      Promise.all([
        createImageBitmap(jpegBlob),
        decodePng16Gray(pngBytes),
      ])
        .then(([color, depthRes]) => {
          if (!depthRes) throw new Error('png16 decode failed');
          if (frameId !== latestFrameIdRef.current) {
            // A newer decode won — discard the bitmap we just decoded.
            color.close?.();
            return;
          }
          setFrame((prev) => {
            // Free the previous frame's bitmap — the old Three texture has
            // already uploaded to the GPU; the CPU-side bitmap is dead weight.
            prev?.color?.close?.();
            return {
              color,
              depthMm: depthRes.depthMm,
              width: depthRes.width,
              height: depthRes.height,
              intrinsics: {
                width: info.width,
                height: info.height,
                fx: k[0],
                fy: k[4],
                cx: k[2],
                cy: k[5],
              },
              frameId,
            };
          });
        })
        .catch(() => {
          // Decode errors are fine — next frame will retry.
        })
        .finally(() => {
          decodingRef.current = false;
          if (decodeWatchdogRef.current !== null) {
            window.clearTimeout(decodeWatchdogRef.current);
            decodeWatchdogRef.current = null;
          }
          // Kick off whatever arrived while we were decoding.
          drainPending();
        });
    };

    const drainPending = () => {
      if (decodingRef.current) return;
      const next = pendingLatestRef.current;
      if (!next) return;
      pendingLatestRef.current = null;
      startDecode(next);
    };

    const handle = (msg: RgbdImageMsg) => {
      receivedRef.current = true;
      if (decodingRef.current) {
        // Drop older pending frames — only the latest arrival is kept.
        pendingLatestRef.current = msg;
        return;
      }
      startDecode(msg);
    };

    const unsubscribe = topicManager.subscribe<RgbdImageMsg>(topic, handle, {
      customTopic: topic,
      // Full /msg/ form required — rosbridge is strict for third-party packages.
      customMessageType: 'rtabmap_msgs/msg/RGBDImage',
      // rosbridge has no CBOR serializer for rtabmap_msgs/RGBDImage; subscribing
      // with CBOR silently drops every frame. JSON works.
      compression: 'none',
      highFrequency: true,
      throttleRateMs: THROTTLE_MS,
    });

    // ONE-SHOT bootstrap bounce: if no frame arrives in BOOTSTRAP_TIMEOUT_MS,
    // recreate the subscription once. Never bounces again for this side.
    const bootstrap = window.setTimeout(() => {
      if (!receivedRef.current && bouncedForSideRef.current !== side) {
        bouncedForSideRef.current = side;
        setBounceTick((n) => n + 1);
      }
    }, BOOTSTRAP_TIMEOUT_MS);

    return () => {
      window.clearTimeout(bootstrap);
      if (decodeWatchdogRef.current !== null) {
        window.clearTimeout(decodeWatchdogRef.current);
        decodeWatchdogRef.current = null;
      }
      pendingLatestRef.current = null;
      decodingRef.current = false;
      unsubscribe();
    };
  }, [connection.online, topicManager, side, bounceTick]);

  // On unmount, close the last bitmap and clear.
  useEffect(() => {
    return () => {
      setFrame((prev) => {
        prev?.color?.close?.();
        return null;
      });
    };
  }, []);

  return frame;
}
