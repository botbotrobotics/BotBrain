/**
 * One-shot RGBD snapshot from the rtabmap compressed stream.
 *
 * Why RGBD and not the raw aligned-depth topics: the raw sensor_msgs/Image
 * topics are BEST_EFFORT QoS and do not flow through rosbridge (see
 * useRgbdFrame). /rgbd_image/compressed* is RELIABLE and bundles JPEG color,
 * PNG16 depth (mm), and per-frame intrinsics in ~250KB.
 *
 * IMPORTANT: ER pointing for depth grounding must run on THIS color frame —
 * it is pixel-registered with the depth image and matches the intrinsics.
 * The chat camera topic (/compressed_camera) may have a different crop/FOV.
 */

import type { TopicManager } from '@/utils/ros/TopicManager';
import { decodePng16Gray } from '@/utils/png16-decode';
import type { CameraIntrinsics } from '@/hooks/ros/useCameraInfo';
import { bytesToBase64 } from '../tools/vision/frame-encode';

interface RgbdImageMsg {
  header?: { stamp?: { sec: number; nanosec: number }; frame_id?: string };
  rgb_camera_info: {
    header?: { frame_id?: string };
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

export interface RgbdSnapshot {
  /** JPEG color bytes, base64 (no data: prefix) — send THIS to ER. */
  colorBase64: string;
  mimeType: 'image/jpeg';
  /** Color image dimensions (from intrinsics). */
  width: number;
  height: number;
  /** Aligned depth in millimeters; 0 = invalid. */
  depthMm: Uint16Array;
  depthWidth: number;
  depthHeight: number;
  intrinsics: CameraIntrinsics;
  /** Optical frame id of the camera (for TF resolution). */
  cameraFrameId: string;
  stampMs: number;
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

/**
 * Subscribe, resolve on the first decodable frame, unsubscribe. Returns null
 * on timeout (rtabmap not running) or abort — callers degrade to heuristics.
 */
export async function captureRgbdSnapshot(
  topicManager: TopicManager,
  topic: string,
  opts: { timeoutMs?: number; signal?: AbortSignal } = {}
): Promise<RgbdSnapshot | null> {
  const timeoutMs = opts.timeoutMs ?? 4000;

  return new Promise<RgbdSnapshot | null>((resolve) => {
    let settled = false;
    let unsubscribe: (() => void) | null = null;
    let timer: ReturnType<typeof setTimeout> | null = null;

    const finish = (snapshot: RgbdSnapshot | null) => {
      if (settled) return;
      settled = true;
      if (timer) clearTimeout(timer);
      opts.signal?.removeEventListener('abort', onAbort);
      // Defer: subscribe() can deliver a cached message synchronously.
      queueMicrotask(() => unsubscribe?.());
      resolve(snapshot);
    };
    const onAbort = () => finish(null);

    if (opts.signal?.aborted) {
      resolve(null);
      return;
    }
    opts.signal?.addEventListener('abort', onAbort, { once: true });

    let decoding = false;
    const handle = (msg: RgbdImageMsg) => {
      if (settled || decoding) return;
      if (!msg?.rgb_compressed?.data || !msg?.depth_compressed?.data) return;
      const info = msg.rgb_camera_info;
      const k = info?.k ?? info?.K;
      if (!k || k.length < 9 || !info.width || !info.height) return;

      decoding = true;
      const jpegBytes = toUint8(msg.rgb_compressed.data);
      const pngBytes = toUint8(msg.depth_compressed.data);
      decodePng16Gray(pngBytes)
        .then((depthRes) => {
          if (!depthRes) throw new Error('png16 decode failed');
          const frameId =
            msg.header?.frame_id || info.header?.frame_id || '';
          const stamp = msg.header?.stamp;
          finish({
            colorBase64: bytesToBase64(jpegBytes),
            mimeType: 'image/jpeg',
            width: info.width,
            height: info.height,
            depthMm: depthRes.depthMm,
            depthWidth: depthRes.width,
            depthHeight: depthRes.height,
            intrinsics: {
              width: info.width,
              height: info.height,
              fx: k[0],
              fy: k[4],
              cx: k[2],
              cy: k[5],
            },
            cameraFrameId: frameId,
            stampMs: stamp ? stamp.sec * 1000 + stamp.nanosec / 1e6 : Date.now(),
          });
        })
        .catch(() => {
          // Bad frame — let the next one retry.
          decoding = false;
        });
    };

    unsubscribe = topicManager.subscribe<RgbdImageMsg>(
      `rgbd_snapshot_${topic}`,
      handle,
      {
        customTopic: topic,
        // Full /msg/ form required — rosbridge is strict for third-party packages.
        customMessageType: 'rtabmap_msgs/msg/RGBDImage',
        // No CBOR serializer for rtabmap_msgs/RGBDImage; JSON works.
        compression: 'none',
        highFrequency: true,
        throttleRateMs: 200,
      }
    );

    timer = setTimeout(() => finish(null), timeoutMs);
  });
}
