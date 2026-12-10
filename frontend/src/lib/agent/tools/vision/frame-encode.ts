/**
 * Convert a ROS sensor_msgs/CompressedImage payload to a base64 frame.
 *
 * rosbridge / roslib delivers `data` in one of several shapes depending on
 * bridge config: base64 string, `data:` URI, ArrayBuffer, Uint8Array, or
 * number[]. This normalizes all of them (extracted from useAgentChat so the
 * front and back camera getters share one implementation).
 */

import type { Image as RosImage } from '@/interfaces/ros/Image';

export interface EncodedFrame {
  base64: string;
  mimeType: string;
  width: number;
  height: number;
}

/** Build a binary string in 32k chunks then btoa — avoids stack blowups. */
export function bytesToBase64(bytes: Uint8Array): string {
  let bin = '';
  const CHUNK = 0x8000;
  for (let i = 0; i < bytes.length; i += CHUNK) {
    bin += String.fromCharCode.apply(
      null,
      bytes.subarray(i, i + CHUNK) as unknown as number[]
    );
  }
  return btoa(bin);
}

export function imageToFrame(img: RosImage | null): EncodedFrame | null {
  if (!img || !img.data) return null;
  const fmt = (img.format || '').toLowerCase();
  const mimeType = fmt.includes('png') ? 'image/png' : 'image/jpeg';

  let base64 = '';
  const raw: any = img.data;
  if (typeof raw === 'string') {
    const trimmed = raw.trim();
    if (!trimmed) return null;
    // Some bridges send a `data:image/jpeg;base64,...` URI; strip the prefix.
    base64 = trimmed.startsWith('data:') ? trimmed.split(',', 2)[1] || '' : trimmed;
  } else if (raw instanceof Uint8Array || raw instanceof ArrayBuffer) {
    const bytes = raw instanceof ArrayBuffer ? new Uint8Array(raw) : raw;
    if (bytes.byteLength === 0) return null;
    base64 = bytesToBase64(bytes);
  } else if (Array.isArray(raw)) {
    if (raw.length === 0) return null;
    base64 = bytesToBase64(new Uint8Array(raw));
  }

  if (!base64) return null;
  return {
    base64,
    mimeType,
    width: img.width || 0,
    height: img.height || 0,
  };
}
