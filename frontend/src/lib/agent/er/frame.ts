/**
 * Camera-frame helpers for the native ER loop.
 *
 * The loop attaches a fresh frame to every function-response turn, so frame
 * size directly multiplies token spend across a 60-iteration mission. Google's
 * own robotics samples resize to 800 px — at that size a frame costs roughly
 * 258–516 input tokens instead of thousands.
 */

import type { ErFrame } from './types';

/** Convert raw bytes to base64 in 32k chunks (avoids call-stack blowups). */
function bytesToBase64(bytes: Uint8Array): string {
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

async function blobToBase64(blob: Blob): Promise<string> {
  const buf = await blob.arrayBuffer();
  return bytesToBase64(new Uint8Array(buf));
}

async function decodeToBitmap(frame: {
  base64: string;
  mimeType: string;
}): Promise<ImageBitmap> {
  const res = await fetch(`data:${frame.mimeType};base64,${frame.base64}`);
  const blob = await res.blob();
  return createImageBitmap(blob);
}

/**
 * Downscale a frame so its longest edge is at most `maxDim`, re-encoding as
 * JPEG. Returns the original frame untouched on any failure (old browsers,
 * decode errors) — a big frame is better than no frame.
 */
export async function downscaleFrame(
  frame: { base64: string; mimeType: string; width?: number; height?: number },
  maxDim = 800,
  quality = 0.7
): Promise<ErFrame> {
  try {
    const bitmap = await decodeToBitmap(frame);
    const scale = Math.min(1, maxDim / Math.max(bitmap.width, bitmap.height));
    const w = Math.max(1, Math.round(bitmap.width * scale));
    const h = Math.max(1, Math.round(bitmap.height * scale));

    if (scale >= 1 && frame.mimeType === 'image/jpeg') {
      bitmap.close();
      return {
        base64: frame.base64,
        mimeType: frame.mimeType,
        width: bitmap.width || frame.width || 0,
        height: bitmap.height || frame.height || 0,
      };
    }

    const canvas = new OffscreenCanvas(w, h);
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('no 2d context');
    ctx.drawImage(bitmap, 0, 0, w, h);
    bitmap.close();
    const blob = await canvas.convertToBlob({ type: 'image/jpeg', quality });
    return {
      base64: await blobToBase64(blob),
      mimeType: 'image/jpeg',
      width: w,
      height: h,
    };
  } catch {
    return {
      base64: frame.base64,
      mimeType: frame.mimeType,
      width: frame.width || 0,
      height: frame.height || 0,
    };
  }
}

/** Small data-URL thumbnail for the mission progress card. */
export async function frameToThumbDataUrl(
  frame: { base64: string; mimeType: string },
  maxDim = 320
): Promise<string | null> {
  try {
    const small = await downscaleFrame(frame, maxDim, 0.6);
    return `data:${small.mimeType};base64,${small.base64}`;
  } catch {
    return null;
  }
}
