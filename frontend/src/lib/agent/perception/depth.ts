/**
 * Depth lookup + pinhole deprojection for grounding ER image points in 3D.
 */

import type { CameraIntrinsics } from '@/hooks/ros/useCameraInfo';

export interface DepthImage {
  depthMm: Uint16Array;
  depthWidth: number;
  depthHeight: number;
}

const MIN_VALID_MM = 150; // RealSense min range ~0.15m
const MAX_VALID_MM = 20_000;
const MIN_SAMPLES = 5;

/**
 * Median of valid depths in a (2r+1)² window around (u,v). Returns meters or
 * null when there are too few valid samples (depth hole, glass, out of range).
 */
export function depthAtPixel(
  img: DepthImage,
  u: number,
  v: number,
  radiusPx = 3
): number | null {
  const ui = Math.round(u);
  const vi = Math.round(v);
  const samples: number[] = [];
  for (let dy = -radiusPx; dy <= radiusPx; dy++) {
    const y = vi + dy;
    if (y < 0 || y >= img.depthHeight) continue;
    for (let dx = -radiusPx; dx <= radiusPx; dx++) {
      const x = ui + dx;
      if (x < 0 || x >= img.depthWidth) continue;
      const d = img.depthMm[y * img.depthWidth + x];
      if (d >= MIN_VALID_MM && d <= MAX_VALID_MM) samples.push(d);
    }
  }
  if (samples.length < MIN_SAMPLES) return null;
  samples.sort((a, b) => a - b);
  return samples[Math.floor(samples.length / 2)] / 1000;
}

/**
 * depthAtPixel with a growing search radius — objects like chair legs or
 * railings often have depth holes exactly at the pointed pixel.
 */
export function depthAtPixelSpiral(
  img: DepthImage,
  u: number,
  v: number,
  maxRadiusPx = 8
): number | null {
  for (let r = 3; r <= maxRadiusPx; r += 2) {
    const d = depthAtPixel(img, u, v, r);
    if (d !== null) return d;
  }
  return null;
}

/**
 * Pinhole deprojection into the camera OPTICAL frame (x right, y down,
 * z forward): X=(u-cx)Z/fx, Y=(v-cy)Z/fy, Z=z.
 */
export function deprojectPixel(
  intr: CameraIntrinsics,
  u: number,
  v: number,
  zM: number
): { x: number; y: number; z: number } {
  return {
    x: ((u - intr.cx) * zM) / intr.fx,
    y: ((v - intr.cy) * zM) / intr.fy,
    z: zM,
  };
}
