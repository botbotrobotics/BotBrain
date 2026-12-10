'use client';

import { useEffect, useRef } from 'react';
import useRgbdFrame from '@/hooks/ros/useRgbdFrame';
import { useRenderVisibility } from '@/hooks/useRenderVisibility';
import { Video } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';

interface DepthCameraViewProps {
  side: 'front' | 'back';
  offlineMsg?: string;
}

// Turbo colormap (perceptually uniform)
const TURBO_KEYS: [number, number, number][] = [
  [48, 18, 59], [70, 41, 141], [75, 66, 189], [71, 91, 215],
  [61, 118, 232], [47, 146, 239], [36, 174, 238], [31, 199, 232],
  [34, 220, 218], [53, 235, 198], [81, 243, 174], [117, 247, 146],
  [155, 245, 119], [193, 237, 95], [223, 220, 70], [244, 198, 55],
  [252, 169, 46], [251, 135, 40], [243, 103, 39], [226, 74, 42],
  [205, 51, 44], [180, 33, 42], [150, 21, 35], [115, 13, 24],
];

const DEPTH_LUT = (() => {
  const lut = new Uint8ClampedArray(256 * 4);
  for (let i = 0; i < 256; i++) {
    const t = (i / 255) * (TURBO_KEYS.length - 1);
    const i0 = Math.floor(t);
    const i1 = Math.min(i0 + 1, TURBO_KEYS.length - 1);
    const f = t - i0;
    const c0 = TURBO_KEYS[i0];
    const c1 = TURBO_KEYS[i1];
    lut[i * 4] = c0[0] + (c1[0] - c0[0]) * f;
    lut[i * 4 + 1] = c0[1] + (c1[1] - c0[1]) * f;
    lut[i * 4 + 2] = c0[2] + (c1[2] - c0[2]) * f;
    lut[i * 4 + 3] = 255;
  }
  return lut;
})();

const NEAR_MM = 200;
const FAR_MM = 6000;

export default function DepthCameraView({ side, offlineMsg }: DepthCameraViewProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const wrapperRef = useRef<HTMLDivElement>(null);
  const { connection } = useRobotConnection();
  const { setElement, isVisibleRef } = useRenderVisibility();
  const frame = useRgbdFrame(connection.online ? side : null);

  useEffect(() => {
    setElement(wrapperRef.current);
  }, [setElement]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !frame || !isVisibleRef.current) return;

    if (canvas.width !== frame.width) canvas.width = frame.width;
    if (canvas.height !== frame.height) canvas.height = frame.height;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const imgData = ctx.createImageData(frame.width, frame.height);
    const out = imgData.data;
    const depth = frame.depthMm;
    const span = FAR_MM - NEAR_MM;

    for (let i = 0; i < depth.length; i++) {
      const mm = depth[i];
      if (mm === 0 || mm < NEAR_MM || mm > FAR_MM) {
        out[i * 4 + 3] = 0;
        continue;
      }
      let t = (mm - NEAR_MM) / span;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
      const idx = ((t * 255) | 0) * 4;
      out[i * 4] = DEPTH_LUT[idx];
      out[i * 4 + 1] = DEPTH_LUT[idx + 1];
      out[i * 4 + 2] = DEPTH_LUT[idx + 2];
      out[i * 4 + 3] = 255;
    }
    ctx.putImageData(imgData, 0, 0);
  }, [frame, isVisibleRef]);

  const showPlaceholder = !connection.online || !frame;

  return (
    <div ref={wrapperRef} className="relative w-full h-full bg-black rounded-md overflow-hidden flex items-center justify-center">
      <canvas ref={canvasRef} className="w-full h-full object-contain" />
      {showPlaceholder && (
        <div className="absolute inset-0 flex items-center justify-center text-gray-400">
          <div className="flex flex-col items-center">
            <Video className="w-12 h-12 mb-2" />
            <p className="text-sm">
              {offlineMsg || (connection.online ? 'Waiting for depth…' : 'Robot offline')}
            </p>
          </div>
        </div>
      )}
    </div>
  );
}
