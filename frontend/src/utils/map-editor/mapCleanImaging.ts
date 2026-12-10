// Renders a TriGrid to an annotated PNG data URL for the AI map-clean model.
// The rendered copy is for the LLM only — the working grid is never touched.

import { FREE, OCCUPIED, TriGrid } from './mapCleanOps';

export interface RenderedMapImage {
  dataUrl: string;
  // sentImagePx = gridCellPx * scale; setRegion coords come back in sent-image
  // pixels and are divided by this before being applied to the grid.
  scale: number;
  width: number;
  height: number;
}

const MIN_LONG_EDGE = 768;
const MAX_LONG_EDGE = 1536;
const GRID_STEP_PX = 100;

// High-contrast RGB (not the round-trip grays) so the model sees the three
// classes unambiguously.
const COLOR_OCCUPIED: [number, number, number] = [0, 0, 0];
const COLOR_FREE: [number, number, number] = [255, 255, 255];
const COLOR_UNKNOWN: [number, number, number] = [140, 140, 140];

export function renderGridForLlm(grid: TriGrid): RenderedMapImage {
  const { width, height, cells } = grid;

  const base = document.createElement('canvas');
  base.width = width;
  base.height = height;
  const baseCtx = base.getContext('2d')!;
  const img = baseCtx.createImageData(width, height);
  const pixels = img.data;
  for (let i = 0; i < cells.length; i++) {
    const color =
      cells[i] === OCCUPIED ? COLOR_OCCUPIED : cells[i] === FREE ? COLOR_FREE : COLOR_UNKNOWN;
    const idx = i * 4;
    pixels[idx] = color[0];
    pixels[idx + 1] = color[1];
    pixels[idx + 2] = color[2];
    pixels[idx + 3] = 255;
  }
  baseCtx.putImageData(img, 0, 0);

  const longEdge = Math.max(width, height);
  let scale = 1;
  if (longEdge < MIN_LONG_EDGE) {
    scale = Math.min(4, Math.max(2, Math.floor(MIN_LONG_EDGE / longEdge)));
  } else if (longEdge > MAX_LONG_EDGE) {
    scale = MAX_LONG_EDGE / longEdge;
  }

  const outW = Math.round(width * scale);
  const outH = Math.round(height * scale);
  const out = document.createElement('canvas');
  out.width = outW;
  out.height = outH;
  const ctx = out.getContext('2d')!;
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(base, 0, 0, outW, outH);

  // Coordinate annotations (red so the prompt can tell the model to ignore
  // them as map content): gridlines + axis labels every GRID_STEP_PX.
  ctx.strokeStyle = 'rgba(255, 80, 80, 0.35)';
  ctx.fillStyle = 'rgb(220, 40, 40)';
  ctx.font = '10px monospace';
  ctx.lineWidth = 1;
  for (let x = 0; x <= outW; x += GRID_STEP_PX) {
    ctx.beginPath();
    ctx.moveTo(x + 0.5, 0);
    ctx.lineTo(x + 0.5, outH);
    ctx.stroke();
    if (x > 0) ctx.fillText(String(x), x + 2, 10);
  }
  for (let y = 0; y <= outH; y += GRID_STEP_PX) {
    ctx.beginPath();
    ctx.moveTo(0, y + 0.5);
    ctx.lineTo(outW, y + 0.5);
    ctx.stroke();
    if (y > 0) ctx.fillText(String(y), 2, y + 12);
  }

  return {
    dataUrl: out.toDataURL('image/png'),
    scale,
    width: outW,
    height: outH,
  };
}
