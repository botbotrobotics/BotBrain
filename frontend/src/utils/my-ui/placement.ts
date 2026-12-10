import { Widget } from '@/contexts/DashboardContext';

interface Rect {
  x: number;
  y: number;
  width: number;
  height: number;
}

const SCAN_STEP = 20;
const MARGIN = 8;

function intersects(a: Rect, b: Rect): boolean {
  return (
    a.x < b.x + b.width + MARGIN &&
    a.x + a.width + MARGIN > b.x &&
    a.y < b.y + b.height + MARGIN &&
    a.y + a.height + MARGIN > b.y
  );
}

/**
 * Find the first free spot (row-major scan) where a widget of `size` fits
 * without overlapping existing widgets. Falls back to a cascading offset
 * when the container is full.
 */
export function findFreePosition(
  widgets: Widget[],
  size: { width: number; height: number },
  container: { width: number; height: number }
): { x: number; y: number } {
  const maxX = Math.max(0, container.width - size.width);
  const maxY = Math.max(0, container.height - size.height);

  for (let y = 0; y <= maxY; y += SCAN_STEP) {
    for (let x = 0; x <= maxX; x += SCAN_STEP) {
      const candidate: Rect = { x, y, ...size };
      if (!widgets.some((w) => intersects(candidate, { ...w.position, ...w.size }))) {
        return { x, y };
      }
    }
  }

  // Container is full: cascade so stacked widgets stay distinguishable
  const n = widgets.length;
  return {
    x: Math.min(40 + 24 * (n % 8), maxX),
    y: Math.min(40 + 24 * (n % 8), maxY),
  };
}
