export interface CanvasPin {
  id: string;
  canvasX: number;
  canvasY: number;
  zone_label: string | null;
  description: string;
  objectCount: number;
}

export interface PinCluster {
  pins: CanvasPin[];
  centerX: number;
  centerY: number;
  isCluster: boolean;
}

/**
 * Grid-based O(n) pin clustering.
 * Groups pins into cells of `cellSize` pixels; cells with >1 pin become clusters.
 */
export function clusterPins(pins: CanvasPin[], cellSize: number): PinCluster[] {
  if (cellSize <= 0) cellSize = 1;

  const cells = new Map<string, CanvasPin[]>();

  for (const pin of pins) {
    const cellKey = `${Math.floor(pin.canvasX / cellSize)},${Math.floor(pin.canvasY / cellSize)}`;
    const cell = cells.get(cellKey);
    if (cell) {
      cell.push(pin);
    } else {
      cells.set(cellKey, [pin]);
    }
  }

  const clusters: PinCluster[] = [];
  for (const cellPins of cells.values()) {
    const centerX = cellPins.reduce((s, p) => s + p.canvasX, 0) / cellPins.length;
    const centerY = cellPins.reduce((s, p) => s + p.canvasY, 0) / cellPins.length;
    clusters.push({
      pins: cellPins,
      centerX,
      centerY,
      isCluster: cellPins.length > 1,
    });
  }

  return clusters;
}

/** Zone-to-color mapping for pins */
export const ZONE_COLORS: Record<string, string> = {
  kitchen: '#f59e0b',    // amber
  office: '#3b82f6',     // blue
  hallway: '#22c55e',    // green
  corridor: '#22c55e',   // green
  lab: '#8b5cf6',        // violet
  outdoor: '#10b981',    // emerald
  bedroom: '#ec4899',    // pink
  bathroom: '#06b6d4',   // cyan
  'living room': '#f97316', // orange
  garage: '#6b7280',     // gray
  warehouse: '#78716c',  // stone
  lobby: '#a855f7',      // purple
  storage: '#737373',    // neutral
  'meeting room': '#0ea5e9', // sky
};

export const DEFAULT_PIN_COLOR = '#8b5cf6'; // purple

export function getZoneColor(zone: string | null): string {
  if (!zone) return DEFAULT_PIN_COLOR;
  return ZONE_COLORS[zone.toLowerCase()] ?? DEFAULT_PIN_COLOR;
}
