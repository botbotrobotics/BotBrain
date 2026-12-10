// Deterministic cleanup operations for the AI map-clean feature.
//
// The canvas is converted to a tri-state grid (free / occupied / unknown) so
// ops never do gray-value arithmetic; the write-back emits only the three
// canonical bytes used by hand edits (see occupancyGridConversion.ts), which
// keeps the load → clean → save round-trip byte-identical with manual editing.

export const FREE = 0;
export const OCCUPIED = 1;
export const UNKNOWN = 2;
export type Cell = typeof FREE | typeof OCCUPIED | typeof UNKNOWN;

export interface TriGrid {
  width: number;
  height: number;
  // Row-major, canvas orientation (row 0 = top). No Y-flip anywhere here.
  cells: Uint8Array;
}

export interface CleanThresholds {
  occupied_thresh: number;
  free_thresh: number;
}

export interface AiCleanOp {
  op: string;
  params: Record<string, unknown>;
}

export interface ApplyResult {
  applied: string[];
  skipped: { op: string; reason: string }[];
  cellsChanged: number;
}

// Same classification math as canvasToOccupancyGrid (red channel only).
export function imageDataToTriGrid(img: ImageData, t: CleanThresholds): TriGrid {
  const { width, height } = img;
  const cells = new Uint8Array(width * height);
  const pixels = img.data;
  for (let i = 0; i < cells.length; i++) {
    const occ = (255 - pixels[i * 4]) / 255;
    cells[i] = occ > t.occupied_thresh ? OCCUPIED : occ < t.free_thresh ? FREE : UNKNOWN;
  }
  return { width, height, cells };
}

// Unknown gray uses the identical formula as occupancyGridToImageData /
// getRegionColor so untouched unknown cells still round-trip to -1 on save.
export function triGridToImageData(grid: TriGrid, t: CleanThresholds): ImageData {
  const unknownGray = Math.round(((t.occupied_thresh + t.free_thresh) / 2) * 255);
  const img = new ImageData(grid.width, grid.height);
  const pixels = img.data;
  for (let i = 0; i < grid.cells.length; i++) {
    const v = grid.cells[i];
    const gray = v === OCCUPIED ? 0 : v === FREE ? 255 : unknownGray;
    const idx = i * 4;
    pixels[idx] = gray;
    pixels[idx + 1] = gray;
    pixels[idx + 2] = gray;
    pixels[idx + 3] = 255;
  }
  return img;
}

interface BorderTally {
  free: number;
  occupied: number;
  unknown: number;
  edge: number;
}

// Iterative 4-connected component scan over cells of `target` type. The
// callback returns a replacement Cell (whole component is rewritten) or null
// to leave it untouched. Returns total cells changed.
function scanComponents(
  grid: TriGrid,
  target: Cell,
  visit: (size: number, border: BorderTally) => Cell | null
): number {
  const { width, height, cells } = grid;
  const n = width * height;
  const visited = new Uint8Array(n);
  const stack = new Int32Array(n);
  const component = new Int32Array(n);
  let changed = 0;

  for (let start = 0; start < n; start++) {
    if (cells[start] !== target || visited[start]) continue;

    let stackTop = 0;
    let compSize = 0;
    const border: BorderTally = { free: 0, occupied: 0, unknown: 0, edge: 0 };
    stack[stackTop++] = start;
    visited[start] = 1;

    while (stackTop > 0) {
      const idx = stack[--stackTop];
      component[compSize++] = idx;
      const x = idx % width;
      const y = (idx / width) | 0;

      for (let d = 0; d < 4; d++) {
        const nx = d === 0 ? x - 1 : d === 1 ? x + 1 : x;
        const ny = d === 2 ? y - 1 : d === 3 ? y + 1 : y;
        if (nx < 0 || nx >= width || ny < 0 || ny >= height) {
          border.edge++;
          continue;
        }
        const nIdx = ny * width + nx;
        const nVal = cells[nIdx];
        if (nVal === target) {
          if (!visited[nIdx]) {
            visited[nIdx] = 1;
            stack[stackTop++] = nIdx;
          }
        } else if (nVal === FREE) {
          border.free++;
        } else if (nVal === OCCUPIED) {
          border.occupied++;
        } else {
          border.unknown++;
        }
      }
    }

    const replacement = visit(compSize, border);
    if (replacement !== null && replacement !== target) {
      for (let i = 0; i < compSize; i++) cells[component[i]] = replacement;
      changed += compSize;
    }
  }

  return changed;
}

// Horizontal-then-vertical binary dilation with a square structuring element
// of Chebyshev radius r (separable, O(n·r); r is clamped to 1-2 anyway).
function dilateBinary(src: Uint8Array, width: number, height: number, r: number): Uint8Array {
  const horiz = new Uint8Array(src.length);
  for (let y = 0; y < height; y++) {
    const rowStart = y * width;
    for (let x = 0; x < width; x++) {
      let hit = 0;
      for (let dx = -r; dx <= r && !hit; dx++) {
        const nx = x + dx;
        if (nx >= 0 && nx < width && src[rowStart + nx]) hit = 1;
      }
      horiz[rowStart + x] = hit;
    }
  }
  const out = new Uint8Array(src.length);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      let hit = 0;
      for (let dy = -r; dy <= r && !hit; dy++) {
        const ny = y + dy;
        if (ny >= 0 && ny < height && horiz[ny * width + x]) hit = 1;
      }
      out[y * width + x] = hit;
    }
  }
  return out;
}

function erodeBinary(src: Uint8Array, width: number, height: number, r: number): Uint8Array {
  const inverted = new Uint8Array(src.length);
  for (let i = 0; i < src.length; i++) inverted[i] = src[i] ? 0 : 1;
  const dilated = dilateBinary(inverted, width, height, r);
  for (let i = 0; i < dilated.length; i++) dilated[i] = dilated[i] ? 0 : 1;
  return dilated;
}

// --- Operations -------------------------------------------------------------

function despeckle(grid: TriGrid, target: Cell, minRegionSize: number): number {
  return scanComponents(grid, target, (size, border) => {
    if (size >= minRegionSize) return null;
    // Replace with the majority non-target border value; fallback free.
    const candidates: [Cell, number][] =
      target === OCCUPIED
        ? [
            [FREE, border.free],
            [UNKNOWN, border.unknown],
          ]
        : target === UNKNOWN
          ? [
              [FREE, border.free],
              [OCCUPIED, border.occupied],
            ]
          : [
              [UNKNOWN, border.unknown],
              [OCCUPIED, border.occupied],
            ];
    candidates.sort((a, b) => b[1] - a[1]);
    return candidates[0][1] > 0 ? candidates[0][0] : FREE;
  });
}

function removeUnknownNoise(grid: TriGrid, minRegionSize: number): number {
  return scanComponents(grid, UNKNOWN, (size, border) => {
    if (size >= minRegionSize) return null;
    const total = border.free + border.occupied + border.edge;
    if (total === 0) return null;
    return border.free / total >= 0.9 ? FREE : null;
  });
}

function solidifyWalls(grid: TriGrid, radius: number): number {
  const { width, height, cells } = grid;
  const mask = new Uint8Array(cells.length);
  for (let i = 0; i < cells.length; i++) mask[i] = cells[i] === OCCUPIED ? 1 : 0;
  const closed = erodeBinary(dilateBinary(mask, width, height, radius), width, height, radius);
  let changed = 0;
  for (let i = 0; i < cells.length; i++) {
    if (closed[i] && !mask[i]) {
      cells[i] = OCCUPIED;
      changed++;
    }
  }
  return changed;
}

function closeWallGaps(grid: TriGrid, maxGap: number): number {
  const { width, height, cells } = grid;
  const snapshot = cells.slice();
  const dirs = [
    [1, 0],
    [0, 1],
    [1, 1],
    [1, -1],
  ];
  let changed = 0;

  const distToOccupied = (x: number, y: number, dx: number, dy: number): number => {
    for (let step = 1; step <= maxGap; step++) {
      const nx = x + dx * step;
      const ny = y + dy * step;
      if (nx < 0 || nx >= width || ny < 0 || ny >= height) return -1;
      if (snapshot[ny * width + nx] === OCCUPIED) return step;
    }
    return -1;
  };

  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const idx = y * width + x;
      if (snapshot[idx] === OCCUPIED) continue;
      for (const [dx, dy] of dirs) {
        const a = distToOccupied(x, y, dx, dy);
        if (a < 0) continue;
        const b = distToOccupied(x, y, -dx, -dy);
        // Gap width between the two occupied endpoints must be <= maxGap.
        if (b > 0 && a + b - 1 <= maxGap) {
          cells[idx] = OCCUPIED;
          changed++;
          break;
        }
      }
    }
  }
  return changed;
}

function fillEnclosedUnknown(
  grid: TriGrid,
  maxRegionSize: number,
  fillWith: typeof FREE | typeof OCCUPIED
): number {
  return scanComponents(grid, UNKNOWN, (size, border) => {
    if (size > maxRegionSize || border.edge > 0) return null;
    if (fillWith === FREE && border.occupied === 0 && border.free > 0) return FREE;
    if (fillWith === OCCUPIED && border.free === 0 && border.occupied > 0) return OCCUPIED;
    return null;
  });
}

// Interior unknown pockets — lidar shadows behind objects, enclosed nooks —
// are real but unreachable space; mark them occupied so nav2 treats them as
// solid. The exterior unexplored region touches the map border and is skipped.
function fillLidarShadows(grid: TriGrid, maxRegionSize: number): number {
  return scanComponents(grid, UNKNOWN, (size, border) => {
    if (size > maxRegionSize || border.edge > 0) return null;
    return OCCUPIED;
  });
}

function removeFreeIslands(grid: TriGrid, minRegionSize: number): number {
  const { width, height, cells } = grid;
  const n = width * height;
  const labels = new Int32Array(n); // 0 = unlabeled
  const sizes: number[] = [0];
  const stack = new Int32Array(n);
  let nextLabel = 1;

  for (let start = 0; start < n; start++) {
    if (cells[start] !== FREE || labels[start] !== 0) continue;
    const label = nextLabel++;
    let size = 0;
    let stackTop = 0;
    stack[stackTop++] = start;
    labels[start] = label;
    while (stackTop > 0) {
      const idx = stack[--stackTop];
      size++;
      const x = idx % width;
      const y = (idx / width) | 0;
      for (let d = 0; d < 4; d++) {
        const nx = d === 0 ? x - 1 : d === 1 ? x + 1 : x;
        const ny = d === 2 ? y - 1 : d === 3 ? y + 1 : y;
        if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
        const nIdx = ny * width + nx;
        if (cells[nIdx] === FREE && labels[nIdx] === 0) {
          labels[nIdx] = label;
          stack[stackTop++] = nIdx;
        }
      }
    }
    sizes.push(size);
  }

  let largest = 0;
  for (let l = 1; l < sizes.length; l++) {
    if (sizes[l] > sizes[largest]) largest = l;
  }
  if (largest === 0) return 0;

  let changed = 0;
  for (let i = 0; i < n; i++) {
    const l = labels[i];
    if (l !== 0 && l !== largest && sizes[l] < minRegionSize) {
      cells[i] = UNKNOWN;
      changed++;
    }
  }
  return changed;
}

type RegionShape =
  | { type: 'rect'; x: number; y: number; w: number; h: number }
  | { type: 'polygon'; points: [number, number][] };

function rasterizeShape(grid: TriGrid, shape: RegionShape): number[] {
  const { width, height } = grid;
  const indices: number[] = [];

  if (shape.type === 'rect') {
    const x0 = Math.max(0, Math.round(shape.x));
    const y0 = Math.max(0, Math.round(shape.y));
    const x1 = Math.min(width, Math.round(shape.x + shape.w));
    const y1 = Math.min(height, Math.round(shape.y + shape.h));
    for (let y = y0; y < y1; y++) {
      for (let x = x0; x < x1; x++) indices.push(y * width + x);
    }
    return indices;
  }

  // Scanline polygon fill against row centers (y + 0.5).
  const pts = shape.points;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const [, py] of pts) {
    minY = Math.min(minY, py);
    maxY = Math.max(maxY, py);
  }
  const y0 = Math.max(0, Math.floor(minY));
  const y1 = Math.min(height - 1, Math.ceil(maxY));

  for (let y = y0; y <= y1; y++) {
    const scanY = y + 0.5;
    const xs: number[] = [];
    for (let i = 0; i < pts.length; i++) {
      const [ax, ay] = pts[i];
      const [bx, by] = pts[(i + 1) % pts.length];
      if (ay <= scanY === by <= scanY) continue;
      xs.push(ax + ((scanY - ay) / (by - ay)) * (bx - ax));
    }
    xs.sort((a, b) => a - b);
    for (let k = 0; k + 1 < xs.length; k += 2) {
      const x0 = Math.max(0, Math.ceil(xs[k] - 0.5));
      const x1 = Math.min(width - 1, Math.floor(xs[k + 1] - 0.5));
      for (let x = x0; x <= x1; x++) indices.push(y * width + x);
    }
  }
  return indices;
}

const WALL_ADJACENCY_RADIUS = 3;
const WALL_ADJACENCY_MIN_FRACTION = 0.5;

// Fraction of the region's cells that lie within Chebyshev distance `radius`
// of an existing occupied cell. A straightening rect that traces a wavy wall
// scores high; a hallucinated wall across open space scores near zero.
function wallAdjacencyFraction(grid: TriGrid, indices: number[], radius: number): number {
  const { width, height, cells } = grid;
  let near = 0;
  for (const idx of indices) {
    const x = idx % width;
    const y = (idx / width) | 0;
    let found = false;
    for (let dy = -radius; dy <= radius && !found; dy++) {
      const ny = y + dy;
      if (ny < 0 || ny >= height) continue;
      for (let dx = -radius; dx <= radius; dx++) {
        const nx = x + dx;
        if (nx < 0 || nx >= width) continue;
        if (cells[ny * width + nx] === OCCUPIED) {
          found = true;
          break;
        }
      }
    }
    if (found) near++;
  }
  return indices.length === 0 ? 0 : near / indices.length;
}

function setRegion(grid: TriGrid, shape: RegionShape, value: Cell): number {
  const indices = rasterizeShape(grid, shape);
  if (indices.length === 0) {
    throw new Error('region is empty or entirely outside the map');
  }
  // A new occupied region must trace an existing wall — this blocks
  // hallucinated walls drawn across open space.
  if (value === OCCUPIED) {
    const fraction = wallAdjacencyFraction(grid, indices, WALL_ADJACENCY_RADIUS);
    if (fraction < WALL_ADJACENCY_MIN_FRACTION) {
      throw new Error(
        `occupied region rejected: only ${Math.round(fraction * 100)}% of it is within ${WALL_ADJACENCY_RADIUS} cells of an existing wall — occupied regions must trace existing walls, not cross open space`
      );
    }
  }
  let changed = 0;
  for (const idx of indices) {
    if (grid.cells[idx] !== value) {
      grid.cells[idx] = value;
      changed++;
    }
  }
  return changed;
}

// --- Dispatcher -------------------------------------------------------------

export const MAX_OPS_PER_PASS = 8;

const CELL_VALUES: Record<string, Cell> = {
  free: FREE,
  occupied: OCCUPIED,
  unknown: UNKNOWN,
};

function clampInt(value: unknown, min: number, max: number, fallback: number): number {
  const num = typeof value === 'number' && Number.isFinite(value) ? Math.round(value) : fallback;
  return Math.min(max, Math.max(min, num));
}

function parseCell(value: unknown, allowed: Cell[]): Cell {
  const cell = typeof value === 'string' ? CELL_VALUES[value] : undefined;
  if (cell === undefined || !allowed.includes(cell)) {
    throw new Error(`invalid cell value '${String(value)}'`);
  }
  return cell;
}

function parseShape(raw: unknown, scale: number): RegionShape {
  const shape = raw as Record<string, unknown> | null;
  if (!shape || typeof shape !== 'object') throw new Error('missing shape');
  if (shape.type === 'rect') {
    const nums = [shape.x, shape.y, shape.w, shape.h].map((v) =>
      typeof v === 'number' && Number.isFinite(v) ? v / scale : NaN
    );
    if (nums.some(Number.isNaN)) throw new Error('rect needs numeric x/y/w/h');
    return { type: 'rect', x: nums[0], y: nums[1], w: nums[2], h: nums[3] };
  }
  if (shape.type === 'polygon') {
    const points = shape.points;
    if (!Array.isArray(points) || points.length < 3) {
      throw new Error('polygon needs >= 3 points');
    }
    const scaled: [number, number][] = points.map((p: unknown) => {
      if (!Array.isArray(p) || typeof p[0] !== 'number' || typeof p[1] !== 'number') {
        throw new Error('polygon points must be [x, y] pairs');
      }
      return [p[0] / scale, p[1] / scale];
    });
    return { type: 'polygon', points: scaled };
  }
  throw new Error(`unknown shape type '${String(shape.type)}'`);
}

// Applies a pass of AI-planned ops. `scale` converts setRegion coordinates
// from sent-image pixels back to grid cells. Each op is atomic: on a throw the
// grid is restored to its pre-op state and the failure is recorded in
// `skipped` (fed back to the model on the next pass). Numeric params are
// clamped here so prompt violations degrade gracefully instead of failing.
export function applyOps(grid: TriGrid, ops: AiCleanOp[], scale: number): ApplyResult {
  const result: ApplyResult = { applied: [], skipped: [], cellsChanged: 0 };

  for (let i = 0; i < ops.length; i++) {
    const { op, params = {} } = ops[i] ?? {};
    if (typeof op !== 'string') {
      result.skipped.push({ op: String(op), reason: 'missing op name' });
      continue;
    }
    if (result.applied.length >= MAX_OPS_PER_PASS) {
      result.skipped.push({ op, reason: 'per-pass op limit reached' });
      continue;
    }

    const backup = grid.cells.slice();
    try {
      let changed: number;
      let detail: string;
      switch (op) {
        case 'despeckle': {
          const target = parseCell(params.target, [OCCUPIED, UNKNOWN]);
          const min = clampInt(params.minRegionSize, 1, 200, 10);
          changed = despeckle(grid, target, min);
          detail = `target=${params.target}, minRegionSize=${min}`;
          break;
        }
        case 'removeUnknownNoise': {
          const min = clampInt(params.minRegionSize, 1, 200, 20);
          changed = removeUnknownNoise(grid, min);
          detail = `minRegionSize=${min}`;
          break;
        }
        case 'solidifyWalls': {
          const radius = clampInt(params.radius, 1, 3, 2);
          changed = solidifyWalls(grid, radius);
          detail = `radius=${radius}`;
          break;
        }
        case 'closeWallGaps': {
          const maxGap = clampInt(params.maxGap, 1, 8, 3);
          changed = closeWallGaps(grid, maxGap);
          detail = `maxGap=${maxGap}`;
          break;
        }
        case 'fillEnclosedUnknown': {
          const max = clampInt(params.maxRegionSize, 1, 2000, 500);
          const fillWith = parseCell(params.fillWith, [FREE, OCCUPIED]) as
            | typeof FREE
            | typeof OCCUPIED;
          changed = fillEnclosedUnknown(grid, max, fillWith);
          detail = `maxRegionSize=${max}, fillWith=${params.fillWith}`;
          break;
        }
        case 'fillLidarShadows': {
          const max = clampInt(params.maxRegionSize, 1, 20000, 4000);
          changed = fillLidarShadows(grid, max);
          detail = `maxRegionSize=${max}`;
          break;
        }
        case 'removeFreeIslands': {
          const min = clampInt(params.minRegionSize, 1, 400, 100);
          changed = removeFreeIslands(grid, min);
          detail = `minRegionSize=${min}`;
          break;
        }
        case 'setRegion': {
          const shape = parseShape(params.shape, scale);
          const value = parseCell(params.value, [FREE, OCCUPIED, UNKNOWN]);
          changed = setRegion(grid, shape, value);
          detail = `${shape.type}, value=${params.value}`;
          break;
        }
        default:
          result.skipped.push({ op, reason: 'unknown operation' });
          continue;
      }
      result.applied.push(`${op}(${detail}): ${changed} cells changed`);
      result.cellsChanged += changed;
    } catch (err) {
      grid.cells.set(backup);
      result.skipped.push({
        op,
        reason: err instanceof Error ? err.message : String(err),
      });
    }
  }

  return result;
}
