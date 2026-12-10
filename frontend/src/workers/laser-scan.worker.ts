/**
 * Web Worker for converting raw LaserScan messages into transferable Float32Array
 * position + color buffers, including a decay-scanHistory blend.
 *
 * The robot's world transform (origin + 3x3 rotation) is computed on the main
 * thread (where Three.js owns the URDF) and posted with each scan. The worker
 * applies the transform, builds the buffers, and returns transferable typed
 * arrays so the main thread only has to assign them to the BufferGeometry.
 */
export {};

interface ProcessRequest {
  id: number;
  scan: {
    ranges: number[];
    intensities: number[];
    angle_min: number;
    angle_increment: number;
    range_min: number;
    range_max: number;
  };
  // 4x4 column-major matrix (mat4) decomposed from robot.matrixWorld
  robotMatrix: number[];
  // LIDAR Z offset relative to robot base
  lidarZ: number;
  // Decay window (ms) — older scanHistory points fade out
  decayMs: number;
  // Wall-clock timestamp of this scan (Date.now())
  timestamp: number;
}

interface ProcessResponse {
  id: number;
  positions: Float32Array;
  colors: Float32Array;
}

interface HistoryEntry {
  positions: Float32Array;
  colors: Float32Array;
  timestamp: number;
}

const scanHistory: HistoryEntry[] = [];

function applyMatrix4(out: [number, number, number], x: number, y: number, z: number, m: number[]): void {
  // Column-major: m[col*4 + row]
  const w = m[3] * x + m[7] * y + m[11] * z + m[15] || 1;
  out[0] = (m[0] * x + m[4] * y + m[8] * z + m[12]) / w;
  out[1] = (m[1] * x + m[5] * y + m[9] * z + m[13]) / w;
  out[2] = (m[2] * x + m[6] * y + m[10] * z + m[14]) / w;
}

// HSL → RGB: matches THREE.Color.setHSL (h,s,l in [0,1])
function hslToRgb(out: [number, number, number], h: number, s: number, l: number): void {
  const hue2rgb = (p: number, q: number, t: number) => {
    if (t < 0) t += 1;
    if (t > 1) t -= 1;
    if (t < 1 / 6) return p + (q - p) * 6 * t;
    if (t < 1 / 2) return q;
    if (t < 2 / 3) return p + (q - p) * (2 / 3 - t) * 6;
    return p;
  };
  if (s === 0) {
    out[0] = out[1] = out[2] = l;
    return;
  }
  const q = l < 0.5 ? l * (1 + s) : l + s - l * s;
  const p = 2 * l - q;
  out[0] = hue2rgb(p, q, h + 1 / 3);
  out[1] = hue2rgb(p, q, h);
  out[2] = hue2rgb(p, q, h - 1 / 3);
}

self.onmessage = (e: MessageEvent<ProcessRequest>) => {
  // Control messages (e.g. {command:'reset'}) are handled by the listener below
  if ((e.data as unknown as { command?: string }).command) return;
  const { id, scan, robotMatrix, lidarZ, decayMs, timestamp } = e.data;
  const { ranges, intensities, angle_min, angle_increment, range_min, range_max } = scan;

  // First pass: count valid points so we can allocate exactly
  let validCount = 0;
  for (let i = 0; i < ranges.length; i++) {
    const r = ranges[i];
    if (r >= range_min && r <= range_max) validCount++;
  }

  const currentPositions = new Float32Array(validCount * 3);
  const currentColors = new Float32Array(validCount * 3);

  const worldPoint: [number, number, number] = [0, 0, 0];
  const rgb: [number, number, number] = [0, 0, 0];

  let p = 0;
  for (let i = 0; i < ranges.length; i++) {
    const range = ranges[i];
    if (range < range_min || range > range_max) continue;

    const angle = angle_min + i * angle_increment;
    const lx = range * Math.cos(angle);
    const ly = range * Math.sin(angle);
    applyMatrix4(worldPoint, lx, ly, lidarZ, robotMatrix);

    currentPositions[p * 3] = worldPoint[0];
    currentPositions[p * 3 + 1] = worldPoint[1];
    currentPositions[p * 3 + 2] = worldPoint[2];

    const distanceRatio = range / range_max;
    hslToRgb(rgb, 0.6 - distanceRatio * 0.4, 0.85, 0.5 + distanceRatio * 0.3);
    currentColors[p * 3] = rgb[0];
    currentColors[p * 3 + 1] = rgb[1];
    currentColors[p * 3 + 2] = rgb[2];

    p++;
  }

  // Append to scanHistory
  scanHistory.push({ positions: currentPositions, colors: currentColors, timestamp });

  // Drop expired entries
  const cutoff = timestamp - decayMs;
  while (scanHistory.length > 0 && scanHistory[0].timestamp < cutoff) {
    scanHistory.shift();
  }

  // Combine all valid scanHistory into a single transferable buffer
  let total = 0;
  for (const h of scanHistory) total += h.positions.length;

  const positions = new Float32Array(total);
  const colors = new Float32Array(total);

  let offset = 0;
  for (const h of scanHistory) {
    const age = timestamp - h.timestamp;
    const opacityFactor = Math.max(0, 1 - age / decayMs);

    positions.set(h.positions, offset);
    if (opacityFactor === 1) {
      colors.set(h.colors, offset);
    } else {
      for (let i = 0; i < h.colors.length; i++) {
        colors[offset + i] = h.colors[i] * opacityFactor;
      }
    }
    offset += h.positions.length;
  }

  const response: ProcessResponse = { id, positions, colors };
  (self as unknown as Worker).postMessage(response, [positions.buffer, colors.buffer]);
};

// Reset scanHistory on connection change (main thread tells us)
self.addEventListener('message', (e: MessageEvent<{ command?: string }>) => {
  if (e.data && e.data.command === 'reset') {
    scanHistory.length = 0;
  }
});
