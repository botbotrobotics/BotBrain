/**
 * Web Worker for converting OccupancyGrid messages into transferable ImageBitmaps.
 *
 * Render modes:
 *   - 'map'      : occupied = black, free = white, unknown = gray (used by base /map)
 *   - 'costmap'  : color gradient (lethal = red, inflated = orange/yellow, free = transparent)
 *   - 'costmap-rviz' : RViz2's "costmap" color scheme (see RVIZ_COSTMAP_PALETTE)
 *
 * Y axis is flipped for correct on-screen orientation (matches existing renderer).
 */
export {};

// RViz2's default Map display alpha, applied to every visible cell
const RVIZ_ALPHA = Math.round(255 * 0.7);

/**
 * RGBA per cell value, indexed by the value read as an unsigned byte (so -1 is
 * 255). Mirrors makeCostmapPalette() in rviz_default_plugins map_display.cpp.
 */
const RVIZ_COSTMAP_PALETTE = (() => {
  const palette = new Uint8ClampedArray(256 * 4);
  const set = (i: number, r: number, g: number, b: number, a = RVIZ_ALPHA) => {
    palette.set([r, g, b, a], i * 4);
  };
  // 0: free space, transparent
  set(0, 0, 0, 0, 0);
  // 1-98: blue to red as cost rises
  for (let i = 1; i <= 98; i++) {
    const v = Math.floor((255 * i) / 100);
    set(i, v, 0, 255 - v);
  }
  // 99: inscribed obstacle, cyan
  set(99, 0, 255, 255);
  // 100: lethal obstacle, purple
  set(100, 255, 0, 255);
  // 101-127: illegal positive values, green
  for (let i = 101; i <= 127; i++) set(i, 0, 255, 0);
  // 128-254: illegal negative values, red to yellow
  for (let i = 128; i <= 254; i++) set(i, 255, Math.floor((255 * (i - 128)) / (254 - 128)), 0);
  // 255 (-1): unknown, blueish greenish gray
  set(255, 0x70, 0x89, 0x86);
  return palette;
})();

interface ProcessRequest {
  id: number;
  width: number;
  height: number;
  // Int8Array values per ROS occupancy spec: -1 unknown, 0..100 occupancy
  data: Int8Array | number[];
  mode: 'map' | 'costmap' | 'costmap-rviz';
  responsePort?: MessagePort;
}

interface ProcessResponse {
  id: number;
  bitmap: ImageBitmap;
  width: number;
  height: number;
}

self.onmessage = async (e: MessageEvent<ProcessRequest>) => {
  const { id, width, height, data, mode, responsePort } = e.data;
  const total = width * height;
  const imageData = new ImageData(width, height);
  const out = imageData.data;

  if (mode === 'map') {
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const srcIdx = y * width + x;
        const dstIdx = ((height - 1 - y) * width + x) * 4;
        const value = data[srcIdx];
        let v: number;
        if (value === -1) {
          v = 100; // gray
        } else if (value > 50) {
          v = 0; // black
        } else {
          v = 255; // white
        }
        out[dstIdx] = v;
        out[dstIdx + 1] = v;
        out[dstIdx + 2] = v;
        out[dstIdx + 3] = 255;
      }
    }
  } else if (mode === 'costmap-rviz') {
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const srcIdx = y * width + x;
        const dstIdx = ((height - 1 - y) * width + x) * 4;
        const p = (data[srcIdx] & 0xff) * 4;
        out[dstIdx] = RVIZ_COSTMAP_PALETTE[p];
        out[dstIdx + 1] = RVIZ_COSTMAP_PALETTE[p + 1];
        out[dstIdx + 2] = RVIZ_COSTMAP_PALETTE[p + 2];
        out[dstIdx + 3] = RVIZ_COSTMAP_PALETTE[p + 3];
      }
    }
  } else {
    // costmap: red→orange→yellow gradient with transparency for free space
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const srcIdx = y * width + x;
        const dstIdx = ((height - 1 - y) * width + x) * 4;
        const cost = data[srcIdx];
        let r = 0, g = 0, b = 0, a = 0;
        if (cost < 0) {
          // Unknown — transparent
          a = 0;
        } else if (cost >= 99) {
          // Lethal — bright red
          r = 255; g = 0; b = 0; a = 200;
        } else if (cost >= 50) {
          // High — red/orange
          r = 255; g = 80; b = 0; a = 160;
        } else if (cost >= 25) {
          // Medium — orange
          r = 255; g = 165; b = 0; a = 120;
        } else if (cost >= 10) {
          // Low — yellow
          r = 255; g = 220; b = 0; a = 80;
        } else {
          // Near-free — fully transparent
          a = 0;
        }
        out[dstIdx] = r;
        out[dstIdx + 1] = g;
        out[dstIdx + 2] = b;
        out[dstIdx + 3] = a;
      }
    }
  }
  // Avoid unused-var warning for `total` in some build configs
  void total;

  const bitmap = await createImageBitmap(imageData);
  const response: ProcessResponse = { id, bitmap, width, height };
  if (responsePort) {
    responsePort.postMessage(response, [bitmap]);
    responsePort.close();
  } else {
    (self as unknown as Worker).postMessage(response, [bitmap]);
  }
};
