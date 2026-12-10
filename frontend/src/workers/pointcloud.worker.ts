/**
 * Web Worker for decoding sensor_msgs/PointCloud2 messages into transferable
 * world-space position buffers.
 *
 * Stateless: each request carries the byte payload plus the two transforms
 * (cloud frame → base_link static mount, base_link → scene world). Decode,
 * transform, and validity filtering are fused into a single pass. Colors are
 * NOT produced here — the point-cloud layer's shader derives them from world Z.
 */
export {};

interface PointFieldLike {
  name: string;
  offset: number;
  datatype: number;
  count: number;
}

interface PointCloudRequest {
  id: number;
  /** Tight, offset-0 byte copy (buffer transferred) — or a base64 string (JSON fallback) */
  data: Uint8Array | string;
  fields: PointFieldLike[];
  pointStep: number;
  width: number;
  height: number;
  isBigendian: boolean;
  /** Column-major mat4: base_link → scene world (robot.matrixWorld) */
  robotMatrix: number[];
  /** Column-major mat4: cloud frame → base_link (from /tf_static, or fallback) */
  lidarToBase: number[];
}

interface PointCloudResponse {
  id: number;
  /** Number of valid points packed at the start of `positions` */
  count: number;
  positions: Float32Array;
}

const FLOAT32 = 7;
const FLOAT64 = 8;

// Validity culling in the sensor's local frame
const MAX_RANGE_SQ = 30 * 30;
const MIN_RANGE_SQ = 0.05 * 0.05;

function base64ToUint8(b64: string): Uint8Array {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

/** Column-major mat4 product a · b. */
function mat4Multiply(a: number[], b: number[]): number[] {
  const out = new Array<number>(16);
  for (let col = 0; col < 4; col++) {
    for (let row = 0; row < 4; row++) {
      let sum = 0;
      for (let k = 0; k < 4; k++) {
        sum += a[k * 4 + row] * b[col * 4 + k];
      }
      out[col * 4 + row] = sum;
    }
  }
  return out;
}

self.onmessage = (e: MessageEvent<PointCloudRequest>) => {
  // Interface parity with the laser-scan worker's control messages
  if ((e.data as unknown as { command?: string }).command) return;

  const { id, fields, pointStep, width, height, isBigendian, robotMatrix, lidarToBase } = e.data;
  const bytes = typeof e.data.data === 'string' ? base64ToUint8(e.data.data) : e.data.data;

  const byName = new Map(fields.map((f) => [f.name, f]));
  const fx = byName.get('x');
  const fy = byName.get('y');
  const fz = byName.get('z');

  const empty = () =>
    (self as unknown as Worker).postMessage(
      { id, count: 0, positions: new Float32Array(0) } satisfies PointCloudResponse
    );

  if (!fx || !fy || !fz || pointStep <= 0) {
    empty();
    return;
  }

  // cloud frame → scene world, composed once per frame
  const m = mat4Multiply(robotMatrix, lidarToBase);
  const m0 = m[0], m1 = m[1], m2 = m[2];
  const m4 = m[4], m5 = m[5], m6 = m[6];
  const m8 = m[8], m9 = m[9], m10 = m[10];
  const m12 = m[12], m13 = m[13], m14 = m[14];

  const n = Math.min(width * height, Math.floor(bytes.byteLength / pointStep));
  const positions = new Float32Array(n * 3);
  let count = 0;

  const fastPath =
    !isBigendian &&
    fx.datatype === FLOAT32 &&
    fy.datatype === FLOAT32 &&
    fz.datatype === FLOAT32 &&
    pointStep % 4 === 0 &&
    fx.offset % 4 === 0 &&
    fy.offset % 4 === 0 &&
    fz.offset % 4 === 0 &&
    bytes.byteOffset % 4 === 0;

  const emit = (x: number, y: number, z: number) => {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    const r2 = x * x + y * y + z * z;
    if (r2 > MAX_RANGE_SQ || r2 < MIN_RANGE_SQ) return;
    const o = count * 3;
    positions[o] = m0 * x + m4 * y + m8 * z + m12;
    positions[o + 1] = m1 * x + m5 * y + m9 * z + m13;
    positions[o + 2] = m2 * x + m6 * y + m10 * z + m14;
    count++;
  };

  if (fastPath) {
    const f32 = new Float32Array(
      bytes.buffer,
      bytes.byteOffset,
      Math.floor(bytes.byteLength / 4)
    );
    const stride = pointStep / 4;
    const xi = fx.offset / 4;
    const yi = fy.offset / 4;
    const zi = fz.offset / 4;
    for (let i = 0, b = 0; i < n; i++, b += stride) {
      emit(f32[b + xi], f32[b + yi], f32[b + zi]);
    }
  } else {
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const little = !isBigendian;
    const read = (f: PointFieldLike, base: number): number =>
      f.datatype === FLOAT64
        ? dv.getFloat64(base + f.offset, little)
        : dv.getFloat32(base + f.offset, little);
    if (
      (fx.datatype !== FLOAT32 && fx.datatype !== FLOAT64) ||
      (fy.datatype !== FLOAT32 && fy.datatype !== FLOAT64) ||
      (fz.datatype !== FLOAT32 && fz.datatype !== FLOAT64)
    ) {
      empty();
      return;
    }
    for (let i = 0, base = 0; i < n; i++, base += pointStep) {
      emit(read(fx, base), read(fy, base), read(fz, base));
    }
  }

  const response: PointCloudResponse = { id, count, positions };
  (self as unknown as Worker).postMessage(response, [positions.buffer]);
};
