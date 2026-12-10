/**
 * One-shot resolver for a static TF chain (cloud frame → base frame).
 *
 * /tf_static is latched, but the burst arrives as MULTIPLE messages from
 * different static broadcasters — a single message may carry only part of the
 * tree (e.g. only camera frames). So we accumulate child→parent links across
 * messages and re-attempt the chain walk after each one.
 *
 * Framework-free (no THREE import): matrices are column-major number[16],
 * directly consumable by workers and THREE.Matrix4.fromArray alike.
 */
import type { TopicManager } from './TopicManager';

interface TfTransformStamped {
  header: { frame_id: string };
  child_frame_id: string;
  transform: {
    translation: { x: number; y: number; z: number };
    rotation: { x: number; y: number; z: number; w: number };
  };
}

interface TfMessage {
  transforms: TfTransformStamped[];
}

export interface TfLink {
  parent: string;
  x: number;
  y: number;
  z: number;
  qx: number;
  qy: number;
  qz: number;
  qw: number;
}

export interface StaticTransformResult {
  /** Column-major mat4: p_base = matrix · p_cloudFrame */
  matrix: number[];
  /** false when the chain couldn't be resolved and `matrix` is the fallback */
  resolved: boolean;
}

const IDENTITY16 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];

/** Matches the legacy hardcoded lidar mount (lidarZ = 0.16 above base). */
export const FALLBACK_LIDAR_MATRIX = [
  1, 0, 0, 0,
  0, 1, 0, 0,
  0, 0, 1, 0,
  0, 0, 0.16, 1,
];

function normFrame(frame: string): string {
  return frame.startsWith('/') ? frame.slice(1) : frame;
}

/** Column-major mat4 from a TF quaternion + translation (parent ← child). */
export function mat4FromQuatTrans(t: TfLink): number[] {
  const { qx: x, qy: y, qz: z, qw: w } = t;
  const x2 = x + x, y2 = y + y, z2 = z + z;
  const xx = x * x2, xy = x * y2, xz = x * z2;
  const yy = y * y2, yz = y * z2, zz = z * z2;
  const wx = w * x2, wy = w * y2, wz = w * z2;
  return [
    1 - (yy + zz), xy + wz, xz - wy, 0,
    xy - wz, 1 - (xx + zz), yz + wx, 0,
    xz + wy, yz - wx, 1 - (xx + yy), 0,
    t.x, t.y, t.z, 1,
  ];
}

/** Column-major mat4 product a · b. */
export function mat4Multiply(a: number[], b: number[]): number[] {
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

/**
 * Walk child→parent links from `target` up to `base`; returns the composed
 * matrix mapping target-frame points into base-frame points, or null while
 * links are still missing.
 */
function tryCompose(
  links: Map<string, TfLink>,
  target: string,
  base: string
): number[] | null {
  const chain: number[][] = [];
  let cur = target;
  let guard = 0;
  while (cur !== base) {
    const link = links.get(cur);
    if (!link || ++guard > 32) return null;
    chain.push(mat4FromQuatTrans(link)); // T(parent → cur)
    cur = link.parent;
  }
  let m = IDENTITY16.slice();
  // p_base = T(base→c1) · … · T(parentOf(target)→target) · p_target
  for (let i = chain.length - 1; i >= 0; i--) {
    m = mat4Multiply(m, chain[i]);
  }
  return m;
}

export function resolveStaticTransform(opts: {
  topicManager: TopicManager;
  targetFrame: string;
  baseFrame?: string;
  timeoutMs?: number;
}): { promise: Promise<StaticTransformResult>; cancel(): void } {
  const target = normFrame(opts.targetFrame);
  const base = normFrame(opts.baseFrame ?? 'base_link');
  const timeoutMs = opts.timeoutMs ?? 5000;

  if (target === base) {
    return {
      promise: Promise.resolve({ matrix: IDENTITY16.slice(), resolved: true }),
      cancel: () => {},
    };
  }

  let unsubscribe: (() => void) | null = null;
  let timer: ReturnType<typeof setTimeout> | null = null;
  let settled = false;
  let resolvePromise: (r: StaticTransformResult) => void;

  const promise = new Promise<StaticTransformResult>((resolve) => {
    resolvePromise = resolve;
  });

  const finish = (result: StaticTransformResult) => {
    if (settled) return;
    settled = true;
    if (timer) clearTimeout(timer);
    // Defer: finish() can fire synchronously from the cached-message delivery
    // inside subscribe(), before `unsubscribe` is assigned.
    queueMicrotask(() => unsubscribe?.());
    resolvePromise(result);
  };

  const links = new Map<string, TfLink>();

  const handleMessage = (msg: TfMessage) => {
    if (settled || !msg?.transforms) return;
    for (const ts of msg.transforms) {
      links.set(normFrame(ts.child_frame_id), {
        parent: normFrame(ts.header.frame_id),
        x: ts.transform.translation.x,
        y: ts.transform.translation.y,
        z: ts.transform.translation.z,
        qx: ts.transform.rotation.x,
        qy: ts.transform.rotation.y,
        qz: ts.transform.rotation.z,
        qw: ts.transform.rotation.w,
      });
    }
    const matrix = tryCompose(links, target, base);
    if (matrix) finish({ matrix, resolved: true });
  };

  unsubscribe = opts.topicManager.subscribe<TfMessage>(
    'tf_static_resolver',
    handleMessage,
    {
      customTopic: '/tf_static',
      customMessageType: 'tf2_msgs/msg/TFMessage',
      // JSON: ~1KB payload, avoids any CBOR-serializer risk.
      compression: 'none',
      // MUST stay synchronous: the latched burst is several distinct messages
      // and rAF coalescing (latest-wins) would silently drop some of them.
      highFrequency: false,
    }
  );

  timer = setTimeout(() => {
    console.warn(
      `[tf-static] Could not resolve '${target}' → '${base}' within ${timeoutMs}ms; ` +
        'falling back to the legacy z=0.16 lidar mount offset.'
    );
    finish({ matrix: FALLBACK_LIDAR_MATRIX.slice(), resolved: false });
  }, timeoutMs);

  return {
    promise,
    cancel: () => finish({ matrix: FALLBACK_LIDAR_MATRIX.slice(), resolved: false }),
  };
}
