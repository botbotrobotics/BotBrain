import * as THREE from 'three';

/**
 * Voxelized lidar layer: incoming world-space points snap to a fixed 3D grid
 * and render as solid instanced cubes.
 *
 * Persistence is refresh-while-seen: a voxel's `birth` timestamp is refreshed
 * every time the lidar hits its cell again, so stable structure (walls,
 * furniture) stays solid indefinitely while cells the sensor stops seeing
 * fade out (shrink away) after ~fadeSeconds. Snapping to a fixed grid also
 * merges the L1's sparse rosette scan lines into filled surfaces instead of
 * stripe artifacts, and makes re-observations idempotent.
 *
 * All aging runs on the GPU (uTime - instanceBirth); the CPU only touches
 * voxel slots on ingest and reclaims expired slots in a periodic sweep.
 * Cubes are opaque (no blending/sorting issues); fade-out is a scale shrink.
 *
 * Self-contained and scene-agnostic, mirroring rgbd-point-cloud-builder.ts.
 */

const DEFAULT_VOXEL_SIZE = 0.056; // meters
const DEFAULT_CAPACITY = 300_000; // voxel slots (~940 m² of 5.6cm surface)
const FADE_SECONDS = 8.0; // time-since-last-seen before a voxel dissolves
const BIRTH_SENTINEL = -1e9; // "slot unused" — reads as expired
const RECLAIM_INTERVAL_S = 2.0;
// Quantized indices are offset by 32768 and packed 16 bits per axis, so the
// grid spans ±32768 cells (±2.6 km at 8 cm) and the packed key fits in a
// float64-exact integer.
const KEY_HALF = 32768;
const KEY_SPAN = 65536;

// Height-gradient stops (world Z, floor-relative) are tuned for the viewer's
// light-gray background: every stop is a saturated mid-dark hue.
const VERT_SHADER = /* glsl */ `
  precision highp float;

  #include <fog_pars_vertex>

  attribute vec3 instanceOffset;  // voxel center, world frame
  attribute float instanceBirth;  // last-seen time (drives the fade)
  attribute float instanceSpawn;  // first-seen time (drives grow-in/newness —
                                  // refreshes must NOT replay the spawn pop)

  uniform float uTime;            // seconds, same clock, advanced each rAF
  uniform float uFadeSeconds;
  uniform float uVoxelSize;

  varying vec3 vColor;

  vec3 heightColor(float z) {
    float t = clamp((z + 0.30) / 2.30, 0.0, 1.0);   // maps [-0.30, 2.0] m
    vec3 c0 = vec3(0.114, 0.306, 0.847);  // #1D4ED8 deep blue  (floor)
    vec3 c1 = vec3(0.031, 0.569, 0.698);  // #0891B2 cyan
    vec3 c2 = vec3(0.020, 0.588, 0.412);  // #059669 green
    vec3 c3 = vec3(0.792, 0.541, 0.016);  // #CA8A04 gold
    vec3 c4 = vec3(0.918, 0.345, 0.047);  // #EA580C orange     (ceiling)
    vec3 col = mix(c0,  c1, smoothstep(0.00, 0.25, t));
    col      = mix(col, c2, smoothstep(0.25, 0.50, t));
    col      = mix(col, c3, smoothstep(0.50, 0.75, t));
    col      = mix(col, c4, smoothstep(0.75, 1.00, t));
    return col;
  }

  void main() {
    float age = uTime - instanceBirth;

    // Expired or unused slot: collapse outside the clip volume — vertex-only
    // cost, no fragments generated.
    if (age < 0.0 || age >= uFadeSeconds) {
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
      vColor = vec3(0.0);
      return;
    }

    // Spawn pop: grow in over 0.25s from FIRST sighting only (re-observation
    // refreshes birth, not spawn, so persistent voxels rest at full size).
    // Expiry: shrink away over the last 35% of the time-since-last-seen fade
    // window. Opaque cubes fade by scale, not alpha.
    float sinceSpawn = uTime - instanceSpawn;
    float grow = smoothstep(0.0, 0.25, sinceSpawn);
    float shrink = 1.0 - smoothstep(uFadeSeconds * 0.65, uFadeSeconds, age);
    float scale = uVoxelSize * mix(0.3, 1.0, grow) * shrink;

    vec3 worldPos = instanceOffset + position * scale;
    vec4 mvPosition = modelViewMatrix * vec4(worldPos, 1.0);
    gl_Position = projectionMatrix * mvPosition;
    #include <fog_vertex>

    // Height hue with simple per-face lambert shading so the cubes read as
    // volumes (fixed world-space key light, no scene-light dependency).
    vec3 base = heightColor(instanceOffset.z);
    float light = 0.72 + 0.28 * max(dot(normal, normalize(vec3(0.45, 0.3, 0.85))), 0.0);
    // Freshly discovered voxels get a brief ink-darkened pulse (reads on
    // light bg); driven by first sighting so persistent voxels don't flicker.
    float newness = 1.0 - smoothstep(0.0, 0.35, sinceSpawn);
    vColor = base * light * (1.0 - 0.15 * newness);
  }
`;

const FRAG_SHADER = /* glsl */ `
  precision highp float;

  #include <fog_pars_fragment>

  varying vec3 vColor;

  void main() {
    gl_FragColor = vec4(vColor, 1.0);
    #include <fog_fragment>
  }
`;

export interface LidarPointCloudLayer {
  /** Add to the scene once. */
  points: THREE.Mesh;
  /** Ingest `count` world-frame xyz triples; touches/creates their voxels. */
  ingest(positions: Float32Array, count: number): void;
  /** Advance the fade clock + periodic slot reclaim — call once per rAF. */
  tick(): void;
  /** Drop all voxels instantly (toggle-off, robot switch, frame change). */
  clear(): void;
  dispose(): void;
}

export function createLidarPointCloudLayer(opts?: {
  capacity?: number;
  fadeSeconds?: number;
  voxelSize?: number;
}): LidarPointCloudLayer {
  const capacity = opts?.capacity ?? DEFAULT_CAPACITY;
  const voxelSize = opts?.voxelSize ?? DEFAULT_VOXEL_SIZE;
  const fadeSeconds = opts?.fadeSeconds ?? FADE_SECONDS;
  const invVoxel = 1 / voxelSize;

  // Instanced unit cube; offsets/scale applied in the shader.
  const box = new THREE.BoxGeometry(1, 1, 1);
  const geometry = new THREE.InstancedBufferGeometry();
  geometry.index = box.index;
  geometry.setAttribute('position', box.getAttribute('position'));
  geometry.setAttribute('normal', box.getAttribute('normal'));

  const offsetArray = new Float32Array(capacity * 3);
  const birthArray = new Float32Array(capacity).fill(BIRTH_SENTINEL);
  const spawnArray = new Float32Array(capacity);
  const offsetAttr = new THREE.InstancedBufferAttribute(offsetArray, 3).setUsage(
    THREE.DynamicDrawUsage
  );
  const birthAttr = new THREE.InstancedBufferAttribute(birthArray, 1).setUsage(
    THREE.DynamicDrawUsage
  );
  const spawnAttr = new THREE.InstancedBufferAttribute(spawnArray, 1).setUsage(
    THREE.DynamicDrawUsage
  );
  geometry.setAttribute('instanceOffset', offsetAttr);
  geometry.setAttribute('instanceBirth', birthAttr);
  geometry.setAttribute('instanceSpawn', spawnAttr);
  geometry.instanceCount = 0;
  // Never computed — voxels span the whole scene and culling is disabled.
  geometry.boundingSphere = new THREE.Sphere(new THREE.Vector3(), 1000);

  const material = new THREE.ShaderMaterial({
    uniforms: {
      // Fog uniforms so the cloud fades with map-mode fog like the rest of
      // the scene (ShaderMaterial doesn't merge these automatically).
      ...THREE.UniformsUtils.clone(THREE.UniformsLib.fog),
      uTime: { value: 0 },
      uFadeSeconds: { value: fadeSeconds },
      uVoxelSize: { value: voxelSize },
    },
    vertexShader: VERT_SHADER,
    fragmentShader: FRAG_SHADER,
    fog: true,
  });

  const points = new THREE.Mesh(geometry, material);
  points.frustumCulled = false;
  points.renderOrder = 10;

  // Layer-local clock: subtracting t0 keeps float32 birth values precise.
  const t0 = performance.now();
  const now = () => (performance.now() - t0) / 1000;

  // Voxel registry: packed grid key → slot index.
  const slotByKey = new Map<number, number>();
  const keyBySlot = new Float64Array(capacity);
  const freeSlots: number[] = [];
  let highWater = 0; // slots ever allocated; geometry.instanceCount mirror
  let lastReclaim = 0;
  // Offset ranged-update fallback: past 64 pending ranges (ingesting while
  // not drawing — off-screen viewer or voxels hidden behind cams-in-3D), fall
  // back to one full-buffer upload on the next actual draw instead of
  // dropping the pre-clear writes.
  //
  // NOTE: birthAttr deliberately never uses update ranges. Refresh-touches
  // hit thousands of scattered slots per ingest; as ranges that would decay
  // into thousands of tiny bufferSubData calls, while a full upload of the
  // ~1.2MB birth buffer at ~5Hz is trivial. Empty ranges + needsUpdate =
  // full upload in three.
  let needsFullUpload = false;

  function allocSlot(): number {
    const free = freeSlots.pop();
    if (free !== undefined) return free;
    if (highWater < capacity) return highWater++;
    return -1; // registry full — drop new voxels (bounded by fade+reclaim)
  }

  function ingest(positions: Float32Array, count: number): void {
    if (count <= 0) return;
    const birthSec = now();

    for (let i = 0; i < count; i++) {
      const o = i * 3;
      const ix = Math.floor(positions[o] * invVoxel) + KEY_HALF;
      const iy = Math.floor(positions[o + 1] * invVoxel) + KEY_HALF;
      const iz = Math.floor(positions[o + 2] * invVoxel) + KEY_HALF;
      if (
        ix < 0 || ix >= KEY_SPAN ||
        iy < 0 || iy >= KEY_SPAN ||
        iz < 0 || iz >= KEY_SPAN
      ) {
        continue;
      }
      const key = (ix * KEY_SPAN + iy) * KEY_SPAN + iz;

      const existing = slotByKey.get(key);
      if (existing !== undefined) {
        birthArray[existing] = birthSec; // refresh-while-seen
        continue;
      }

      const slot = allocSlot();
      if (slot < 0) continue;
      slotByKey.set(key, slot);
      keyBySlot[slot] = key;
      const so = slot * 3;
      offsetArray[so] = (ix - KEY_HALF + 0.5) * voxelSize;
      offsetArray[so + 1] = (iy - KEY_HALF + 0.5) * voxelSize;
      offsetArray[so + 2] = (iz - KEY_HALF + 0.5) * voxelSize;
      birthArray[slot] = birthSec;
      spawnArray[slot] = birthSec;
      if (!needsFullUpload) {
        offsetAttr.addUpdateRange(so, 3);
        spawnAttr.addUpdateRange(slot, 1);
      }
    }

    if (!needsFullUpload && offsetAttr.updateRanges.length > 64) {
      offsetAttr.clearUpdateRanges();
      spawnAttr.clearUpdateRanges();
      needsFullUpload = true;
    }

    // Offsets/spawns only change when voxels were allocated — a refresh-only
    // ingest must not version-bump them (empty ranges + needsUpdate would
    // full-upload the 1.8MB offset buffer for nothing).
    if (offsetAttr.updateRanges.length > 0 || needsFullUpload) {
      offsetAttr.needsUpdate = true;
      spawnAttr.needsUpdate = true;
    }
    birthAttr.needsUpdate = true;
    geometry.instanceCount = highWater;
  }

  function reclaimExpired(nowSec: number): void {
    // Free slots whose voxels fully faded so long-running sessions don't
    // exhaust the registry. Margin avoids racing the shader's fade tail.
    const cutoff = nowSec - fadeSeconds - 1.0;
    let freed = false;
    for (let slot = 0; slot < highWater; slot++) {
      const birth = birthArray[slot];
      if (birth !== BIRTH_SENTINEL && birth < cutoff) {
        slotByKey.delete(keyBySlot[slot]);
        birthArray[slot] = BIRTH_SENTINEL;
        freeSlots.push(slot);
        freed = true;
      }
    }
    if (!freed) return;

    // Shrink the drawn instance range over any trailing dead region so
    // long-gone voxels stop costing vertex work forever.
    let hw = highWater;
    while (hw > 0 && birthArray[hw - 1] === BIRTH_SENTINEL) hw--;
    if (hw < highWater) {
      highWater = hw;
      geometry.instanceCount = hw;
      // Freed slots at/above the new high water would render outside the
      // drawn range if reused — drop them; allocSlot regrows via highWater.
      for (let i = freeSlots.length - 1; i >= 0; i--) {
        if (freeSlots[i] >= hw) freeSlots.splice(i, 1);
      }
    }
    birthAttr.needsUpdate = true;
  }

  function tick(): void {
    const t = now();
    material.uniforms.uTime.value = t;
    // tick() runs synchronously right before renderer.render, so if the mesh
    // will draw this frame the pending full upload resolves now and later
    // ingests can safely go back to ranged updates.
    if (needsFullUpload && points.visible) {
      needsFullUpload = false;
    }
    if (t - lastReclaim > RECLAIM_INTERVAL_S) {
      lastReclaim = t;
      reclaimExpired(t);
    }
  }

  function clear(): void {
    slotByKey.clear();
    freeSlots.length = 0;
    highWater = 0;
    geometry.instanceCount = 0;
    birthArray.fill(BIRTH_SENTINEL);
    offsetAttr.clearUpdateRanges();
    spawnAttr.clearUpdateRanges();
    birthAttr.clearUpdateRanges();
    birthAttr.needsUpdate = true;
    needsFullUpload = false;
  }

  function dispose(): void {
    geometry.dispose();
    box.dispose();
    material.dispose();
  }

  return { points, ingest, tick, clear, dispose };
}
