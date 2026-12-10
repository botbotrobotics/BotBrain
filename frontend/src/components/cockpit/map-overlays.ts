import * as THREE from 'three';
import { Line2 } from 'three/examples/jsm/lines/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';

/**
 * Overlay builders for the map 3D view. Every overlay is a scene-agnostic
 * factory returning `{ object, update…(), dispose() }`, mirroring the
 * rgbd-point-cloud-builder pattern. All inputs are in map-frame meters (the
 * same frame as the floor/walls origin), so coordinates go straight into the
 * Z-up world with a small +z lift so they sit above the floor. No theta
 * negation (unlike the 2D canvas, whose Y is inverted).
 */

export interface Point2 {
  x: number;
  y: number;
}

export interface Goal {
  x: number;
  y: number;
  theta: number;
}

// Z heights (m) keep overlays layered above the floor and each other.
const Z_TRAIL = 0.015;
const Z_PLAN = 0.03;
const Z_GOAL = 0.02;
const Z_WAYPOINT = 0.02;

// ───────────────────────────── Nav path (/plan) ─────────────────────────────

export interface NavPathOverlay {
  object: THREE.Object3D;
  /** Replace the planned path. <2 points hides the line. */
  update(points: Point2[]): void;
  /** Keep the fat-line width pixel-accurate — call on viewer resize. */
  setResolution(width: number, height: number): void;
  dispose(): void;
}

export function createNavPath(): NavPathOverlay {
  const geometry = new LineGeometry();
  const material = new LineMaterial({
    color: 0x39ff14,
    linewidth: 4, // pixels
    transparent: true,
    opacity: 0.92,
    dashed: false,
  });
  material.toneMapped = false;
  material.resolution.set(1, 1);

  const line = new Line2(geometry, material);
  line.frustumCulled = false;
  line.visible = false;
  line.renderOrder = 20;

  function update(points: Point2[]) {
    if (!points || points.length < 2) {
      line.visible = false;
      return;
    }
    const positions: number[] = [];
    for (const p of points) positions.push(p.x, p.y, Z_PLAN);
    geometry.setPositions(positions);
    line.computeLineDistances();
    line.visible = true;
  }

  function setResolution(width: number, height: number) {
    material.resolution.set(width, height);
  }

  function dispose() {
    geometry.dispose();
    material.dispose();
  }

  return { object: line, update, setResolution, dispose };
}

// ───────────────────────────── Goal marker ──────────────────────────────────

export interface GoalMarkerOverlay {
  object: THREE.Object3D;
  setGoal(goal: Goal | null): void;
  /** Drive the pulse animation; pass a millisecond timestamp. */
  tick(timeMs: number): void;
  dispose(): void;
}

export function createGoalMarker(): GoalMarkerOverlay {
  const group = new THREE.Group();
  group.name = 'GoalMarker';
  group.visible = false;
  group.renderOrder = 22;

  const color = 0x10b981;
  const mat = new THREE.MeshStandardMaterial({
    color,
    emissive: color,
    emissiveIntensity: 0.6,
    roughness: 0.4,
    metalness: 0,
    transparent: true,
    opacity: 0.9,
  });

  // Vertical beacon (cylinder axis is +Y by default → rotate to +Z).
  const beaconGeo = new THREE.CylinderGeometry(0.05, 0.05, 0.8, 12);
  const beacon = new THREE.Mesh(beaconGeo, mat);
  beacon.rotation.x = Math.PI / 2;
  beacon.position.set(0, 0, 0.4);
  group.add(beacon);

  // Flat heading arrow on the floor: cone (axis +Y) rotated so its tip points
  // +X at theta=0; group.rotation.z applies the goal heading.
  const coneGeo = new THREE.ConeGeometry(0.13, 0.34, 18);
  const cone = new THREE.Mesh(coneGeo, mat);
  cone.rotation.z = -Math.PI / 2;
  cone.position.set(0.32, 0, Z_GOAL);
  group.add(cone);

  // Pulsing ground ring.
  const ringGeo = new THREE.RingGeometry(0.22, 0.3, 28);
  const ringMat = new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: 0.5,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const ring = new THREE.Mesh(ringGeo, ringMat);
  ring.position.set(0, 0, Z_GOAL);
  group.add(ring);

  function setGoal(goal: Goal | null) {
    if (!goal) {
      group.visible = false;
      return;
    }
    group.position.set(goal.x, goal.y, 0);
    group.rotation.z = goal.theta;
    group.visible = true;
  }

  function tick(timeMs: number) {
    if (!group.visible) return;
    const phase = (Math.sin(timeMs * 0.004) + 1) / 2; // 0..1
    const scale = 1 + phase * 0.6;
    ring.scale.set(scale, scale, 1);
    ringMat.opacity = 0.5 * (1 - phase) + 0.1;
  }

  function dispose() {
    beaconGeo.dispose();
    coneGeo.dispose();
    ringGeo.dispose();
    mat.dispose();
    ringMat.dispose();
  }

  return { object: group, setGoal, tick, dispose };
}

// ──────────────────────────── Trajectory trail ──────────────────────────────

export interface TrajectoryTrailOverlay {
  object: THREE.Object3D;
  /** Append a driven pose; ignored unless the robot moved ≥ MIN_STEP. */
  push(x: number, y: number): void;
  reset(): void;
  dispose(): void;
}

const TRAIL_MIN_STEP = 0.05; // meters between recorded points

export function createTrajectoryTrail(maxPoints = 600): TrajectoryTrailOverlay {
  const positions = new Float32Array(maxPoints * 3);
  const colors = new Float32Array(maxPoints * 3);

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geometry.setDrawRange(0, 0);

  const material = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.85,
  });
  const line = new THREE.Line(geometry, material);
  line.frustumCulled = false;
  line.renderOrder = 18;

  // Newest point bright cyan, fading to dark blue at the tail.
  const head = new THREE.Color(0x4dd0ff);
  const tail = new THREE.Color(0x0a2540);

  const pts: number[] = []; // flat [x,y, x,y, ...], oldest first
  let last: { x: number; y: number } | null = null;

  function rebuild() {
    const count = pts.length / 2;
    for (let i = 0; i < count; i++) {
      positions[i * 3] = pts[i * 2];
      positions[i * 3 + 1] = pts[i * 2 + 1];
      positions[i * 3 + 2] = Z_TRAIL;
      const t = count > 1 ? i / (count - 1) : 1; // 0 tail .. 1 head
      const c = tail.clone().lerp(head, t);
      colors[i * 3] = c.r;
      colors[i * 3 + 1] = c.g;
      colors[i * 3 + 2] = c.b;
    }
    geometry.attributes.position.needsUpdate = true;
    geometry.attributes.color.needsUpdate = true;
    geometry.setDrawRange(0, count);
  }

  function push(x: number, y: number) {
    if (last && Math.hypot(x - last.x, y - last.y) < TRAIL_MIN_STEP) return;
    last = { x, y };
    pts.push(x, y);
    if (pts.length > maxPoints * 2) pts.splice(0, pts.length - maxPoints * 2);
    rebuild();
  }

  function reset() {
    pts.length = 0;
    last = null;
    geometry.setDrawRange(0, 0);
  }

  function dispose() {
    geometry.dispose();
    material.dispose();
  }

  return { object: line, push, reset, dispose };
}

// ──────────────────────────── Waypoint route ────────────────────────────────

export interface WaypointRouteOverlay {
  object: THREE.Object3D;
  /** Rebuild markers from the route. `currentIndex` colors visited/current/
   *  upcoming differently (-1 = no active index). */
  setRoute(points: Point2[], currentIndex?: number): void;
  dispose(): void;
}

export function createWaypointRoute(): WaypointRouteOverlay {
  const group = new THREE.Group();
  group.name = 'WaypointRoute';
  group.renderOrder = 21;

  const discGeo = new THREE.CircleGeometry(0.2, 24);
  const ringGeo = new THREE.RingGeometry(0.2, 0.26, 24);

  // Tracked so we can dispose per-rebuild allocations (materials + sprite textures).
  let discMats: THREE.Material[] = [];
  let ringMats: THREE.Material[] = [];
  let spriteTextures: THREE.Texture[] = [];
  let spriteMats: THREE.SpriteMaterial[] = [];
  let signature = '';

  const COLOR_VISITED = 0x6b7280; // gray
  const COLOR_CURRENT = 0xf59e0b; // amber
  const COLOR_UPCOMING = 0x3b82f6; // blue

  function makeNumberSprite(n: number, hex: number): THREE.Sprite {
    const size = 64;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = `#${hex.toString(16).padStart(6, '0')}`;
    ctx.beginPath();
    ctx.arc(size / 2, size / 2, size / 2 - 2, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 38px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(n), size / 2, size / 2 + 2);

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false });
    const sprite = new THREE.Sprite(mat);
    sprite.scale.set(0.5, 0.5, 0.5);
    spriteTextures.push(tex);
    spriteMats.push(mat);
    return sprite;
  }

  function clear() {
    group.clear();
    discMats.forEach((m) => m.dispose());
    ringMats.forEach((m) => m.dispose());
    spriteMats.forEach((m) => m.dispose());
    spriteTextures.forEach((t) => t.dispose());
    discMats = [];
    ringMats = [];
    spriteMats = [];
    spriteTextures = [];
  }

  function setRoute(points: Point2[], currentIndex = -1) {
    const sig =
      points.map((p) => `${p.x.toFixed(2)},${p.y.toFixed(2)}`).join('|') +
      `#${currentIndex}`;
    if (sig === signature) return;
    signature = sig;

    clear();
    if (!points || points.length === 0) return;

    points.forEach((p, i) => {
      const hex =
        i === currentIndex
          ? COLOR_CURRENT
          : currentIndex >= 0 && i < currentIndex
            ? COLOR_VISITED
            : COLOR_UPCOMING;

      const discMat = new THREE.MeshBasicMaterial({
        color: hex,
        transparent: true,
        opacity: 0.35,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const disc = new THREE.Mesh(discGeo, discMat);
      disc.position.set(p.x, p.y, Z_WAYPOINT);
      group.add(disc);
      discMats.push(discMat);

      const ringMat = new THREE.MeshBasicMaterial({
        color: hex,
        transparent: true,
        opacity: 0.9,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const ring = new THREE.Mesh(ringGeo, ringMat);
      ring.position.set(p.x, p.y, Z_WAYPOINT + 0.001);
      group.add(ring);
      ringMats.push(ringMat);

      const sprite = makeNumberSprite(i + 1, hex);
      sprite.position.set(p.x, p.y, 0.5);
      group.add(sprite);
    });
  }

  function dispose() {
    clear();
    discGeo.dispose();
    ringGeo.dispose();
  }

  return { object: group, setRoute, dispose };
}
