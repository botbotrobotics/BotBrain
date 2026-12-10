import * as THREE from 'three';
import type { OccupancyGrid } from '@/interfaces/ros/OccupancyGrid';

export type WallStyle = 'solid' | 'translucent' | 'none';

/** Height (m) the occupied cells are extruded to. */
export const WALL_HEIGHT = 1.5;

/** Height (m) the floor plane sits at: just below z=0 so floor-level overlays
 *  render on top of it without z-fighting. Exported because the viewer rests
 *  the robot on this exact plane — grounding it to 0 instead would leave a
 *  visible gap. */
export const MAP_FLOOR_Z = -0.006;

/** Occupancy values above this are treated as occupied (walls). Matches the
 *  2D renderer's `value > 50` rule in map-view-native.tsx. */
const OCC_THRESHOLD = 50;

/** Hard cap so a huge/dense map can't allocate an unbounded InstancedMesh.
 *  Boundary-cell detection keeps real maps far below this. */
const MAX_WALL_INSTANCES = 60000;

export interface MapWorld {
  /** Group holding the floor plane + wall InstancedMesh. Add to the scene once;
   *  toggle `.visible` to show/hide. Positioned at the map origin. */
  group: THREE.Group;
  /** Number of wall instances built on the last `update()` — used by the
   *  lighting layer to decide whether shadow-casting is affordable. */
  wallCount: number;
  /** (Re)build floor + walls from a new occupancy grid. Disposes the previous
   *  meshes first, so it's safe to call repeatedly as SLAM updates the map. */
  update(grid: OccupancyGrid, style: WallStyle): void;
  /** Swap wall material between solid and translucent without touching geometry.
   *  `'none'` hides the wall mesh (floor stays visible); toggling back is instant. */
  setWallStyle(style: WallStyle): void;
  /** Free all GPU resources (floor texture + geometries + materials). */
  dispose(): void;
}

/** Builds a self-contained "map world" (textured floor + extruded walls) from a
 *  ROS OccupancyGrid, in the Z-up scene convention used by robot-3d-viewer.
 *  Scene/camera-agnostic, mirroring the rgbd-point-cloud-builder factory shape. */
export function createMapWorld(): MapWorld {
  const group = new THREE.Group();
  group.name = 'MapWorld';

  // Floor (rebuilt per map change)
  let floorMesh: THREE.Mesh | null = null;
  let floorGeo: THREE.PlaneGeometry | null = null;
  let floorTex: THREE.DataTexture | null = null;
  let floorMat: THREE.MeshStandardMaterial | null = null;

  // Walls (rebuilt per map change — InstancedMesh count is fixed at construction)
  let walls: THREE.InstancedMesh | null = null;
  let wallGeo: THREE.BoxGeometry | null = null;

  // Prebuilt wall materials, swapped by style (no geometry rebuild on toggle).
  const solidMat = new THREE.MeshStandardMaterial({
    color: 0x8a90a0,
    roughness: 0.82,
    metalness: 0.05,
    flatShading: true,
    emissive: 0x0b0e14,
    emissiveIntensity: 1.0,
  });
  const glassMat = new THREE.MeshStandardMaterial({
    // Brand purple (#8A2BE2) tint for the translucent walls.
    color: 0x9d4edd,
    roughness: 0.12,
    metalness: 0.0,
    transparent: true,
    opacity: 0.3,
    depthWrite: false,
    side: THREE.DoubleSide,
    emissive: 0x3a1466,
    emissiveIntensity: 0.55,
  });

  // 'none' keeps a valid material assigned (solid) but the mesh is hidden.
  const materialFor = (style: WallStyle) =>
    style === 'translucent' ? glassMat : solidMat;

  const state = { group, wallCount: 0, update, setWallStyle, dispose };

  function disposeFloor() {
    if (floorMesh) group.remove(floorMesh);
    floorGeo?.dispose();
    floorMat?.dispose();
    floorTex?.dispose();
    floorMesh = null;
    floorGeo = null;
    floorMat = null;
    floorTex = null;
  }

  function disposeWalls() {
    if (walls) {
      group.remove(walls);
      walls.dispose();
    }
    wallGeo?.dispose();
    walls = null;
    wallGeo = null;
  }

  function buildFloor(grid: OccupancyGrid) {
    const { width, height, resolution } = grid.info;
    const data = grid.data;
    const buf = new Uint8Array(width * height * 4);

    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const v = data[y * width + x];
        let r: number;
        let g: number;
        let b: number;
        if (v < 0) {
          // unknown — dim slate
          r = 58;
          g = 62;
          b = 70;
        } else if (v > OCC_THRESHOLD) {
          // occupied — dark (mostly hidden under the wall boxes)
          r = 22;
          g = 24;
          b = 30;
        } else {
          // free — light, faintly cooler as confidence drops
          const t = v / 100; // 0 (certain free) .. ~0.5
          r = Math.round(228 - t * 40);
          g = Math.round(232 - t * 30);
          b = Math.round(238 - t * 14);
        }
        // No Y-flip: DataTexture row 0 is the bottom (uv.v = 0) and our Z-up
        // PlaneGeometry has +Y up, so cell (x,y) lines up with the wall built
        // at the same cell. (The 2D canvas flips Y only because canvas Y is
        // inverted.) Floor/walls/robot stay mutually consistent.
        const d = (y * width + x) * 4;
        buf[d] = r;
        buf[d + 1] = g;
        buf[d + 2] = b;
        buf[d + 3] = 255;
      }
    }

    floorTex = new THREE.DataTexture(buf, width, height, THREE.RGBAFormat);
    floorTex.magFilter = THREE.NearestFilter;
    floorTex.minFilter = THREE.NearestFilter;
    floorTex.generateMipmaps = false;
    floorTex.colorSpace = THREE.SRGBColorSpace;
    floorTex.flipY = false;
    floorTex.needsUpdate = true;

    const w = width * resolution;
    const h = height * resolution;
    floorGeo = new THREE.PlaneGeometry(w, h);
    floorMat = new THREE.MeshStandardMaterial({
      map: floorTex,
      roughness: 1,
      metalness: 0,
    });
    floorMesh = new THREE.Mesh(floorGeo, floorMat);
    // Plane is centered on its local origin; the group sits at the map's
    // bottom-left corner, so offset the plane center to (w/2, h/2).
    floorMesh.position.set(w / 2, h / 2, MAP_FLOOR_Z);
    floorMesh.renderOrder = -1;
    group.add(floorMesh);
  }

  function buildWalls(grid: OccupancyGrid, style: WallStyle) {
    const { width: w, height: h, resolution: res } = grid.info;
    const data = grid.data;

    const isOcc = (x: number, y: number) =>
      x >= 0 && y >= 0 && x < w && y < h && data[y * w + x] > OCC_THRESHOLD;

    // Boundary cells only: an occupied cell touching at least one
    // non-occupied 4-neighbor (off-grid counts as non-occupied so the map
    // perimeter renders). This draws the visible shell, not solid interiors —
    // ~10x fewer instances than every occupied cell.
    const cells: number[] = [];
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        if (!isOcc(x, y)) continue;
        const boundary =
          !isOcc(x, y + 1) ||
          !isOcc(x, y - 1) ||
          !isOcc(x - 1, y) ||
          !isOcc(x + 1, y);
        if (boundary) cells.push(x, y);
      }
    }

    let count = cells.length / 2;
    if (count > MAX_WALL_INSTANCES) {
      console.warn(
        `[map-world] wall boundary cells (${count}) exceed cap ${MAX_WALL_INSTANCES}; truncating.`
      );
      count = MAX_WALL_INSTANCES;
    }
    state.wallCount = count;
    if (count === 0) return;

    wallGeo = new THREE.BoxGeometry(res, res, WALL_HEIGHT);
    walls = new THREE.InstancedMesh(wallGeo, materialFor(style), count);

    const m = new THREE.Matrix4();
    const v = new THREE.Vector3();
    const q = new THREE.Quaternion();
    const s = new THREE.Vector3(1, 1, 1);
    for (let i = 0; i < count; i++) {
      const cx = cells[i * 2];
      const cy = cells[i * 2 + 1];
      // Cell center in the group's local frame; box is centered, so put its
      // center at z = WALL_HEIGHT/2 → base sits on the floor (z=0).
      v.set((cx + 0.5) * res, (cy + 0.5) * res, WALL_HEIGHT / 2);
      m.compose(v, q, s);
      walls.setMatrixAt(i, m);
    }
    walls.instanceMatrix.needsUpdate = true;
    walls.visible = style !== 'none';
    walls.computeBoundingSphere();
    group.add(walls);
  }

  function update(grid: OccupancyGrid, style: WallStyle) {
    disposeFloor();
    disposeWalls();

    // Place the group at the map origin (bottom-left corner) in world meters.
    // Applying origin.orientation is general; for normal axis-aligned 2D maps
    // it's identity. All cell geometry is then built in the local frame.
    const o = grid.info.origin;
    group.position.set(o.position.x, o.position.y, 0);
    group.quaternion.set(
      o.orientation.x,
      o.orientation.y,
      o.orientation.z,
      o.orientation.w
    );

    buildFloor(grid);
    buildWalls(grid, style);
  }

  function setWallStyle(style: WallStyle) {
    if (!walls) return;
    walls.visible = style !== 'none';
    walls.material = materialFor(style);
  }

  function dispose() {
    disposeFloor();
    disposeWalls();
    solidMat.dispose();
    glassMat.dispose();
  }

  return state;
}
