'use client';

import { memo, useEffect, useRef, useState } from 'react';
import { BrickWall, Cctv, Eraser, Locate, Map as MapIcon, Maximize2, Minimize2, Radar, ScanEye } from 'lucide-react';
import * as THREE from 'three';
import * as ROSLIB from 'roslib';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js';
import { MTLLoader } from 'three/examples/jsm/loaders/MTLLoader.js';
import { LaserScan } from '@/interfaces/ros/LaserScan';
import URDFLoader, { URDFRobot } from 'urdf-loader';
import useLaserScan from '@/hooks/ros/useLaserScan';
import useJointState from '@/hooks/ros/useJointState';
import useOdometry from '@/hooks/ros/useOdometry';
import useRgbdFrame, { type RgbdFrame } from '@/hooks/ros/useRgbdFrame';
import useOccupancyGrid from '@/hooks/ros/useOccupancyGrid';
import useSmoothedPose from '@/hooks/ros/useSmoothedPose';
import useRosNavPlan from '@/hooks/ros/useRosNavPlan';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useRenderVisibility } from '@/hooks/useRenderVisibility';
import { usePersistedState } from '@/hooks/usePersistedState';
import useElementWidth from '@/hooks/useElementWidth';
import { cn } from '@/utils/cn';
import {
  ViewerToolbar,
  ToolbarButton,
  ToolbarDivider,
  ToolbarOverflowMenu,
  ToolbarMenuItem,
} from '@/components/ui/viewer-toolbar';
import { createRgbdPointCloud, type RgbdPointCloud } from './cockpit/rgbd-point-cloud-builder';
import {
  createLidarPointCloudLayer,
  type LidarPointCloudLayer,
} from './cockpit/lidar-point-cloud-layer';
import useRosPointCloud from '@/hooks/ros/useRosPointCloud';
import type { PointCloud2 } from '@/interfaces/ros/PointCloud2';
import { toTransferableBytes } from '@/utils/ros/binary';
import { FALLBACK_LIDAR_MATRIX } from '@/utils/ros/tf-static';
import { createMapWorld, MAP_FLOOR_Z, type MapWorld, type WallStyle } from './cockpit/map-world-builder';
import { createSceneLighting, type SceneLighting } from './cockpit/scene-lighting';
import {
  createNavPath,
  createGoalMarker,
  createTrajectoryTrail,
  createWaypointRoute,
  type NavPathOverlay,
  type GoalMarkerOverlay,
  type TrajectoryTrailOverlay,
  type WaypointRouteOverlay,
  type Goal,
  type Point2,
} from './cockpit/map-overlays';
import type { OccupancyGrid } from '@/interfaces/ros/OccupancyGrid';

const showAxis = false;

// Below this container width the toolbar drops button labels and shows
// icons only (tooltips carry the text). Sized so the widest toolbar (map
// on: 7 items + expand) never wraps in the expanded (70%) cockpit panel.
const TOOLBAR_NARROW_WIDTH = 560;

// Below this width even the icon-only row crowds the panel; the secondary
// toggles (3D Cameras, Walls, Clear trail) move into an overflow menu.
// Sized above the ~420px half-width cockpit panel on a 13" screen so the
// 50/50 layout always runs the decluttered tier.
const TOOLBAR_COMPACT_WIDTH = 460;

// Robot standing height offset - distance from ground to base when standing
// Based on URDF: thigh (0.213) + calf (0.213) + foot radius (0.022) ≈ 0.448m
// Using a slightly lower value to account for bent legs in normal stance
const ROBOT_STANDING_HEIGHT = 0.35; // meters

// Reference grid. The division count sets the cell size, which centreGridOnRobot
// snaps to so the grid reads as static while it follows the robot.
const GRID_SIZE = 10;
const GRID_DIVISIONS = 20;
/** Height the grid lines sit at, and what the robot is rested on outside map
 *  mode. Slightly below z=0 so the robot's contact patch is never hidden
 *  inside the lines. */
const GRID_Z = -0.01;

// Approximate front/back camera mount positions in the robot's local frame
// (origin = base link, +X forward, +Y left, +Z up). Tuned for Go2-sized
// quadrupeds; refine per robot type if the clouds end up visibly offset.
type CameraMountOffset = { front: THREE.Vector3; back: THREE.Vector3 };
const DEFAULT_CAMERA_MOUNT: CameraMountOffset = {
  front: new THREE.Vector3(0.30, 0, 0.05),
  back: new THREE.Vector3(-0.30, 0, 0.05),
};
const CAMERA_MOUNT_OFFSETS: Record<string, CameraMountOffset> = {
  'Go2-R1': DEFAULT_CAMERA_MOUNT,
  'unitree-go2': DEFAULT_CAMERA_MOUNT,
  // The Go2-W carries the interface and the BotBrain at the same place on the
  // trunk as the Go2, so the payload-relative offsets carry over unchanged.
  'Go2W-R1': DEFAULT_CAMERA_MOUNT,
  'go2w': DEFAULT_CAMERA_MOUNT,
  'unitree-go2w': DEFAULT_CAMERA_MOUNT,
};
function getCameraMountOffset(robotType?: string): CameraMountOffset {
  return (robotType && CAMERA_MOUNT_OFFSETS[robotType]) || DEFAULT_CAMERA_MOUNT;
}

/**
 * Neutral grey for meshes that arrive with no material of their own.
 * Roughly matches the mid-grey the Go2 body meshes declare.
 */
const DEFAULT_MESH_COLOR = 0xb4b4b4;

/**
 * Fixes two ways a loaded mesh ends up rendering white.
 *
 * 1. No material at all (go2w's left/right_wheel.dae were exported from
 *    Blender with no <library_materials>): three.js leaves its default white
 *    MeshPhongMaterial in place. Replaced with a neutral grey.
 *
 * 2. Specular blowout on OBJ meshes. Our .mtl files declare only Kd — no Ks
 *    or Ns — so MTLLoader builds a MeshPhongMaterial and leaves three.js's
 *    default specular (0x111111) and shininess (30). Phong adds specular on
 *    top of diffuse, so a face angled at the directional light clips to white
 *    while faces turned away keep their true color. Zeroing specular removes
 *    the highlight without touching the authored colors.
 *
 * The DAE body meshes are unaffected: they declare `lambert`, which
 * ColladaLoader maps to MeshLambertMaterial — no specular term at all.
 */
function normalizeDefaultMaterials(root: THREE.Object3D): number {
  let fixed = 0;

  root.traverse((node) => {
    const mesh = node as THREE.Mesh;
    if (!mesh.isMesh) return;

    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    const replaced = materials.map((material) => {
      if (!(material instanceof THREE.MeshPhongMaterial)) return material;

      // A mesh whose file declared no material at all: three.js's untouched
      // white default (no name, no texture, pure white).
      const isUntouchedDefault =
        !material.name && !material.map && material.color.getHex() === 0xffffff;

      if (isUntouchedDefault) {
        fixed += 1;
        const next = new THREE.MeshPhongMaterial({
          color: DEFAULT_MESH_COLOR,
          specular: 0x000000,
          side: material.side,
        });
        material.dispose();
        return next;
      }

      // Authored material, but no specular was ever requested — the value is
      // three.js's default, so drop the highlight in place.
      if (material.specular.getHex() === 0x111111) {
        material.specular.setHex(0x000000);
        material.needsUpdate = true;
        fixed += 1;
      }

      return material;
    });

    mesh.material = Array.isArray(mesh.material) ? replaced : replaced[0];
  });

  return fixed;
}

/**
 * Model key used to pick the 3D model.
 *
 * model_slug wins when present: a robot adopted as `go2w` must render as the
 * wheeled Go2 even if its stored `type` still says otherwise. Robots added by
 * hand never carry a slug, so their `type` (now 'Go2W-R1' for the wheeled one)
 * is what decides.
 */
function resolveModelKey(
  type?: string | null,
  modelSlug?: string | null
): string | undefined {
  if (modelSlug === 'go2w') return 'go2w';
  return type ?? undefined;
}

// Rotations that map the shader's output frame (+X right, +Y up, -Z forward)
// to the robot's body frame (+X forward, +Y left, +Z up). Front looks forward
// along robot +X; back is front composed with 180° yaw about Z.
function buildFrontCloudRotation(): THREE.Quaternion {
  const m = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(0, -1, 0), // cloud +X (camera right) → robot -Y
    new THREE.Vector3(0, 0, 1),  // cloud +Y (camera up) → robot +Z
    new THREE.Vector3(-1, 0, 0), // cloud +Z → robot -X (so cloud -Z forward → robot +X)
  );
  return new THREE.Quaternion().setFromRotationMatrix(m);
}
function buildBackCloudRotation(): THREE.Quaternion {
  const m = new THREE.Matrix4().makeBasis(
    new THREE.Vector3(0, 1, 0),  // cloud +X → robot +Y
    new THREE.Vector3(0, 0, 1),  // cloud +Y → robot +Z
    new THREE.Vector3(1, 0, 0),  // cloud +Z → robot +X (so cloud -Z forward → robot -X)
  );
  return new THREE.Quaternion().setFromRotationMatrix(m);
}

function disposeObject3D(root: THREE.Object3D) {
  root.traverse((obj) => {
    const mesh = obj as THREE.Mesh;
    if (!mesh.isMesh) return;
    mesh.geometry?.dispose();
    const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const mat of mats) {
      if (!mat) continue;
      for (const value of Object.values(mat)) {
        if (value instanceof THREE.Texture) value.dispose();
      }
      mat.dispose();
    }
  });
}

const createROS3D = () => {
  return {
    Viewer: class {
      scene: THREE.Scene;
      camera: THREE.PerspectiveCamera;
      renderer: THREE.WebGLRenderer;
      controls: OrbitControls;
      robot: URDFRobot | null = null;
      grid: THREE.GridHelper;
      lidarLayer: LidarPointCloudLayer;
      robotVelocity: { forward: number; turn: number };
      lastUpdateTime: number;
      laserScanWorker: Worker | null;
      laserScanFrameId: number;
      latestLaserScanFrameId: number;
      pointCloudWorker: Worker | null;
      pointCloudFrameId: number;
      latestPointCloudFrameId: number;
      cameraOffset: THREE.Vector3;
      followDistance: number;
      private _followMode = true;
      // Fired on every follow-mode flip (user grabs the canvas, follow-return
      // animation lands) so the React toolbar can mirror the state without polling.
      onFollowModeChange: ((following: boolean) => void) | null = null;
      get followMode(): boolean {
        return this._followMode;
      }
      set followMode(value: boolean) {
        if (this._followMode === value) return;
        this._followMode = value;
        this.onFollowModeChange?.(value);
      }
      cameraReturnTimeout: NodeJS.Timeout | null;
      lastUserInteraction: number;
      returnDelay: number;
      receivingOdometryData: boolean;
      robotType?: string;
      followAnimationActive = false;
      // Set when the robot's pose source flips odom↔map (map toggle): the next
      // applied pose may teleport the robot to the other frame's coordinates.
      // The camera is then shifted by the same delta so the robot stays in view.
      frameJumpPending = false;
      // When set, animate() pauses if the ref's value is false (off-screen / tab hidden).
      visibilityRef: { current: boolean } | null = null;

      // Cams-in-3D state: a group parented to this.robot that holds front/back
      // RGBD point clouds at fixed mount offsets. Visibility is mutually
      // exclusive with the lidar point-cloud layer.
      cameraCloudsGroup: THREE.Group | null = null;
      frontCloudGroup: THREE.Group | null = null;
      backCloudGroup: THREE.Group | null = null;
      frontCloud: RgbdPointCloud | null = null;
      backCloud: RgbdPointCloud | null = null;
      camsIn3DEnabled = false;

      // LIDAR toggle: when off, /scan is unsubscribed upstream and the points
      // object stays hidden. Default matches the persisted default (off).
      lidarEnabled = false;
      // True while the PointCloud2 stream is the active lidar source.
      pointCloudActive = false;
      // Recent robot poses keyed by robot-clock stamp, for transforming lidar
      // clouds with the pose at CAPTURE time rather than arrival time —
      // otherwise fast yaw turns smear the accumulated cloud by the transit
      // latency. Cloud and /odom stamps share the robot's clock.
      poseHistory: Array<{ stamp: number; matrix: THREE.Matrix4 }> = [];

      // Map mode: the floor becomes the occupancy map and walls extrude from
      // occupied cells. When enabled, the robot is driven by its map-frame pose
      // (set via setMapPose) instead of /odom, so LIDAR + camera clouds — which
      // derive from robot.matrixWorld — automatically land in map coordinates.
      mapEnabled = false;
      wallStyle: WallStyle = 'solid';
      mapWorld: MapWorld | null = null;
      sceneLighting: SceneLighting | null = null;
      lastMapSignature: string | null = null;
      mapPose: { x: number; y: number; z: number; theta: number } | null = null;
      // URDF loads are async; only the callback matching the latest generation
      // may touch the scene, so overlapping loads can't leave a stale model.
      private loadGeneration = 0;
      private disposed = false;
      overlaysGroup!: THREE.Group;
      navPath!: NavPathOverlay;
      goalMarker!: GoalMarkerOverlay;
      trail!: TrajectoryTrailOverlay;
      waypointRoute!: WaypointRouteOverlay;

      constructor(options: { container: HTMLElement; width: number; height: number; robotType?: string }) {
        this.robotType = options.robotType;
        // Set up Three.js scene
        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0xf0f0f0);

        // Camera follow settings
        this.cameraOffset = new THREE.Vector3(-1.96, 0, 0.98); // 30% closer than before (-2.8, 0, 1.4)
        // Follow keeps the offset *direction* but scales it to the user's
        // current zoom distance (updated on user interaction / each follow frame).
        this.followDistance = this.cameraOffset.length();
        this.cameraReturnTimeout = null;
        this.lastUserInteraction = 0;
        this.returnDelay = 1500; // Reduced time to return to follow mode
        this.receivingOdometryData = true;

        // Set up camera
        this.camera = new THREE.PerspectiveCamera(
          75,
          options.width / options.height,
          0.1,
          1000
        );
        // Initial position will be set when robot loads
        this.camera.position.set(-1.96, 0, 0.98); // 30% closer than before
        this.camera.up.set(0, 0, 1);
        this.camera.lookAt(0, 0, 0);

        // Set up renderer
        const canvas = document.createElement('canvas');
        canvas.style.width = '100%';
        canvas.style.height = '100%';
        options.container.appendChild(canvas);

        this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
        this.renderer.setSize(options.width, options.height);
        this.renderer.setPixelRatio(window.devicePixelRatio);

        // Set up controls for camera
        this.controls = new OrbitControls(this.camera, canvas);
        this.controls.enableDamping = true;
        this.controls.dampingFactor = 0.05;
        this.controls.screenSpacePanning = false;
        this.controls.minDistance = 0.8; // Allow closer zooming
        this.controls.maxDistance = 15; // Allow farther zooming
        this.controls.maxPolarAngle = Math.PI / 1.5; // Prevent going below ground
        this.controls.enableZoom = true;
        this.controls.zoomSpeed = 1.0;
        this.controls.rotateSpeed = 1.0;
        this.controls.panSpeed = 0.8;

        this.controls.mouseButtons = {
          LEFT: THREE.MOUSE.ROTATE,
          MIDDLE: THREE.MOUSE.PAN,
          RIGHT: THREE.MOUSE.PAN,
        };
        this.controls.target.set(0, 0, 0);

        // Set up camera return on user interaction
        this.controls.addEventListener('start', () => {
          this.handleUserInteraction();
        });

        // Listen for zoom changes to ensure LIDAR visibility
        this.controls.addEventListener('change', () => {
          this.updateLidarVisibility();
          // While the user drives the camera (not following / animating),
          // remember their zoom so follow re-engages at the same distance.
          if (!this.followMode && !this.followAnimationActive) {
            this.captureFollowDistance();
          }
        });

        this.controls.update();

        // No robot connected yet → defer the first load until a type is known
        // (the type-change effect requests it); loading a default here would
        // race the real robot's load and could leave a stale model on screen.
        if (this.robotType) this.loadURDFRobotModel(this.robotType);

        // LIDAR point-cloud layer: accumulating ring buffer with GPU-side
        // height-gradient coloring and age fading. Fed by the PointCloud2
        // worker (3D lidar) or the laser-scan worker (2D /scan fallback).
        this.lidarLayer = createLidarPointCloudLayer();
        this.lidarLayer.points.visible = false;
        this.scene.add(this.lidarLayer.points);

        if (showAxis) {
          const lidarAxesHelper = new THREE.AxesHelper(5);
          this.lidarLayer.points.add(lidarAxesHelper);
        }

        // Add grid — neutral grays that recede under the colored lidar cloud
        this.grid = new THREE.GridHelper(GRID_SIZE, GRID_DIVISIONS, 0x9ca3af, 0xd4d4d8);
        this.grid.position.z = GRID_Z;

        // Set proper grid orientation (keep it fixed to world coordinates)
        // Don't rotate grid to match robot orientation
        this.grid.rotation.set(Math.PI / 2, 0, 0);

        if (showAxis) {
          const gridAxesHelper = new THREE.AxesHelper(10);
          this.grid.add(gridAxesHelper);
        }

        this.scene.add(this.grid);

        // The viewer's only light rig. Map mode does not add light on top of
        // it -- it only turns on fog, shadows, and the key light's aim.
        this.sceneLighting = createSceneLighting(this.scene);

        // Map overlays: nav path, goal marker, driven trail, waypoint route.
        // All live in one group toggled with map mode.
        this.overlaysGroup = new THREE.Group();
        this.overlaysGroup.name = 'MapOverlays';
        this.overlaysGroup.visible = false;
        this.navPath = createNavPath();
        this.goalMarker = createGoalMarker();
        this.trail = createTrajectoryTrail();
        this.waypointRoute = createWaypointRoute();
        this.overlaysGroup.add(
          this.navPath.object,
          this.goalMarker.object,
          this.trail.object,
          this.waypointRoute.object
        );
        this.navPath.setResolution(options.width, options.height);
        this.scene.add(this.overlaysGroup);

        // Initialize robot velocity
        this.robotVelocity = { forward: 0, turn: 0 };
        this.lastUpdateTime = Date.now();

        // Spawn laser-scan worker (2D /scan fallback for robots without a 3D
        // lidar). decayMs:1 in updateLidarPoints makes it a per-frame decoder;
        // accumulation and fading live in the layer now.
        this.laserScanWorker = new Worker(
          new URL('../workers/laser-scan.worker.ts', import.meta.url)
        );
        this.laserScanFrameId = 0;
        this.latestLaserScanFrameId = 0;
        this.laserScanWorker.onmessage = (e: MessageEvent<{ id: number; positions: Float32Array; colors: Float32Array }>) => {
          const { id, positions } = e.data;
          // Drop stale results (worker may have been queued behind a newer scan)
          if (id < this.latestLaserScanFrameId) return;
          this.latestLaserScanFrameId = id;
          // lidarEnabled check: a late result must not repopulate the layer
          // after the toggle cleared it
          if (!this.lidarEnabled) return;
          this.lidarLayer.ingest(positions, positions.length / 3);
          this.updateLidarVisibility();
        };

        // Spawn PointCloud2 worker (BotBrain 3D lidar decode + world transform)
        this.pointCloudWorker = new Worker(
          new URL('../workers/pointcloud.worker.ts', import.meta.url)
        );
        this.pointCloudFrameId = 0;
        this.latestPointCloudFrameId = 0;
        this.pointCloudWorker.onmessage = (e: MessageEvent<{ id: number; count: number; positions: Float32Array }>) => {
          const { id, count, positions } = e.data;
          if (id < this.latestPointCloudFrameId) return;
          this.latestPointCloudFrameId = id;
          if (!this.lidarEnabled || count <= 0) return;
          this.lidarLayer.ingest(positions, count);
          this.updateLidarVisibility();
        };

        // Start animation
        this.animate();
      }

      handleUserInteraction() {
        this.lastUserInteraction = Date.now();
        this.followMode = false;
        this.followAnimationActive = false;

        // Ensure LIDAR points remain visible during user interaction
        this.updateLidarVisibility();

        // Clear any existing timeout
        if (this.cameraReturnTimeout) {
          clearTimeout(this.cameraReturnTimeout);
          this.cameraReturnTimeout = null;
        }
      }

      returnToFollowMode() {
        if (this.cameraReturnTimeout) {
          clearTimeout(this.cameraReturnTimeout);
          this.cameraReturnTimeout = null;
        }
        this.camera.up.set(0, 0, 1);
        this.followMode = false;
        this.followAnimationActive = true;
      }

      // After a map toggle, the first pose from the new source (odom or map
      // frame) can land the robot far from where it was — with follow off the
      // camera would keep looking at the old spot and the robot "disappears".
      // Shift the camera and its target by the robot's delta so the framing
      // is preserved. Follow mode re-centers on its own.
      compensateFrameJump(prevX: number, prevY: number) {
        if (!this.frameJumpPending || !this.robot) return;
        this.frameJumpPending = false;
        if (this.followMode || this.followAnimationActive) return;
        const dx = this.robot.position.x - prevX;
        const dy = this.robot.position.y - prevY;
        if (dx * dx + dy * dy < 0.01) return;
        this.camera.position.x += dx;
        this.camera.position.y += dy;
        this.controls.target.x += dx;
        this.controls.target.y += dy;
        this.controls.update();
      }

      // Clamp + store the camera's current distance to its target as the
      // follow distance, so follow mode preserves the user's zoom level.
      captureFollowDistance() {
        const d = this.camera.position.distanceTo(this.controls.target);
        if (Number.isFinite(d) && d > 0) {
          this.followDistance = Math.max(
            this.controls.minDistance,
            Math.min(this.controls.maxDistance, d)
          );
        }
      }

      // The follow offset: fixed direction (behind + above the robot) scaled to
      // the current zoom distance, so zooming in/out is respected.
      scaledOffset(): THREE.Vector3 {
        return this.cameraOffset
          .clone()
          .normalize()
          .multiplyScalar(this.followDistance);
      }

      // Compute the follow-mode camera target position based on the robot's
      // current pose (yaw only). Returns null if the robot isn't loaded.
      computeFollowTarget(): { position: THREE.Vector3; robotPosition: THREE.Vector3 } | null {
        if (!this.robot) return null;
        const robotPosition = new THREE.Vector3();
        const robotRotation = new THREE.Quaternion();
        const robotScale = new THREE.Vector3();
        this.robot.matrixWorld.decompose(robotPosition, robotRotation, robotScale);

        const euler = new THREE.Euler(0, 0, 0, 'XYZ');
        euler.setFromQuaternion(robotRotation, 'XYZ');
        euler.x = 0;
        euler.y = 0;
        const yawRotation = new THREE.Quaternion().setFromEuler(euler);

        const offset = this.scaledOffset().applyQuaternion(yawRotation);
        return { position: robotPosition.clone().add(offset), robotPosition };
      }

      updateCameraPosition() {
        if (!this.robot || !this.followMode) return;

        // Get robot's world position and rotation
        const robotPosition = new THREE.Vector3();
        const robotRotation = new THREE.Quaternion();
        const robotScale = new THREE.Vector3();

        this.robot.matrixWorld.decompose(
          robotPosition,
          robotRotation,
          robotScale
        );

        // Preserve the user's current zoom: the distance from the camera to the
        // point it's looking at becomes the follow distance. (Stable in steady
        // follow; picks up wheel-zoom that happens during follow.)
        this.captureFollowDistance();

        // Create a rotation matrix that only considers rotation around the Z axis (yaw)
        // This keeps the camera at a constant height and distance
        const yawRotation = new THREE.Quaternion();
        const euler = new THREE.Euler(0, 0, 0, 'XYZ');
        euler.setFromQuaternion(robotRotation, 'XYZ');
        euler.x = 0; // Remove roll
        euler.y = 0; // Remove pitch
        yawRotation.setFromEuler(euler);

        // Apply only yaw rotation to the zoom-scaled offset
        const offsetRotated = this.scaledOffset();
        offsetRotated.applyQuaternion(yawRotation);

        // Set camera position and target
        this.camera.position.copy(robotPosition).add(offsetRotated);
        this.controls.target.copy(robotPosition);

        // Update controls
        this.controls.update();
      }

      // World Z of the robot's lowest *mesh* point, in its current posture and
      // orientation. Only THREE.Mesh nodes (the URDF visuals) are considered —
      // this naturally excludes the LIDAR + RGBD camera clouds, which are
      // THREE.Points and extend metres past the body.
      /**
       * World-space Z of the robot's lowest point.
       *
       * Done in two passes because neither half works alone. Transforming the
       * 8 corners of a mesh's local bounding box is cheap, but for a ROTATED
       * mesh the transformed box is bigger than the geometry inside it, so the
       * result sits below the true surface -- on the Go2-W's wheels (86 mm
       * radius) a 45-degree spin puts a corner 122 mm from the axle, and the
       * robot gets lifted 3.5 cm clear of the floor. Worse, the wheel joints
       * are continuous, so the error breathes as the robot drives.
       *
       * Scanning every vertex instead would be exact but costs ~180k points a
       * frame on this model. So: the cheap bound is a genuine LOWER bound, and
       * that is what makes the shortlist sound -- any mesh whose bound is above
       * the best exact value found so far cannot possibly reach lower, so it
       * can be skipped outright. In practice only the one or two wheels closest
       * to the ground are ever measured exactly.
       */
      computeRobotMinZ(): number | null {
        if (!this.robot) return null;
        this.robot.updateMatrixWorld(true);
        const v = new THREE.Vector3();

        const candidates: { mesh: THREE.Mesh; bound: number }[] = [];
        this.robot.traverse((obj) => {
          const mesh = obj as THREE.Mesh;
          if (!mesh.isMesh || !mesh.geometry) return;
          let bb = mesh.geometry.boundingBox;
          if (!bb) {
            mesh.geometry.computeBoundingBox();
            bb = mesh.geometry.boundingBox;
          }
          if (!bb) return;
          let bound = Infinity;
          for (let i = 0; i < 8; i++) {
            v.set(
              i & 1 ? bb.max.x : bb.min.x,
              i & 2 ? bb.max.y : bb.min.y,
              i & 4 ? bb.max.z : bb.min.z
            ).applyMatrix4(mesh.matrixWorld);
            if (v.z < bound) bound = v.z;
          }
          if (Number.isFinite(bound)) candidates.push({ mesh, bound });
        });
        if (candidates.length === 0) return null;

        // Cheapest bound first, so the exact pass establishes a tight cutoff
        // immediately and the rest of the list falls away on the first compare.
        candidates.sort((a, b) => a.bound - b.bound);

        let minZ = Infinity;
        for (const c of candidates) {
          if (c.bound >= minZ) break;
          const exact = this.meshMinZ(c.mesh, v);
          if (exact !== null && exact < minZ) minZ = exact;
        }
        return Number.isFinite(minZ) ? minZ : null;
      }

      /** Exact world-space min Z of one mesh, by transforming its vertices. */
      private meshMinZ(mesh: THREE.Mesh, v: THREE.Vector3): number | null {
        const pos = mesh.geometry.getAttribute('position') as
          | THREE.BufferAttribute
          | undefined;
        if (!pos) return null;
        const m = mesh.matrixWorld;
        let min = Infinity;
        for (let i = 0; i < pos.count; i++) {
          v.fromBufferAttribute(pos, i).applyMatrix4(m);
          if (v.z < min) min = v.z;
        }
        return Number.isFinite(min) ? min : null;
      }

      // Rest the robot on whichever floor is on screen, for whatever
      // posture/orientation it currently has. Called every frame so a robot that
      // lies down or sits settles onto the floor instead of floating. Z is owned
      // entirely here — the pose effects only set X/Y and rotation.
      //
      // Both floors are drawn just below z=0, so grounding to 0 left the robot
      // hovering over them (1 cm on the grid, 6 mm on the map).
      groundToFloor() {
        if (!this.robot) return;
        const minZ = this.computeRobotMinZ();
        if (minZ === null) return;
        const floorZ = this.mapEnabled ? MAP_FLOOR_Z : GRID_Z;
        const lift = minZ - floorZ;
        if (Math.abs(lift) < 1e-4) return; // already grounded
        this.robot.position.z -= lift;
        this.robot.updateMatrixWorld(true);
      }

      // Slide the reference grid under the robot instead of leaving it pinned to
      // the world origin. Odometry accumulates without bound -- this unit was
      // 433 m out -- so a fixed 10 m grid is simply not there any more, and the
      // robot floats with no ground reference at all.
      //
      // Snapping to the cell size is what keeps it from looking like the floor
      // is sliding: every line still falls on the same world coordinate it
      // always did, so the grid reads as infinite and static while the robot
      // moves across it. Moving the robot instead would be wrong -- its world
      // coordinates have to stay truthful to line up with the map's walls.
      centreGridOnRobot() {
        if (!this.robot || !this.grid) return;
        const cell = GRID_SIZE / GRID_DIVISIONS;
        this.grid.position.x = Math.round(this.robot.position.x / cell) * cell;
        this.grid.position.y = Math.round(this.robot.position.y / cell) * cell;
      }

      setObjectsRotation() {}

      createRobotModel() {
        const robot = new THREE.Group();

        // Base
        const baseGeometry = new THREE.BoxGeometry(0.6, 0.2, 0.4);
        const baseMaterial = new THREE.MeshPhongMaterial({ color: 0x8a2be2 });
        const base = new THREE.Mesh(baseGeometry, baseMaterial);
        robot.add(base);

        // Top
        const topGeometry = new THREE.BoxGeometry(0.3, 0.1, 0.3);
        const topMaterial = new THREE.MeshPhongMaterial({ color: 0xb388ff });
        const top = new THREE.Mesh(topGeometry, topMaterial);
        top.position.y = 0.15;
        robot.add(top);

        // LIDAR mount
        const sensorGeometry = new THREE.CylinderGeometry(0.05, 0.05, 0.1, 8);
        const sensorMaterial = new THREE.MeshPhongMaterial({ color: 0x666666 });
        const sensor = new THREE.Mesh(sensorGeometry, sensorMaterial);
        sensor.position.y = 0.25;
        robot.add(sensor);

        return robot;
      }

      loadURDFRobotModel(robotType?: string) {
        const loader = new URDFLoader();

        const robotModel = robotType || this.robotType;
        if (!robotModel) return;
        const generation = ++this.loadGeneration;
        // Keep type-derived state current on runtime robot switches (the
        // camera mount offsets key off robotType).
        this.robotType = robotModel;
        let baseURL = '/robot-models/go2/';
        let urdfFile = 'go2_description.urdf'; // default
        
        // Map robot types to model paths
        if (robotModel === 'Tita-R1' || robotModel === 'direct-drive-tita') {
          baseURL = '/robot-models/r1/';
          urdfFile = 'R1.urdf';
        } else if (
          robotModel === 'Go2W-R1' ||
          robotModel === 'go2w' ||
          robotModel === 'unitree-go2w'
        ) {
          baseURL = '/robot-models/go2w/';
          urdfFile = 'robot.urdf';
        } else if (robotModel === 'Go2-R1' || robotModel === 'unitree-go2') {
          baseURL = '/robot-models/go2/';
          urdfFile = 'go2_description.urdf';
        } else if (robotModel === 'G1-R1' || robotModel === 'unitree-g1') {
          baseURL = '/robot-models/g1/';
          urdfFile = 'robot.urdf';
        }

        // Set the base path for mesh loading
        loader.packages = {
          '': baseURL, // Empty string acts as the default package path
        };

        // Add specific package mapping for G1 robot
        if (robotModel === 'G1-R1' || robotModel === 'unitree-g1') {
          loader.packages = {
            'g1_pkg': '/robot-models/g1', // Map g1_pkg to the g1 directory
          };
        }

        // urdf-loader's default mesh loader only handles STL/DAE, but the Go2,
        // Go2-W, G1 and R1 meshes are partly OBJ+MTL, so route those through
        // OBJLoader/MTLLoader (each .obj has a same-named .mtl next to it).
        loader.loadMeshCb = (path, manager, done) => {
          // Strip the white default / unrequested specular as each mesh lands
          // (URDF meshes load asynchronously, so a single pass after
          // loader.load would race them).
          const finish = (obj: THREE.Object3D, err?: Error) => {
            if (obj) normalizeDefaultMaterials(obj);
            done(obj, err);
          };

          if (!/\.obj$/i.test(path)) {
            loader.defaultMeshLoader(path, manager, finish);
            return;
          }
          const loadObj = (materials: MTLLoader.MaterialCreator | null) => {
            const objLoader = new OBJLoader(manager);
            if (materials) {
              materials.preload();
              objLoader.setMaterials(materials);
            }
            objLoader.load(
              path,
              (obj) => finish(obj),
              undefined,
              (err) => finish(null as unknown as THREE.Object3D, err as Error)
            );
          };
          new MTLLoader(manager).load(
            path.replace(/\.obj$/i, '.mtl'),
            loadObj,
            undefined,
            () => loadObj(null) // missing .mtl → load untextured
          );
        };

        console.log(
          'Loading URDF model from',
          baseURL + urdfFile
        );

        loader.load(
          baseURL + urdfFile,
          (robotModel) => {
            // A newer load was requested (or the viewer is gone) while this one
            // was in flight — it must never reach the scene.
            if (generation !== this.loadGeneration || this.disposed) {
              disposeObject3D(robotModel);
              return;
            }

            if (showAxis) {
              const axesHelper = new THREE.AxesHelper(1);
              robotModel.add(axesHelper);
            }

            this.setRobotModel(robotModel);
          },
          undefined,
          (error) => {
            if (generation !== this.loadGeneration || this.disposed) return;
            console.error('Error loading URDF:', error);
          }
        );
      }

      // The single place where the displayed model changes: removes and
      // disposes the previous robot right before adding the new one, so a
      // swap can never leave two models (or the old one) in the scene.
      private setRobotModel(robotModel: URDFRobot) {
        // Detach the shared RGBD cloud points first — they live under the old
        // robot's CameraCloudsGroup and must survive its disposal.
        if (this.frontCloud) this.frontCloudGroup?.remove(this.frontCloud.points);
        if (this.backCloud) this.backCloudGroup?.remove(this.backCloud.points);
        if (this.cameraCloudsGroup) {
          this.cameraCloudsGroup.parent?.remove(this.cameraCloudsGroup);
          this.cameraCloudsGroup = null;
          this.frontCloudGroup = null;
          this.backCloudGroup = null;
        }
        if (this.robot) {
          this.scene.remove(this.robot);
          disposeObject3D(this.robot);
        }

        robotModel.name = 'URDF Robot';
        this.robot = robotModel;

        // Initial z; groundToFloor() refines it from the model's meshes
        // once they're loaded, and every frame thereafter.
        this.robot.position.set(0, 0, ROBOT_STANDING_HEIGHT);
        this.robot.rotation.set(0, 0, 0);
        this.robot.updateMatrixWorld(true);

        this.scene.add(this.robot);

        this.attachCameraCloudsToRobot();

        // Rest the model on the floor for its loaded posture.
        this.groundToFloor();

        // Initialize camera position based on robot position
        this.updateCameraPosition();

        this.renderer.render(this.scene, this.camera);
      }

      attachCameraCloudsToRobot() {
        if (!this.robot) return;
        const mounts = getCameraMountOffset(this.robotType);

        const group = new THREE.Group();
        group.name = 'CameraCloudsGroup';
        group.visible = this.camsIn3DEnabled;
        this.robot.add(group);
        this.cameraCloudsGroup = group;

        const front = new THREE.Group();
        front.name = 'FrontCloudGroup';
        front.position.copy(mounts.front);
        front.quaternion.copy(buildFrontCloudRotation());
        group.add(front);
        this.frontCloudGroup = front;

        const back = new THREE.Group();
        back.name = 'BackCloudGroup';
        back.position.copy(mounts.back);
        back.quaternion.copy(buildBackCloudRotation());
        group.add(back);
        this.backCloudGroup = back;

        // Reattach existing points objects (survives URDF reload on robot-type change)
        if (this.frontCloud) front.add(this.frontCloud.points);
        if (this.backCloud) back.add(this.backCloud.points);
      }

      setCamsIn3DEnabled(enabled: boolean) {
        this.camsIn3DEnabled = enabled;
        if (this.cameraCloudsGroup) this.cameraCloudsGroup.visible = enabled;
        this.updateLidarVisibility();
      }

      // Single source of truth for lidar visibility: on when the toggle is on
      // and the camera clouds aren't shown (mutually exclusive with cams-in-3D).
      updateLidarVisibility() {
        if (!this.lidarLayer) return;
        this.lidarLayer.points.visible = this.lidarEnabled && !this.camsIn3DEnabled;
      }

      setLidarEnabled(enabled: boolean) {
        this.lidarEnabled = enabled;
        this.updateLidarVisibility();
        if (!enabled) {
          this.clearLidarCloud();
        }
      }

      // Drop all accumulated points and any in-flight worker results. Needed
      // whenever the world frame changes under the trail (map mode toggle,
      // robot switch) — an accumulated cloud would smear across frames.
      clearLidarCloud() {
        this.laserScanWorker?.postMessage({ command: 'reset' });
        // Consume an id on each stream: the onmessage guards drop id < latest,
        // so results already in flight (id ≤ the old frameId) become strictly
        // stale, while the next post (++frameId) still passes.
        this.latestLaserScanFrameId = ++this.laserScanFrameId;
        this.latestPointCloudFrameId = ++this.pointCloudFrameId;
        this.lidarLayer?.clear();
        // Recorded poses belong to the previous world frame.
        this.poseHistory.length = 0;
      }

      // True while a 3D PointCloud2 source feeds the layer. Gates the 2D
      // /scan path so flat scan rings never mix into the accumulated 3D cloud.
      setPointCloudActive(active: boolean) {
        if (this.pointCloudActive === active) return;
        this.pointCloudActive = active;
        // The data shape changes (2D ↔ 3D) — never blend the two.
        this.clearLidarCloud();
      }

      // ─────────────────────────── Map mode ───────────────────────────

      setMapEnabled(enabled: boolean) {
        this.mapEnabled = enabled;
        // The world frame flips odom↔map with the robot pose source — an
        // accumulated lidar trail would smear across the two frames.
        this.clearLidarCloud();
        this.frameJumpPending = true;
        if (this.grid) this.grid.visible = !enabled;
        if (this.mapWorld) this.mapWorld.group.visible = enabled;
        this.overlaysGroup.visible = enabled;

        if (enabled && this.mapPose) this.applyMapPose();
      }

      setWallStyle(style: WallStyle) {
        this.wallStyle = style;
        this.mapWorld?.setWallStyle(style);
      }

      private mapSignature(grid: OccupancyGrid): string {
        const { info, data } = grid;
        const t = info.map_load_time;
        const mid = (data.length / 2) | 0;
        return [
          t ? `${t.sec}.${t.nanosec}` : 'na',
          `${info.width}x${info.height}@${info.resolution}`,
          `${info.origin?.position?.x},${info.origin?.position?.y}`,
          `${data.length}|${data[0]}|${data[mid]}|${data[data.length - 1]}`,
        ].join('|');
      }

      setMapData(grid: OccupancyGrid) {
        if (!grid?.info || !grid.data) return;
        const sig = this.mapSignature(grid);
        if (sig === this.lastMapSignature) return; // unchanged → no rebuild
        this.lastMapSignature = sig;

        if (!this.mapWorld) {
          this.mapWorld = createMapWorld();
          this.scene.add(this.mapWorld.group);
        }
        this.mapWorld.update(grid, this.wallStyle);
        this.mapWorld.group.visible = this.mapEnabled;

      }

      setMapPose(pose: { x: number; y: number; z: number; theta: number } | null) {
        const prev = this.mapPose;
        this.mapPose = pose;
        if (!pose) return;
        // A localization correction teleports the world under the accumulated
        // voxels — drop them instead of leaving a ghost shell at the old pose.
        if (prev) {
          const dx = pose.x - prev.x;
          const dy = pose.y - prev.y;
          let dTheta = Math.abs(pose.theta - prev.theta);
          if (dTheta > Math.PI) dTheta = 2 * Math.PI - dTheta;
          if (dx * dx + dy * dy > 0.25 || dTheta > 0.5) {
            this.clearLidarCloud();
          }
        }
        this.applyMapPose();
        // Map mode only: the trail is hidden with the overlays group outside it,
        // so accumulating there would just grow a buffer nobody can see.
        if (this.mapEnabled) this.trail.push(pose.x, pose.y);
      }

      private applyMapPose() {
        if (!this.robot || !this.mapPose) return;
        const p = this.mapPose;
        const prevX = this.robot.position.x;
        const prevY = this.robot.position.y;
        // Only X/Y + yaw here; Z is owned by groundToFloor() (per frame).
        this.robot.position.x = p.x;
        this.robot.position.y = p.y;
        this.robot.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), p.theta);
        this.robot.updateMatrixWorld(true);
        this.compensateFrameJump(prevX, prevY);
        // Disable manual-velocity integration; map pose owns the transform.
        this.receivingOdometryData = true;
        if (this.followMode) this.updateCameraPosition();
      }

      updateNavPath(points: Point2[]) {
        this.navPath.update(points);
      }

      setGoal(goal: Goal | null) {
        this.goalMarker.setGoal(goal);
      }

      setWaypoints(points: Point2[], currentIndex = -1) {
        this.waypointRoute.setRoute(points, currentIndex);
      }

      resetTrail() {
        this.trail.reset();
      }

      updateRgbdFrame(side: 'front' | 'back', frame: RgbdFrame) {
        if (side === 'front') {
          if (!this.frontCloud) {
            this.frontCloud = createRgbdPointCloud();
            if (this.frontCloudGroup) this.frontCloudGroup.add(this.frontCloud.points);
          }
          this.frontCloud.updateFrame(frame);
        } else {
          if (!this.backCloud) {
            this.backCloud = createRgbdPointCloud();
            if (this.backCloudGroup) this.backCloudGroup.add(this.backCloud.points);
          }
          this.backCloud.updateFrame(frame);
        }
      }

      updateLidarPoints(scan: LaserScan) {
        // Gates the /scan hook path
        if (!this.lidarEnabled) return;
        // A 3D pointcloud source owns the layer — drop flat 2D scans.
        if (this.pointCloudActive) return;
        // Need a loaded robot for the world transform and an active worker
        if (!this.robot || !this.laserScanWorker) return;

        // Compose robot world matrix from current transform
        this.robot.updateMatrixWorld(true);
        const m = this.robot.matrixWorld.elements; // Float32Array length 16, column-major

        const id = ++this.laserScanFrameId;
        this.laserScanWorker.postMessage({
          id,
          scan: {
            ranges: scan.ranges,
            intensities: scan.intensities,
            angle_min: scan.angle_min,
            angle_increment: scan.angle_increment,
            range_min: scan.range_min,
            range_max: scan.range_max,
          },
          robotMatrix: Array.from(m),
          lidarZ: 0.16,
          // History always evicts: the worker acts as a per-frame decoder and
          // the point-cloud layer owns accumulation + fading.
          decayMs: 1,
          timestamp: Date.now(),
        });
      }

      // Record the currently applied robot world matrix under a robot-clock
      // stamp (called on each /odom message; in map mode the matrix reflects
      // the map pose, which is what lidar transforms need there too).
      recordPoseSnapshot(stampSec: number) {
        if (!this.robot || !Number.isFinite(stampSec)) return;
        const last = this.poseHistory[this.poseHistory.length - 1];
        if (last && stampSec <= last.stamp) {
          // A large backward jump means the robot clock reset (sim reset,
          // reboot) — restart history instead of rejecting all future stamps.
          if (last.stamp - stampSec > 5) {
            this.poseHistory.length = 0;
          } else {
            return; // duplicates/out-of-order
          }
        }
        this.robot.updateMatrixWorld(true);
        this.poseHistory.push({
          stamp: stampSec,
          matrix: this.robot.matrixWorld.clone(),
        });
        if (this.poseHistory.length > 100) this.poseHistory.shift();
      }

      // Nearest recorded pose to a robot-clock stamp, or null when nothing is
      // within tolerance (different clock domain, empty history) — callers
      // fall back to the live matrix.
      robotMatrixAt(stampSec: number): THREE.Matrix4 | null {
        if (!Number.isFinite(stampSec)) return null;
        let best: THREE.Matrix4 | null = null;
        let bestDt = Infinity;
        // History is stamp-ascending; walk back until entries only get older.
        for (let i = this.poseHistory.length - 1; i >= 0; i--) {
          const entry = this.poseHistory[i];
          const dt = Math.abs(entry.stamp - stampSec);
          if (dt < bestDt) {
            bestDt = dt;
            best = entry.matrix;
          } else if (entry.stamp < stampSec) {
            break;
          }
        }
        return bestDt <= 0.5 ? best : null;
      }

      updatePointCloud(msg: PointCloud2, lidarToBase: number[] | null) {
        // Gates the useRosPointCloud hook path (BotBrain 3D lidar)
        if (!this.lidarEnabled) return;
        if (!this.robot || !this.pointCloudWorker) return;

        this.robot.updateMatrixWorld(true);
        // Transform with the pose at capture time when the clocks line up —
        // the cloud is ~100-250ms old on arrival and using the live pose
        // smears the accumulated cloud during fast turns.
        const stamp = msg.header?.stamp;
        const stampSec = stamp ? stamp.sec + (stamp.nanosec ?? 0) * 1e-9 : NaN;
        const captureMatrix = this.robotMatrixAt(stampSec) ?? this.robot.matrixWorld;

        // CBOR message data is a view into a buffer shared with the topic
        // cache — toTransferableBytes copies it so the transfer can't detach
        // cached state (base64 strings pass through and decode in the worker).
        const payload = toTransferableBytes(msg.data);
        const transfer: Transferable[] =
          typeof payload === 'string' ? [] : [payload.buffer];

        this.pointCloudWorker.postMessage(
          {
            id: ++this.pointCloudFrameId,
            data: payload,
            fields: msg.fields,
            pointStep: msg.point_step,
            width: msg.width,
            height: msg.height,
            isBigendian: msg.is_bigendian,
            robotMatrix: Array.from(captureMatrix.elements),
            lidarToBase: lidarToBase ?? FALLBACK_LIDAR_MATRIX,
          },
          transfer
        );
      }

      animate = () => {
        if (this.disposed) return;
        requestAnimationFrame(this.animate);

        // Skip all GPU/CPU work when viewer is off-screen or tab is hidden.
        if (this.visibilityRef && !this.visibilityRef.current) {
          this.lastUpdateTime = Date.now();
          return;
        }

        // Update robot position based on velocity - ONLY when no odometry data is available
        // This allows for manually controlled movement when not receiving odometry
        const currentTime = Date.now();
        const deltaTime = (currentTime - this.lastUpdateTime) / 1000; // Convert to seconds
        this.lastUpdateTime = currentTime;

        // Only apply manual velocity updates if we're not receiving odometry data
        // This prevents conflicting position updates
        if (!this.receivingOdometryData && this.robot && (this.robotVelocity.forward !== 0 || this.robotVelocity.turn !== 0)) {
          // Move robot forward/backward
          const moveSpeed = 5; // Units per second
          const turnSpeed = 4; // Radians per second

          // Update position
          const forwardDistance =
            this.robotVelocity.forward * moveSpeed * deltaTime;
          this.robot.position.x +=
            Math.sin(this.robot.rotation.y) * forwardDistance;
          this.robot.position.z +=
            Math.cos(this.robot.rotation.y) * forwardDistance;

          // Ensure robot stays at proper height above ground
          if (this.robot.position.z < ROBOT_STANDING_HEIGHT) {
            this.robot.position.z = ROBOT_STANDING_HEIGHT;
          }

          // Update rotation
          this.robot.rotation.y +=
            this.robotVelocity.turn * turnSpeed * deltaTime;

          // Update matrix world to ensure all transformations are applied
          this.robot.updateMatrixWorld(true);
        }

        // Rest the robot on the floor for its current posture/orientation. Owns
        // the robot's Z every frame, so lying/sitting settles onto the floor
        // instead of floating at standing height.
        if (this.robot) {
          this.groundToFloor();
          this.centreGridOnRobot();
        }

        // Drive camera animations: return-to-follow > follow.
        if (this.followAnimationActive) {
          const target = this.computeFollowTarget();
          if (!target) {
            this.followAnimationActive = false;
          } else {
            const posDelta = target.position.clone().sub(this.camera.position);
            const tgtDelta = target.robotPosition.clone().sub(this.controls.target);
            if (posDelta.length() < 0.01 && tgtDelta.length() < 0.01) {
              this.camera.position.copy(target.position);
              this.controls.target.copy(target.robotPosition);
              this.followAnimationActive = false;
              this.followMode = true;
            } else {
              this.camera.position.add(posDelta.multiplyScalar(0.12));
              this.controls.target.add(tgtDelta.multiplyScalar(0.12));
            }
          }
        } else if (this.followMode) {
          this.updateCameraPosition();
        }

        this.updateLidarVisibility();
        // Advance the lidar fade clock (absolute time base — fades stay
        // truthful across visibility-gated pauses).
        this.lidarLayer.tick();

        // Pulse the goal marker while in map mode.
        if (this.mapEnabled) this.goalMarker.tick(currentTime);

        this.controls.update();
        this.renderer.render(this.scene, this.camera);
      };

      setSize(width: number, height: number) {
        this.camera.aspect = width / height;
        this.camera.updateProjectionMatrix();
        this.renderer.setSize(width, height);
        // Keep the fat-line nav path width pixel-accurate after a resize.
        this.navPath?.setResolution(width, height);
      }

      updateRobotMovement(forward: number, turn: number) {
        this.robotVelocity = { forward, turn };
      }

      dispose() {
        this.disposed = true; // stops the rAF loop and voids in-flight URDF loads
        this.loadGeneration++;
        if (this.robot) {
          this.scene.remove(this.robot);
          disposeObject3D(this.robot);
          this.robot = null;
        }
        this.controls.dispose();
        this.renderer.dispose();
        this.frontCloud?.dispose();
        this.backCloud?.dispose();
        this.frontCloud = null;
        this.backCloud = null;
        this.mapWorld?.dispose();
        this.mapWorld = null;
        this.sceneLighting?.dispose();
        this.sceneLighting = null;
        this.navPath?.dispose();
        this.goalMarker?.dispose();
        this.trail?.dispose();
        this.waypointRoute?.dispose();
        if (this.laserScanWorker) {
          this.laserScanWorker.terminate();
          this.laserScanWorker = null;
        }
        if (this.pointCloudWorker) {
          this.pointCloudWorker.terminate();
          this.pointCloudWorker = null;
        }
        this.lidarLayer?.dispose();
        const canvas = this.renderer.domElement;
        if (canvas.parentNode) {
          canvas.parentNode.removeChild(canvas);
        }
      }
    },
  };
};

const ros3d = createROS3D();

export const Robot3DViewer = memo(function Robot3DViewer({
  canvasInitialHeight,
  isExpanded,
  onToggleExpand,
}: {
  canvasInitialHeight?: number;
  isExpanded?: boolean;
  onToggleExpand?: () => void;
}) {
  const parentContainerRef = useRef<HTMLDivElement>(null);
  const containerRef = useRef<HTMLDivElement>(null);
  const viewerRef = useRef<any>(null);
  // Last robot type we asked the viewer to load (null = no load requested yet).
  const requestedRobotTypeRef = useRef<string | null>(null);
  const [camsIn3D, setCamsIn3D] = usePersistedState('robot-3d-cams-in-3d', false);
  const [mapEnabled, setMapEnabledState] = usePersistedState('robot-3d-map-mode', false);
  const [wallStyle, setWallStyleState] = usePersistedState<WallStyle>(
    'robot-3d-wall-style',
    'solid'
  );
  const [lidarEnabled, setLidarEnabledState] = usePersistedState(
    'robot-3d-lidar-enabled',
    false
  );
  const [isFollowing, setIsFollowing] = useState(true);
  const containerWidth = useElementWidth(parentContainerRef);
  const isNarrow = containerWidth > 0 && containerWidth < TOOLBAR_NARROW_WIDTH;
  const isCompact = containerWidth > 0 && containerWidth < TOOLBAR_COMPACT_WIDTH;
  // BotBrain 3D lidar (PointCloud2). Messages bypass React state and go
  // straight to the viewer's decode worker.
  const { hasPointCloud } = useRosPointCloud({
    enabled: lidarEnabled,
    onCloud: (msg, lidarToBase) =>
      viewerRef.current?.updatePointCloud(msg, lidarToBase),
  });
  // 2D /scan fallback for robots without a pointcloud topic. Subscription
  // torn down while the toggle is off — /scan floods otherwise.
  const laserScan = useLaserScan({ enabled: lidarEnabled && !hasPointCloud });
  const jointState = useJointState();
  const odometry = useOdometry();
  const { connection } = useRobotConnection();
  const { setElement: setVisibilityEl, isVisibleRef } = useRenderVisibility();
  const frontFrame = useRgbdFrame(connection.online && camsIn3D ? 'front' : null);
  const backFrame = useRgbdFrame(connection.online && camsIn3D ? 'back' : null);

  // Map-mode data (subscribed only while map mode is on).
  const { occupancyGrid } = useOccupancyGrid({
    enabled: connection.online && mapEnabled,
    throttleMs: 1000,
  });
  // Drives the robot in BOTH modes. Grid mode used to read /odom directly,
  // which is the robot's own dead-reckoning: switching modes then teleported
  // the model by however much localisation had corrected since (measured at
  // 15 cm on this unit). One source, no jump. useMapPose falls back to /odom
  // on its own when /map_odom never publishes, so an unmapped robot still moves.
  const mapPose = useSmoothedPose({
    enabled: connection.online,
  });
  const { navPlan } = useRosNavPlan('/plan');
  const [goal, setGoalState] = useState<Goal | null>(null);
  const [waypoints, setWaypointsState] = useState<Point2[]>([]);

  // Initialize viewer once on mount
  useEffect(() => {
    if (!containerRef.current || !parentContainerRef.current) return;

    const width = containerRef.current.clientWidth;
    const height = canvasInitialHeight ?? containerRef.current.clientHeight;

    // Capture robot type at mount time; may be undefined (no robot connected
    // yet) — the viewer then waits for the type-change effect instead of
    // loading a default model that would race the real one.
    const robotType = resolveModelKey(
      connection.connectedRobot?.type,
      connection.connectedRobot?.model_slug
    );
    requestedRobotTypeRef.current = robotType ?? null;

    // Create viewer
    const viewer = new ros3d.Viewer({
      container: containerRef.current,
      width: width,
      height: height,
      robotType: robotType,
    });

    viewerRef.current = viewer;

    viewer.onFollowModeChange = setIsFollowing;
    setIsFollowing(viewer.followMode);

    // Handle window resize
    const handleResize = () => {
      if (containerRef.current && parentContainerRef.current && viewer) {
        const newWidth = containerRef.current.clientWidth;
        const newHeight =
          canvasInitialHeight ?? parentContainerRef.current.clientHeight;
        viewer.setSize(newWidth, newHeight);
      }
    };

    window.addEventListener('resize', handleResize);

    return () => {
      if (viewerRef.current) viewerRef.current.onFollowModeChange = null;
      viewerRef.current?.dispose();
      window.removeEventListener('resize', handleResize);
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []); // Empty deps - only run once on mount

  // Attach visibility observer; viewer reads the ref directly inside its rAF loop.
  useEffect(() => {
    setVisibilityEl(parentContainerRef.current);
    if (viewerRef.current) viewerRef.current.visibilityRef = isVisibleRef;
    return () => setVisibilityEl(null);
  }, [setVisibilityEl, isVisibleRef]);

  // Handle robot type changes (for when user switches to a different robot).
  // Also triggers the first load when the viewer mounted before any robot was
  // connected. Old-model removal happens inside the viewer's load callback,
  // guarded by a generation token, so rapid switches can't leave a stale model.
  useEffect(() => {
    const viewer = viewerRef.current;
    if (!viewer) return;

    const newType = resolveModelKey(
      connection.connectedRobot?.type,
      connection.connectedRobot?.model_slug
    );
    if (!newType || newType === requestedRobotTypeRef.current) return;

    console.log('Robot type changed, reloading URDF:', newType);
    requestedRobotTypeRef.current = newType;
    viewer.loadURDFRobotModel(newType);
    // Different robot → different world; drop the accumulated cloud.
    viewer.clearLidarCloud();
  }, [connection.connectedRobot?.type, connection.connectedRobot?.model_slug]);

  // Resize the canvas whenever the container width changes (ResizeObserver
  // driven), not just on window resize — the cockpit's expand/restore width
  // swap animates the panel without any window event.
  useEffect(() => {
    if (!viewerRef.current || containerWidth <= 0) return;
    const height = canvasInitialHeight ?? parentContainerRef.current?.clientHeight ?? 0;
    if (height > 0) viewerRef.current.setSize(containerWidth, height);
  }, [containerWidth, canvasInitialHeight]);

  // laserScan hook
  useEffect(() => {
    if (viewerRef.current && laserScan) {
      viewerRef.current.updateLidarPoints(laserScan);
    }
  }, [laserScan]);

  // Route the layer to the active data shape: while a 3D source is live, the
  // 2D /scan path is gated off and the accumulated cloud is cleared on every
  // handoff.
  useEffect(() => {
    viewerRef.current?.setPointCloudActive(hasPointCloud);
  }, [hasPointCloud]);

  // Same-type robot switches keep the viewer mounted but change worlds —
  // drop the old robot's accumulated trail.
  useEffect(() => {
    viewerRef.current?.clearLidarCloud();
  }, [connection.connectedRobot?.id]);

  // Cams-in-3D toggle → viewer flag
  useEffect(() => {
    viewerRef.current?.setCamsIn3DEnabled(camsIn3D);
  }, [camsIn3D]);

  // LIDAR toggle → viewer flag
  useEffect(() => {
    viewerRef.current?.setLidarEnabled(lidarEnabled);
  }, [lidarEnabled]);

  // Map mode toggle + wall style → viewer
  useEffect(() => {
    viewerRef.current?.setMapEnabled(mapEnabled);
  }, [mapEnabled]);
  useEffect(() => {
    viewerRef.current?.setWallStyle(wallStyle);
  }, [wallStyle]);

  // Occupancy grid → floor + walls (signature-gated rebuild inside the viewer)
  useEffect(() => {
    if (occupancyGrid) viewerRef.current?.setMapData(occupancyGrid);
  }, [occupancyGrid]);

  // Map-frame pose → robot transform (and trail) while in map mode
  useEffect(() => {
    viewerRef.current?.setMapPose(mapPose ?? null);
  }, [mapPose]);

  // Planned path (/plan) → glowing nav-path overlay
  useEffect(() => {
    const points: Point2[] = (navPlan?.poses ?? []).map((p) => ({
      x: p.pose.position.x,
      y: p.pose.position.y,
    }));
    viewerRef.current?.updateNavPath(points);
  }, [navPlan]);

  // Active navigation goal (last /goal_pose) → goal marker overlay
  useEffect(() => {
    viewerRef.current?.setGoal(goal);
  }, [goal]);

  // Waypoint route → numbered markers overlay
  useEffect(() => {
    viewerRef.current?.setWaypoints(waypoints, -1);
  }, [waypoints]);

  // Subscribe to /goal_pose for the goal marker (only while map mode is on).
  useEffect(() => {
    if (!connection.ros || !connection.online || !mapEnabled) {
      setGoalState(null);
      return;
    }
    const topic = new ROSLIB.Topic({
      ros: connection.ros,
      name: '/goal_pose',
      messageType: 'geometry_msgs/PoseStamped',
    });
    const handle = (msg: any) => {
      const pose = msg?.pose;
      if (!pose?.position || !pose?.orientation) return;
      const q = pose.orientation;
      const theta = Math.atan2(
        2 * (q.w * q.z + q.x * q.y),
        1 - 2 * (q.y * q.y + q.z * q.z)
      );
      setGoalState({ x: pose.position.x, y: pose.position.y, theta });
    };
    topic.subscribe(handle);
    return () => topic.unsubscribe();
  }, [connection.ros, connection.online, mapEnabled]);

  // Subscribe to /cancel_goal to clear the goal marker when navigation is
  // cancelled from ANY client. Mirrors the /goal_pose set-via-topic pattern.
  useEffect(() => {
    if (!connection.ros || !connection.online || !mapEnabled) {
      return;
    }
    const topic = new ROSLIB.Topic({
      ros: connection.ros,
      name: '/cancel_goal',
      messageType: 'std_msgs/Bool',
    });
    const handle = (msg: any) => {
      if (msg?.data === true) setGoalState(null);
    };
    topic.subscribe(handle);
    return () => topic.unsubscribe();
  }, [connection.ros, connection.online, mapEnabled]);

  // Subscribe to /waypoints (geometry_msgs/PoseArray) for the route overlay.
  // Degrades to nothing if the robot doesn't publish this topic.
  useEffect(() => {
    if (!connection.ros || !connection.online || !mapEnabled) {
      setWaypointsState([]);
      return;
    }
    const topic = new ROSLIB.Topic({
      ros: connection.ros,
      name: '/waypoints',
      messageType: 'geometry_msgs/PoseArray',
    });
    const handle = (msg: any) => {
      const poses = msg?.poses;
      if (!Array.isArray(poses)) return;
      setWaypointsState(
        poses
          .filter((p: any) => p?.position)
          .map((p: any) => ({ x: p.position.x, y: p.position.y }))
      );
    };
    topic.subscribe(handle);
    return () => topic.unsubscribe();
  }, [connection.ros, connection.online, mapEnabled]);

  // RGBD frames → viewer clouds
  useEffect(() => {
    if (viewerRef.current && frontFrame) {
      viewerRef.current.updateRgbdFrame('front', frontFrame);
    }
  }, [frontFrame]);
  useEffect(() => {
    if (viewerRef.current && backFrame) {
      viewerRef.current.updateRgbdFrame('back', backFrame);
    }
  }, [backFrame]);

  // rigging hook
  useEffect(() => {
    if (viewerRef.current && viewerRef.current.robot && jointState) {
      jointState.name.forEach((jointName, index) => {
        const jointValue = jointState?.position[index];
        // Acessa a junta pelo nome; verifique se os nomes do URDF coincidem com os do tópico
        const joint = viewerRef.current.robot.joints?.[jointName];

        if (joint && typeof joint.setJointValue === 'function') {
          joint.setJointValue(jointValue);
        }
      });
      // Opcional: atualiza a árvore de transformações se necessário
      viewerRef.current.robot.updateMatrixWorld(true);
      // Re-ground for the new posture immediately (also done every frame in the
      // render loop, but this avoids a one-frame lag on posture changes).
      viewerRef.current.groundToFloor();
    }
  }, [jointState]);

  // position & rotation hook
  useEffect(() => {
    if (viewerRef.current && viewerRef.current.robot && odometry) {
      const odomStampSec = odometry.header?.stamp
        ? odometry.header.stamp.sec + (odometry.header.stamp.nanosec ?? 0) * 1e-9
        : NaN;
      // The map-frame pose owns the transform whenever it exists, in either
      // mode — /odom must never fight it. It only gets a turn while no map
      // pose has arrived at all (useMapPose's own /odom fallback fills that
      // gap within its timeout).
      if (viewerRef.current.mapPose) return;
      const { position, orientation } = odometry.pose.pose;

      // Ensure we're receiving valid odometry data
      const hasValidPosition = position && 
        typeof position.x === 'number' && 
        typeof position.y === 'number' && 
        typeof position.z === 'number' &&
        !isNaN(position.x) && !isNaN(position.y) && !isNaN(position.z);
      
      const hasValidOrientation = orientation && 
        typeof orientation.x === 'number' && 
        typeof orientation.y === 'number' && 
        typeof orientation.z === 'number' && 
        typeof orientation.w === 'number' &&
        !isNaN(orientation.x) && !isNaN(orientation.y) && !isNaN(orientation.z) && !isNaN(orientation.w);
      
      if (hasValidPosition && hasValidOrientation) {
        // Set flag to indicate we're receiving valid odometry data
        viewerRef.current.receivingOdometryData = true;

        const prevX = viewerRef.current.robot.position.x;
        const prevY = viewerRef.current.robot.position.y;

        // Update robot X/Y from odometry. Z is owned by groundToFloor() (per
        // frame) so the robot rests on the floor in any posture rather than
        // floating at a fixed height.
        viewerRef.current.robot.position.x = position.x;
        viewerRef.current.robot.position.y = position.y;

        const quaternion = new THREE.Quaternion(
          orientation.x,
          orientation.y,
          orientation.z,
          orientation.w
        );
        const euler = new THREE.Euler().setFromQuaternion(quaternion, 'XYZ');
        viewerRef.current.robot.rotation.set(euler.x, euler.y, euler.z);

        // Force update matrix world to ensure all transformations are applied
        viewerRef.current.robot.updateMatrixWorld(true);

        // First odom after leaving map mode may jump frames — keep the robot framed.
        viewerRef.current.compensateFrameJump(prevX, prevY);

        // Pair this stamp with the just-applied pose for lidar time alignment
        viewerRef.current.recordPoseSnapshot(odomStampSec);

        // Make the camera follow if in follow mode
        if (viewerRef.current.followMode) {
          viewerRef.current.updateCameraPosition();
        }
        
        // Log odometry data for debugging (can be removed once confirmed working)
        if (Math.random() < 0.01) { // Reduced logging frequency
          console.debug('Applied odometry data:', {
            position: `x: ${position.x.toFixed(2)}, y: ${position.y.toFixed(2)}, z: ${viewerRef.current.robot.position.z.toFixed(2)}`,
            euler: `x: ${euler.x.toFixed(2)}, y: ${euler.y.toFixed(2)}, z: ${euler.z.toFixed(2)}`
          });
        }
      } else {
        // Set flag to indicate we're not receiving valid odometry data
        if (viewerRef.current) {
          viewerRef.current.receivingOdometryData = false;
        }
        console.warn('Received invalid odometry data:', odometry.pose.pose);
      }
    } else if (viewerRef.current) {
      // If we're not receiving any odometry data, set the flag to false
      viewerRef.current.receivingOdometryData = false;
    }
  }, [odometry]);

  // Add method to update robot movement
  const updateRobotMovement = (forward: number, turn: number) => {
    if (viewerRef.current) {
      viewerRef.current.updateRobotMovement(forward, turn);
    }
  };

  // Expose updateRobotMovement to parent components
  useEffect(() => {
    const viewer = viewerRef.current;
    if (viewer) {
      // @ts-ignore - Add updateRobotMovement to window for parent components
      window.updateRobotMovement = updateRobotMovement;
    }
    return () => {
      // @ts-ignore - Clean up
      delete window.updateRobotMovement;
    };
  }, [updateRobotMovement]); // Added updateRobotMovement to dependencies

  const wallLabel =
    wallStyle === 'solid' ? 'Solid' : wallStyle === 'translucent' ? 'Glass' : 'None';

  return (
    <div
      className="relative w-full h-full bg-white dark:bg-botbot-darker"
      ref={parentContainerRef}
    >
      <div
        ref={containerRef}
        className="w-full overflow-hidden rounded-lg border-[1px] border-gray-200 dark:border-black"
      />

      <ViewerToolbar
        icon={<ScanEye className="w-3.5 h-3.5" />}
        label="3D View"
        narrow={isNarrow}
      >
        <ToolbarButton
          active={isFollowing}
          iconOnly={isNarrow}
          label="Follow"
          title={
            isFollowing
              ? 'Camera is following the robot'
              : 'Return camera to follow the robot'
          }
          onClick={() => viewerRef.current?.returnToFollowMode()}
        >
          <Locate className="w-3.5 h-3.5" />
        </ToolbarButton>
        <ToolbarButton
          active={lidarEnabled}
          iconOnly={isNarrow}
          label="LIDAR"
          title={
            lidarEnabled
              ? 'Hide LIDAR points and stop the scan stream'
              : 'Show LIDAR points'
          }
          onClick={() => setLidarEnabledState((v) => !v)}
        >
          <Radar className="w-3.5 h-3.5" />
        </ToolbarButton>
        {!isCompact && (
          <ToolbarButton
            active={camsIn3D}
            iconOnly={isNarrow}
            label="3D Cameras"
            title={camsIn3D ? 'Hide camera point clouds' : 'Show front + back cameras in 3D'}
            onClick={() => setCamsIn3D((v) => !v)}
          >
            <Cctv className="w-3.5 h-3.5" />
          </ToolbarButton>
        )}
        <ToolbarButton
          active={mapEnabled}
          iconOnly={isNarrow}
          label="Map"
          title={mapEnabled ? 'Hide the map world' : 'Build the floor + walls from the live map'}
          onClick={() => setMapEnabledState((v) => !v)}
        >
          <MapIcon className="w-3.5 h-3.5" />
        </ToolbarButton>
        {!isCompact && mapEnabled && (
          <ToolbarButton
            iconOnly={isNarrow}
            label={`Walls: ${wallLabel}`}
            title={`Walls: ${wallLabel} — click to change`}
            onClick={() =>
              setWallStyleState((s) =>
                s === 'solid' ? 'translucent' : s === 'translucent' ? 'none' : 'solid'
              )
            }
          >
            <span className="relative inline-flex">
              <BrickWall className="w-3.5 h-3.5" />
              {wallStyle !== 'none' && (
                <span
                  className={cn(
                    'absolute -top-1 -right-1 w-1.5 h-1.5 rounded-full',
                    wallStyle === 'solid'
                      ? 'bg-primary dark:bg-botbot-purple'
                      : 'border border-primary dark:border-botbot-purple'
                  )}
                />
              )}
            </span>
          </ToolbarButton>
        )}
        {!isCompact && mapEnabled && (
          <ToolbarButton
            iconOnly={isNarrow}
            label="Clear trail"
            title="Clear the driven trail"
            onClick={() => viewerRef.current?.resetTrail()}
          >
            <Eraser className="w-3.5 h-3.5" />
          </ToolbarButton>
        )}
        {isCompact && (
          <ToolbarOverflowMenu title="More 3D tools">
            <ToolbarMenuItem
              active={camsIn3D}
              closeOnSelect={false}
              label="3D Cameras"
              title={camsIn3D ? 'Hide camera point clouds' : 'Show front + back cameras in 3D'}
              icon={<Cctv className="w-3.5 h-3.5" />}
              onSelect={() => setCamsIn3D((v) => !v)}
            />
            {mapEnabled && (
              <ToolbarMenuItem
                closeOnSelect={false}
                label={`Walls: ${wallLabel}`}
                title={`Walls: ${wallLabel} — click to change`}
                icon={<BrickWall className="w-3.5 h-3.5" />}
                onSelect={() =>
                  setWallStyleState((s) =>
                    s === 'solid' ? 'translucent' : s === 'translucent' ? 'none' : 'solid'
                  )
                }
              />
            )}
            {mapEnabled && (
              <ToolbarMenuItem
                label="Clear trail"
                title="Clear the driven trail"
                icon={<Eraser className="w-3.5 h-3.5" />}
                onSelect={() => viewerRef.current?.resetTrail()}
              />
            )}
          </ToolbarOverflowMenu>
        )}
        {onToggleExpand && (
          <>
            <ToolbarDivider />
            <ToolbarButton
              iconOnly
              label={isExpanded ? 'Restore' : 'Expand'}
              title={isExpanded ? 'Restore split view' : 'Expand this panel'}
              onClick={onToggleExpand}
            >
              {isExpanded ? (
                <Minimize2 className="w-3.5 h-3.5" />
              ) : (
                <Maximize2 className="w-3.5 h-3.5" />
              )}
            </ToolbarButton>
          </>
        )}
      </ViewerToolbar>
    </div>
  );
});
