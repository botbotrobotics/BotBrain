import * as THREE from 'three';
import type { RgbdFrame } from '@/hooks/ros/useRgbdFrame';

const NEAR_M = 0.2;
const FAR_M = 6.0;

/** Vertex shader: unproject each depth pixel to a 3D point in Three's world
 *  convention (+X right, +Y up, -Z forward). */
const VERT_SHADER = /* glsl */ `
  precision highp float;
  uniform sampler2D depthTex;
  uniform vec2 imgSize;
  uniform float fx, fy, cx, cy;
  uniform float nearClip, farClip;
  attribute vec2 pixelCoord;
  varying vec2 vUv;
  varying float vValid;
  void main() {
    vec2 uv = vec2(pixelCoord.x / imgSize.x, pixelCoord.y / imgSize.y);
    float z = texture2D(depthTex, uv).r;
    vValid = (z >= nearClip && z <= farClip) ? 1.0 : 0.0;
    if (vValid < 0.5) {
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
      gl_PointSize = 0.0;
      vUv = uv;
      return;
    }
    float x = (pixelCoord.x - cx) * z / fx;
    float y = -((pixelCoord.y - cy) * z / fy);
    vec4 worldPos = vec4(x, y, -z, 1.0);
    gl_Position = projectionMatrix * modelViewMatrix * worldPos;
    gl_PointSize = clamp(6.0 / z, 2.0, 8.0);
    vUv = uv;
  }
`;

const FRAG_SHADER = /* glsl */ `
  precision highp float;
  uniform sampler2D colorTex;
  varying vec2 vUv;
  varying float vValid;
  void main() {
    if (vValid < 0.5) discard;
    gl_FragColor = vec4(texture2D(colorTex, vUv).rgb, 1.0);
  }
`;

export interface RgbdPointCloud {
  /** Add this to whatever Group/Scene you want. */
  points: THREE.Points;
  /** Replace depth + color textures and intrinsics with the new frame. Lazily
   *  builds the geometry on first frame, and rebuilds it if the frame size
   *  changes. Cheap on the steady-state path (no allocations). */
  updateFrame(frame: RgbdFrame): void;
  /** Tear down geometry, material, textures. */
  dispose(): void;
}

/** Builds a self-contained THREE.Points object that renders an RGBD frame as
 *  an unprojected point cloud in Three's world convention. Reusable across
 *  scenes — no scene/camera/controls dependency. */
export function createRgbdPointCloud(): RgbdPointCloud {
  const geometry = new THREE.BufferGeometry();
  geometry.boundingSphere = new THREE.Sphere(new THREE.Vector3(0, 0, -FAR_M / 2), FAR_M);

  const material = new THREE.ShaderMaterial({
    uniforms: {
      depthTex: { value: null },
      colorTex: { value: null },
      imgSize: { value: new THREE.Vector2(1, 1) },
      fx: { value: 1 },
      fy: { value: 1 },
      cx: { value: 0.5 },
      cy: { value: 0.5 },
      nearClip: { value: NEAR_M },
      farClip: { value: FAR_M },
    },
    vertexShader: VERT_SHADER,
    fragmentShader: FRAG_SHADER,
    transparent: false,
    depthTest: true,
  });

  const points = new THREE.Points(geometry, material);
  points.frustumCulled = false;

  let depthTex: THREE.DataTexture | null = null;
  let colorTex: THREE.Texture | null = null;
  let depthBuf: Float32Array | null = null;
  let geomW = 0;
  let geomH = 0;

  function ensureGeometry(w: number, h: number) {
    if (geomW === w && geomH === h) return;
    const coords = new Float32Array(w * h * 2);
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const i = (y * w + x) * 2;
        coords[i] = x;
        coords[i + 1] = y;
      }
    }
    geometry.setAttribute('pixelCoord', new THREE.BufferAttribute(coords, 2));
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(w * h * 3), 3));
    material.uniforms.imgSize.value.set(w, h);
    geomW = w;
    geomH = h;
  }

  function updateFrame(frame: RgbdFrame) {
    ensureGeometry(frame.width, frame.height);
    const pixels = frame.width * frame.height;

    if (!depthBuf || depthBuf.length !== pixels) {
      depthBuf = new Float32Array(pixels);
    }
    const src = frame.depthMm;
    for (let i = 0; i < pixels; i++) {
      depthBuf[i] = src[i] * 0.001;
    }

    if (!depthTex || depthTex.image.width !== frame.width || depthTex.image.height !== frame.height) {
      depthTex?.dispose();
      depthTex = new THREE.DataTexture(depthBuf, frame.width, frame.height, THREE.RedFormat, THREE.FloatType);
      depthTex.magFilter = THREE.NearestFilter;
      depthTex.minFilter = THREE.NearestFilter;
      material.uniforms.depthTex.value = depthTex;
    } else {
      depthTex.image.data = depthBuf;
    }
    depthTex.needsUpdate = true;

    if (!colorTex) {
      colorTex = new THREE.Texture(frame.color as unknown as HTMLImageElement);
      colorTex.magFilter = THREE.LinearFilter;
      colorTex.minFilter = THREE.LinearFilter;
      material.uniforms.colorTex.value = colorTex;
    } else {
      colorTex.image = frame.color as unknown as HTMLImageElement;
    }
    colorTex.needsUpdate = true;

    material.uniforms.fx.value = frame.intrinsics.fx;
    material.uniforms.fy.value = frame.intrinsics.fy;
    material.uniforms.cx.value = frame.intrinsics.cx;
    material.uniforms.cy.value = frame.intrinsics.cy;
  }

  function dispose() {
    geometry.dispose();
    material.dispose();
    depthTex?.dispose();
    colorTex?.dispose();
    depthTex = null;
    colorTex = null;
    depthBuf = null;
  }

  return { points, updateFrame, dispose };
}
