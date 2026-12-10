'use client';

import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RotateCcw, Video } from 'lucide-react';
import useRgbdFrame from '@/hooks/ros/useRgbdFrame';
import { useRenderVisibility } from '@/hooks/useRenderVisibility';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import type { CameraIntrinsics } from '@/hooks/ros/useCameraInfo';
import { createRgbdPointCloud, type RgbdPointCloud } from './rgbd-point-cloud-builder';

interface RgbdPointCloudViewProps {
  side: 'front' | 'back';
  offlineMsg?: string;
}

export default function RgbdPointCloudView({ side, offlineMsg }: RgbdPointCloudViewProps) {
  const wrapperRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);
  const cloudRef = useRef<RgbdPointCloud | null>(null);
  const rafRef = useRef<number | null>(null);
  const lastFramedIdRef = useRef(0);

  const { connection } = useRobotConnection();
  const { setElement, isVisibleRef } = useRenderVisibility();
  const frame = useRgbdFrame(connection.online ? side : null);

  useEffect(() => {
    const canvas = canvasRef.current;
    const wrapper = wrapperRef.current;
    if (!canvas || !wrapper) return;

    setElement(wrapper);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0a0a0a);

    const camera = new THREE.PerspectiveCamera(60, 1, 0.01, 50);
    camera.up.set(0, 1, 0);
    camera.position.set(0, 0, 0);

    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));

    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(0, 0, -1.5);
    controls.minDistance = 0.05;
    controls.maxDistance = 20;
    controls.maxPolarAngle = Math.PI;
    controls.update();

    const cloud = createRgbdPointCloud();
    scene.add(cloud.points);

    sceneRef.current = scene;
    cameraRef.current = camera;
    rendererRef.current = renderer;
    controlsRef.current = controls;
    cloudRef.current = cloud;

    const resize = () => {
      const { clientWidth, clientHeight } = wrapper;
      if (!clientWidth || !clientHeight) return;
      renderer.setSize(clientWidth, clientHeight, false);
      camera.aspect = clientWidth / clientHeight;
      camera.updateProjectionMatrix();
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(wrapper);

    const animate = () => {
      rafRef.current = requestAnimationFrame(animate);
      if (!isVisibleRef.current) return;
      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    return () => {
      if (rafRef.current !== null) cancelAnimationFrame(rafRef.current);
      ro.disconnect();
      controls.dispose();
      cloud.dispose();
      renderer.dispose();
      sceneRef.current = null;
      cloudRef.current = null;
    };
  }, [setElement, isVisibleRef]);

  useEffect(() => {
    if (!frame || !cloudRef.current) return;
    cloudRef.current.updateFrame(frame);

    if (lastFramedIdRef.current === 0) {
      lastFramedIdRef.current = frame.frameId;
      applyInitialFraming(frame.intrinsics);
    }
  }, [frame]);

  useEffect(() => {
    lastFramedIdRef.current = 0;
  }, [side]);

  function applyInitialFraming(k: CameraIntrinsics) {
    const cam = cameraRef.current;
    const ctrl = controlsRef.current;
    if (!cam || !ctrl) return;
    const vfovRad = 2 * Math.atan(k.height / (2 * k.fy));
    cam.fov = (vfovRad * 180) / Math.PI;
    cam.position.set(0, 0, 0);
    cam.rotation.set(0, 0, 0);
    ctrl.target.set(0, 0, -1.5);
    cam.updateProjectionMatrix();
    ctrl.update();
  }

  const resetView = () => {
    if (frame) applyInitialFraming(frame.intrinsics);
  };

  const showPlaceholder = !connection.online || !frame;

  return (
    <div ref={wrapperRef} className="relative w-full h-full bg-black rounded-md overflow-hidden">
      <canvas ref={canvasRef} className="w-full h-full block" />
      {showPlaceholder && (
        <div className="absolute inset-0 flex items-center justify-center text-gray-400 pointer-events-none">
          <div className="flex flex-col items-center">
            <Video className="w-12 h-12 mb-2" />
            <p className="text-sm">
              {offlineMsg || (!connection.online ? 'Robot offline' : 'Waiting for frames…')}
            </p>
          </div>
        </div>
      )}
      {!showPlaceholder && (
        <button
          onClick={resetView}
          className="absolute bottom-3 right-3 p-1.5 rounded-md bg-white/90 dark:bg-gray-800/90 text-gray-700 dark:text-white border border-gray-300 dark:border-gray-700 shadow-sm hover:bg-white dark:hover:bg-gray-700 transition-colors"
          aria-label="Reset view"
          title="Reset view"
        >
          <RotateCcw className="w-3.5 h-3.5" />
        </button>
      )}
    </div>
  );
}
