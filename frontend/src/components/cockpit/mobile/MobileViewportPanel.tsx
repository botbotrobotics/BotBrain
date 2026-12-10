'use client';

import { motion } from 'framer-motion';
import dynamic from 'next/dynamic';
import { ArrowUpDown, Circle, SlidersHorizontal } from 'lucide-react';
import RosCameraImg from '@/components/ros-camera-img';
import ViewerBoundary from '@/components/viewer-boundary';
import { DEFAULT_CAMERA_CONFIGS } from '@/utils/waypointProjection';
import { CameraType, OverlayType } from '@/types/CameraType';
import { MobileViewportSource } from '@/hooks/useMobileCamSelection';
import { CameraViewMode, cameraSideFor } from '@/hooks/cockpit/useCameraViewModes';
import type { NavigationTarget } from '@/contexts/NavigationTargetsContext';
import type { NavPlan } from '@/hooks/ros/useRosNavPlan';
import type { MapPose } from '@/hooks/ros/useMapPose';

const Robot3DViewer = dynamic(
  () => import('@/components/robot-3d-viewer').then((m) => m.Robot3DViewer),
  {
    ssr: false,
    loading: () => (
      <div className="w-full h-full bg-botbot-darkest animate-pulse" />
    ),
  }
);
const DepthCameraView = dynamic(
  () => import('@/components/cockpit/DepthCameraView'),
  {
    ssr: false,
    loading: () => (
      <div className="w-full h-full bg-botbot-darkest animate-pulse" />
    ),
  }
);
const RgbdPointCloudView = dynamic(
  () => import('@/components/cockpit/RgbdPointCloudView'),
  {
    ssr: false,
    loading: () => (
      <div className="w-full h-full bg-botbot-darkest animate-pulse" />
    ),
  }
);

export interface ViewportOverlayState {
  videoOverlay: OverlayType;
  waypointArEnabled: boolean;
  pathArEnabled: boolean;
  navigationTargets: NavigationTarget[];
  navPlan: NavPlan | null;
  smoothedPose: MapPose | null;
}

/**
 * One slot of the mobile FPV stack. Displays a camera feed (2D / depth /
 * point cloud) or the robot 3D visualizer. Three.js views swallow their own
 * gestures (OrbitControls) so they never toggle the cockpit chrome.
 */
export default function MobileViewportPanel({
  source,
  viewMode,
  label,
  isPrimary,
  isTablet,
  onSwap,
  onBodyTap,
  onOpenSettings,
  isRecording,
  overlays,
}: {
  source: MobileViewportSource;
  viewMode: CameraViewMode;
  label: string;
  isPrimary: boolean;
  isTablet: boolean;
  onSwap: () => void;
  onBodyTap: () => void;
  onOpenSettings: () => void;
  isRecording: boolean;
  overlays: ViewportOverlayState;
}) {
  const isThreeJs =
    source === 'robot3d' || (viewMode !== '2d' && cameraSideFor(source) !== null);
  const depthSide = source !== 'robot3d' ? cameraSideFor(source) : null;

  const pillBase = `z-10 flex items-center gap-1.5 rounded-full
    bg-[linear-gradient(135deg,rgba(138,43,226,0.4)_0%,rgba(26,15,41,0.6)_100%)]
    backdrop-blur-md border border-white/20
    text-white font-semibold tracking-wide
    active:scale-95 transition-transform touch-manipulation
    shadow-[0_2px_12px_rgba(130,29,183,0.35),inset_0_1px_0_rgba(255,255,255,0.18)]
    ${isTablet ? 'h-9 text-[13px]' : 'h-7 text-[11px]'}`;

  let content: React.ReactNode;
  if (source === 'robot3d') {
    content = <ViewerBoundary><Robot3DViewer /></ViewerBoundary>;
  } else if (viewMode === 'depth' && depthSide) {
    content = <DepthCameraView side={depthSide} />;
  } else if (viewMode === '3d' && depthSide) {
    content = <ViewerBoundary><RgbdPointCloudView side={depthSide} /></ViewerBoundary>;
  } else {
    const cameraType = source as CameraType;
    content = (
      <RosCameraImg
        key={cameraType}
        cameraType={cameraType}
        cameraConfig={DEFAULT_CAMERA_CONFIGS[cameraType]}
        fit="cover"
        borderless
        hideFullscreenButton
        overlay={overlays.videoOverlay}
        waypointArEnabled={overlays.waypointArEnabled}
        navigationTargets={overlays.navigationTargets}
        pathArEnabled={overlays.pathArEnabled}
        navPlan={overlays.navPlan}
        robotPose={overlays.smoothedPose}
      />
    );
  }

  return (
    <motion.div
      layout
      transition={{ type: 'spring', damping: 26, stiffness: 260 }}
      className="relative overflow-hidden bg-botbot-darkest"
      style={{ flex: isPrimary ? 65 : 35 }}
      onClick={isThreeJs ? undefined : onBodyTap}
    >
      <div
        className="absolute inset-0"
        // OrbitControls needs its drags; don't let them bubble into chrome
        // toggling or browser gestures.
        style={isThreeJs ? { touchAction: 'none' } : undefined}
        onPointerDown={isThreeJs ? (e) => e.stopPropagation() : undefined}
        onClick={isThreeJs ? (e) => e.stopPropagation() : undefined}
      >
        {content}
      </div>

      {/* top gradient for label legibility */}
      <div className="pointer-events-none absolute top-0 left-0 right-0 h-14 bg-gradient-to-b from-botbot-darkest/60 to-transparent" />

      <div className="absolute top-3 left-3 z-10 flex items-center gap-2">
        <button
          onClick={(e) => {
            e.stopPropagation();
            onOpenSettings();
          }}
          className={`${pillBase} ${isTablet ? 'pl-3 pr-2.5' : 'pl-2.5 pr-2'}`}
          aria-label={`${label} view settings`}
        >
          <span>{label}</span>
          <SlidersHorizontal
            className={isTablet ? 'w-4 h-4 opacity-80' : 'w-3 h-3 opacity-80'}
          />
        </button>

        <button
          onClick={(e) => {
            e.stopPropagation();
            onSwap();
          }}
          className={`${pillBase} ${isTablet ? 'w-9 justify-center' : 'w-7 justify-center'}`}
          aria-label={`Swap ${label} size`}
        >
          <ArrowUpDown
            className={isTablet ? 'w-4 h-4 opacity-80' : 'w-3 h-3 opacity-80'}
          />
        </button>
      </div>

      {isRecording && (
        <div className="absolute top-3 right-3 z-10 flex items-center gap-1.5 bg-red-600/70 text-white px-2 py-1 rounded-md">
          <Circle className="w-3 h-3 fill-current animate-pulse" />
          <span className="text-xs font-medium">REC</span>
        </div>
      )}
    </motion.div>
  );
}
