'use client';

import { usePersistedState } from '@/hooks/usePersistedState';
import { OverlayType } from '@/types/CameraType';
import { useNavigationTargets } from '@/contexts/NavigationTargetsContext';
import useSmoothedPose from '@/hooks/ros/useSmoothedPose';
import useRosNavPlan from '@/hooks/ros/useRosNavPlan';

export type CameraViewMode = '2d' | 'depth' | '3d';

/** Maps the widget's cameraType enum to the raw-image side used for depth/3D topics. */
export function cameraSideFor(cameraType: string): 'front' | 'back' | null {
  if (cameraType === 'camera') return 'front';
  if (cameraType === 'back') return 'back';
  return null;
}

/**
 * Cockpit camera display state shared between the desktop cams column and the
 * mobile viewport stack. All persisted keys are the historical `cockpit-*`
 * keys so desktop and mobile stay in sync on the same device.
 */
export default function useCameraViewModes() {
  const [videoOverlay, setVideoOverlay] = usePersistedState<OverlayType>(
    'cockpit-video-overlay',
    'none'
  );
  const [waypointArEnabled, setWaypointArEnabled] = usePersistedState<boolean>(
    'cockpit-waypoint-ar',
    false
  );
  const [pathArEnabled, setPathArEnabled] = usePersistedState<boolean>(
    'cockpit-path-ar',
    false
  );
  const [mainViewMode, setMainViewMode] = usePersistedState<CameraViewMode>(
    'cockpit-main-view-mode',
    '2d'
  );
  const [sideViewMode, setSideViewMode] = usePersistedState<CameraViewMode>(
    'cockpit-side-view-mode',
    '2d'
  );

  const { targets: navigationTargets } = useNavigationTargets();
  const { navPlan } = useRosNavPlan('/plan');
  // Smoothed pose for AR overlays (enabled when either AR feature is active)
  const smoothedPose = useSmoothedPose({
    enabled: waypointArEnabled || pathArEnabled,
  });

  const mainSide = cameraSideFor('camera');
  const sideSide = cameraSideFor('back');

  return {
    videoOverlay,
    setVideoOverlay,
    waypointArEnabled,
    setWaypointArEnabled,
    pathArEnabled,
    setPathArEnabled,
    mainViewMode,
    setMainViewMode,
    sideViewMode,
    setSideViewMode,
    mainSide,
    sideSide,
    navigationTargets,
    navPlan,
    smoothedPose,
  };
}
