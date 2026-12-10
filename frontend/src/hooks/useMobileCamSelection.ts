'use client';

import { useCallback } from 'react';
import { CameraType } from '@/types/CameraType';
import { usePersistedState } from '@/hooks/usePersistedState';

const FRONT_CAMERA: CameraType = 'camera';

/** A mobile viewport slot can show a camera feed or the robot 3D visualizer. */
export type MobileViewportSource = CameraType | 'robot3d';

export default function useMobileCamSelection(): {
  activeSource: MobileViewportSource;
  secondarySource: MobileViewportSource;
  swap: () => void;
  setSecondary: (s: MobileViewportSource) => void;
} {
  // Shared with desktop (`cockpit-side-cam`) so camera choice follows the
  // user across layouts. 'robot3d' must never be written into that key —
  // desktop reads it as a CameraType — so it lives in a mobile-only override.
  const [sideCam, setSideCam] = usePersistedState<CameraType>(
    'cockpit-side-cam',
    'back'
  );
  const [secondaryOverride, setSecondaryOverride] =
    usePersistedState<MobileViewportSource | null>(
      'mobile-secondary-source',
      null
    );
  const [frontIsActive, setFrontIsActive] = usePersistedState<boolean>(
    'mobile-front-is-active',
    true
  );

  const secondary: MobileViewportSource = secondaryOverride ?? sideCam;

  const swap = useCallback(() => {
    setFrontIsActive((v) => !v);
  }, [setFrontIsActive]);

  const setSecondary = useCallback(
    (s: MobileViewportSource) => {
      setSecondaryOverride(s);
      if (s !== 'robot3d') {
        setSideCam(s);
      }
    },
    [setSecondaryOverride, setSideCam]
  );

  return {
    activeSource: frontIsActive ? FRONT_CAMERA : secondary,
    secondarySource: frontIsActive ? secondary : FRONT_CAMERA,
    swap,
    setSecondary,
  };
}
