'use client';

import { useState } from 'react';
import { motion } from 'framer-motion';
import { CameraViewMode, cameraSideFor } from '@/hooks/cockpit/useCameraViewModes';
import type useCameraViewModes from '@/hooks/cockpit/useCameraViewModes';
import { MobileViewportSource } from '@/hooks/useMobileCamSelection';
import type useMobileCamSelection from '@/hooks/useMobileCamSelection';
import MobileViewportPanel from './MobileViewportPanel';
import MobileCameraSettingsCard from './MobileCameraSettingsCard';
import { getSheetCollapsedHeight } from './MobileBottomSheet';

const SOURCE_LABELS: Record<string, string> = {
  camera: 'Front',
  back: 'Back',
  yolo: 'YOLO',
  robot3d: 'Robot 3D',
};

export type CamSelection = ReturnType<typeof useMobileCamSelection>;
export type CameraViewModesState = ReturnType<typeof useCameraViewModes>;

// View mode follows the source, mirroring desktop: front camera keeps the
// main-view-mode key, side cameras share the side-view-mode key, and sources
// without a depth stream (robot3d) are always 2D.
export function viewModeForSource(
  source: MobileViewportSource,
  viewModes: CameraViewModesState
): CameraViewMode {
  if (source === 'camera') return viewModes.mainViewMode;
  if (source !== 'robot3d' && cameraSideFor(source)) {
    return viewModes.sideViewMode;
  }
  return '2d';
}

export default function MobileCameraStack({
  onBodyTap,
  variant = 'phone',
  orientation = 'portrait',
  camSelection,
  viewModes,
  isSourceRecording,
}: {
  onBodyTap: () => void;
  variant?: 'phone' | 'tablet';
  orientation?: 'portrait' | 'landscape';
  camSelection: CamSelection;
  viewModes: CameraViewModesState;
  isSourceRecording: (source: MobileViewportSource) => boolean;
}) {
  const { activeSource, secondarySource, swap, setSecondary } = camSelection;
  const isTablet = variant === 'tablet';
  const isRow = isTablet && orientation === 'landscape';
  const [settingsSlot, setSettingsSlot] = useState<
    'primary' | 'secondary' | null
  >(null);

  const viewModeFor = (source: MobileViewportSource): CameraViewMode =>
    viewModeForSource(source, viewModes);

  const setViewModeFor = (source: MobileViewportSource, mode: CameraViewMode) => {
    if (source === 'camera') {
      viewModes.setMainViewMode(mode);
    } else {
      viewModes.setSideViewMode(mode);
    }
  };

  const overlays = {
    videoOverlay: viewModes.videoOverlay,
    waypointArEnabled: viewModes.waypointArEnabled,
    pathArEnabled: viewModes.pathArEnabled,
    navigationTargets: viewModes.navigationTargets,
    navPlan: viewModes.navPlan,
    smoothedPose: viewModes.smoothedPose,
  };

  const settingsSource =
    settingsSlot === 'primary'
      ? activeSource
      : settingsSlot === 'secondary'
        ? secondarySource
        : null;

  return (
    <motion.div
      layout
      transition={{ type: 'spring', damping: 26, stiffness: 260 }}
      className={`absolute inset-0 flex bg-botbot-darkest ${
        isRow ? 'flex-row' : 'flex-col'
      }`}
    >
      <MobileViewportPanel
        source={activeSource}
        viewMode={viewModeFor(activeSource)}
        label={SOURCE_LABELS[activeSource] || activeSource}
        isPrimary={true}
        isTablet={isTablet}
        onSwap={swap}
        onBodyTap={onBodyTap}
        onOpenSettings={() =>
          setSettingsSlot((s) => (s === 'primary' ? null : 'primary'))
        }
        isRecording={isSourceRecording(activeSource)}
        overlays={overlays}
      />

      {/* glowing divider */}
      <div
        className={`relative shrink-0 ${
          isRow ? 'w-[2px] h-full' : 'h-[2px] w-full'
        }`}
      >
        <div
          className={`absolute inset-0 shadow-[0_0_12px_rgba(186,85,255,0.4)] ${
            isRow
              ? 'bg-gradient-to-b from-transparent via-botbot-purple/60 to-transparent'
              : 'bg-gradient-to-r from-transparent via-botbot-purple/60 to-transparent'
          }`}
        />
      </div>

      <MobileViewportPanel
        source={secondarySource}
        viewMode={viewModeFor(secondarySource)}
        label={SOURCE_LABELS[secondarySource] || secondarySource}
        isPrimary={false}
        isTablet={isTablet}
        onSwap={swap}
        onBodyTap={onBodyTap}
        onOpenSettings={() =>
          setSettingsSlot((s) => (s === 'secondary' ? null : 'secondary'))
        }
        isRecording={isSourceRecording(secondarySource)}
        overlays={overlays}
      />

      {/* Per-panel settings card, anchored just above the collapsed sheet */}
      <div
        className="absolute inset-x-2 z-30"
        style={{ bottom: getSheetCollapsedHeight(variant) + 16 }}
      >
        {settingsSource !== null && settingsSlot !== null && (
          <MobileCameraSettingsCard
            open
            onClose={() => setSettingsSlot(null)}
            source={settingsSource}
            canChangeSource={settingsSource !== 'camera'}
            onSourceChange={setSecondary}
            viewMode={viewModeFor(settingsSource)}
            onViewModeChange={(m) => setViewModeFor(settingsSource, m)}
            isTablet={isTablet}
          />
        )}
      </div>
    </motion.div>
  );
}
