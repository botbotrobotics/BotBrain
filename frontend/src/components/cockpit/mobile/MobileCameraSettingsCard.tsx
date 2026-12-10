'use client';

import { motion, AnimatePresence } from 'framer-motion';
import { X } from 'lucide-react';
import { GlassCard, GlassPillButton, SectionLabel } from './MobileGlass';
import { MobileViewportSource } from '@/hooks/useMobileCamSelection';
import { CameraViewMode, cameraSideFor } from '@/hooks/cockpit/useCameraViewModes';

const SOURCE_OPTIONS: { value: MobileViewportSource; label: string }[] = [
  { value: 'back', label: 'Back' },
  { value: 'robot3d', label: 'Robot 3D' },
];

const VIEW_MODE_OPTIONS: { value: CameraViewMode; label: string }[] = [
  { value: '2d', label: '2D' },
  { value: 'depth', label: 'Depth' },
  { value: '3d', label: '3D' },
];

/**
 * Bottom-anchored per-panel settings card (same visual language as the map
 * tab's pending-goal card): source picker for the secondary slot, view-mode
 * switch for depth-capable cameras.
 */
export default function MobileCameraSettingsCard({
  open,
  onClose,
  source,
  canChangeSource,
  onSourceChange,
  viewMode,
  onViewModeChange,
  isTablet,
}: {
  open: boolean;
  onClose: () => void;
  source: MobileViewportSource;
  /** Only the slot showing the secondary source can switch sources */
  canChangeSource: boolean;
  onSourceChange: (s: MobileViewportSource) => void;
  viewMode: CameraViewMode;
  onViewModeChange: (m: CameraViewMode) => void;
  isTablet: boolean;
}) {
  const supportsDepth = source !== 'robot3d' && cameraSideFor(source) !== null;

  return (
    <AnimatePresence>
      {open && (
        <motion.div
          initial={{ opacity: 0, y: 16 }}
          animate={{ opacity: 1, y: 0 }}
          exit={{ opacity: 0, y: 16 }}
          transition={{ duration: 0.18 }}
          className="w-full"
          onClick={(e) => e.stopPropagation()}
          onPointerDown={(e) => e.stopPropagation()}
        >
          <GlassCard className={isTablet ? 'p-4' : 'p-3'}>
            <div className="flex items-center justify-between mb-2">
              <span className="text-white/85 text-xs font-semibold tracking-wide uppercase">
                View settings
              </span>
              <button
                onClick={onClose}
                aria-label="Close view settings"
                className="w-7 h-7 rounded-full bg-white/10 border border-white/15 text-white/80 flex items-center justify-center active:scale-95 touch-manipulation"
              >
                <X className="w-4 h-4" />
              </button>
            </div>

            <div className="flex flex-col gap-3 max-h-[40dvh] overflow-y-auto overscroll-contain">
              {canChangeSource && (
                <div className="flex flex-col gap-1.5">
                  <SectionLabel>Source</SectionLabel>
                  <div className="flex flex-wrap gap-1.5">
                    {SOURCE_OPTIONS.map((opt) => (
                      <GlassPillButton
                        key={opt.value}
                        size={isTablet ? 'md' : 'sm'}
                        variant={source === opt.value ? 'primary' : 'muted'}
                        onClick={() => onSourceChange(opt.value)}
                      >
                        {opt.label}
                      </GlassPillButton>
                    ))}
                  </div>
                </div>
              )}

              {supportsDepth && (
                <div className="flex flex-col gap-1.5">
                  <SectionLabel>View mode</SectionLabel>
                  <div className="flex gap-1.5">
                    {VIEW_MODE_OPTIONS.map((opt) => (
                      <GlassPillButton
                        key={opt.value}
                        size={isTablet ? 'md' : 'sm'}
                        variant={viewMode === opt.value ? 'primary' : 'muted'}
                        onClick={() => onViewModeChange(opt.value)}
                      >
                        {opt.label}
                      </GlassPillButton>
                    ))}
                  </div>
                </div>
              )}

            </div>
          </GlassCard>
        </motion.div>
      )}
    </AnimatePresence>
  );
}
