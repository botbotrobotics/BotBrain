'use client';
import { useState } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import { Circle, Ellipsis, MapPin, Route, Square, } from 'lucide-react';
import { cn } from '@/utils/cn';
import useNavCancelShortcut from '@/hooks/useNavCancelShortcut';
import { GlassCard, GlassPillButton, SectionLabel } from './MobileGlass';
import { OverlayType } from '@/types/CameraType';
import type { CameraViewModesState } from './MobileCameraStack';
const OVERLAY_OPTIONS: {
    value: OverlayType;
    label: string;
}[] = [
    { value: 'none', label: 'None' },
    { value: 'crosshair', label: 'Crosshair' },
    { value: 'grid', label: 'Grid' },
    { value: 'corners', label: 'Corners' },
];
function RailButton({ onClick, active, danger, warning, disabled, label, isTablet, large, children, ...pointerHandlers }: {
    onClick?: () => void;
    active?: boolean;
    danger?: boolean;
    warning?: boolean;
    disabled?: boolean;
    label: string;
    isTablet: boolean;
    large?: boolean;
    children: React.ReactNode;
} & Pick<React.HTMLAttributes<HTMLButtonElement>, 'onPointerDown' | 'onPointerUp' | 'onPointerCancel' | 'onContextMenu'>) {
    const sizeCls = large
        ? isTablet
            ? 'w-16 h-16'
            : 'w-14 h-14'
        : isTablet
            ? 'w-12 h-12'
            : 'w-11 h-11';
    return (<button onClick={onClick} disabled={disabled} aria-label={label} title={label} aria-pressed={active} style={{ touchAction: 'none' }} className={cn('relative rounded-full border flex items-center justify-center backdrop-blur-md', 'transition-transform duration-150 active:scale-95 touch-manipulation', 'disabled:opacity-45', sizeCls, danger
            ? 'bg-[linear-gradient(135deg,rgba(239,68,68,0.7)_0%,rgba(153,27,27,0.85)_100%)] border-red-300/40 text-white shadow-[0_0_14px_rgba(239,68,68,0.45)]'
            : warning
                ? 'bg-gradient-to-br from-amber-400 to-orange-500 border-orange-200/40 text-white shadow-[0_0_14px_rgba(249,115,22,0.6)]'
            : active
                ? 'bg-[linear-gradient(135deg,rgba(186,85,255,0.6)_0%,rgba(138,43,226,0.6)_100%)] border-white/25 text-white shadow-[0_0_14px_rgba(186,85,255,0.4)]'
                : 'bg-[linear-gradient(135deg,rgba(138,43,226,0.28)_0%,rgba(26,15,41,0.7)_100%)] border-white/15 text-white/85 shadow-[inset_0_1px_0_rgba(255,255,255,0.12)]')} {...pointerHandlers}>
      {children}
    </button>);
}
/**
 * Cancels the movement the robot is running while the tab that sent it is
 * closed. Orange, apart from the red emergency stop, and pulsing while the
 * robot moves.
 */
function NavCancelRailButton({ isTablet }: { isTablet: boolean }) {
  const navCancel = useNavCancelShortcut();
  if (!navCancel.visible) return null;

  // Stretched to the rail's width so it centers over the column below
  return (
    <div className="self-stretch flex justify-center">
      <RailButton
        warning
        label={navCancel.label}
        isTablet={isTablet}
        disabled={!navCancel.canControl}
        onClick={navCancel.onCancel}
      >
        <span aria-hidden className="absolute inset-0 rounded-full border-2 border-orange-400/70 animate-ring-pulse" />
        <Square className="relative w-4 h-4" fill="currentColor" />
      </RailButton>
    </div>
  );
}

/**
 * Right-edge vertical rail with the high-frequency FPV controls: utility card
 * (overlays / AR / mic latch), record, listen, and hold-to-talk. Hidden with
 * the rest of the chrome; PTT captures its pointer so a hold never leaks into
 * the joystick zone or chrome toggling.
 */
export default function MobileQuickRail({ visible, variant = 'phone', isAnyRecording, isProcessingRecord, onToggleRecord, viewModes, }: {
    visible: boolean;
    variant?: 'phone' | 'tablet';
    isAnyRecording: boolean;
    isProcessingRecord: boolean;
    onToggleRecord: () => void;
    viewModes: CameraViewModesState;
}) {
    const isTablet = variant === 'tablet';
    const [utilityOpen, setUtilityOpen] = useState(false);
    const iconCls = isTablet ? 'w-5 h-5' : 'w-[18px] h-[18px]';
    return (<AnimatePresence>
      {visible && (<motion.div initial={{ opacity: 0, x: 16 }} animate={{ opacity: 1, x: 0 }} exit={{ opacity: 0, x: 16 }} transition={{ duration: 0.18 }} className={cn('absolute z-[10000] flex flex-col items-end gap-2', isTablet ? 'right-4' : 'right-2')} style={{
                top: `calc(env(safe-area-inset-top) + ${isTablet ? 84 : 64}px)`,
            }}>
          <NavCancelRailButton isTablet={isTablet} />
          <div className="relative flex flex-col items-center gap-2">
            <RailButton label="More controls" isTablet={isTablet} active={utilityOpen} onClick={() => setUtilityOpen((v) => !v)}>
              <Ellipsis className={iconCls}/>
            </RailButton>

            <RailButton label={isProcessingRecord
                ? 'Processing…'
                : isAnyRecording
                    ? 'Stop recording'
                    : 'Start recording'} isTablet={isTablet} danger={isAnyRecording} disabled={isProcessingRecord} onClick={onToggleRecord}>
              {isProcessingRecord ? (<div className="w-4 h-4 border-2 border-white border-t-transparent rounded-full animate-spin"/>) : (<Circle className={cn(iconCls, isAnyRecording && 'fill-current animate-pulse')}/>)}
            </RailButton>

            

            <AnimatePresence>
              {utilityOpen && (<motion.div initial={{ opacity: 0, x: 12 }} animate={{ opacity: 1, x: 0 }} exit={{ opacity: 0, x: 12 }} transition={{ duration: 0.16 }} className={cn('absolute top-0', isTablet ? 'right-16 w-64' : 'right-14 w-56')}>
                  <GlassCard className="p-3">
                    <div className="flex flex-col gap-3">
                      <div className="flex flex-col gap-1.5">
                        <SectionLabel>Overlay</SectionLabel>
                        <div className="flex flex-wrap gap-1.5">
                          {OVERLAY_OPTIONS.map((opt) => (<GlassPillButton key={opt.value} size="sm" variant={viewModes.videoOverlay === opt.value
                        ? 'primary'
                        : 'muted'} onClick={() => viewModes.setVideoOverlay(opt.value)}>
                              {opt.label}
                            </GlassPillButton>))}
                        </div>
                      </div>

                      <div className="flex flex-col gap-1.5">
                        <SectionLabel>AR</SectionLabel>
                        <div className="flex flex-wrap gap-1.5">
                          <GlassPillButton size="sm" variant={viewModes.waypointArEnabled ? 'primary' : 'muted'} onClick={() => viewModes.setWaypointArEnabled(!viewModes.waypointArEnabled)}>
                            <MapPin className="w-3.5 h-3.5"/>
                            Waypoints
                          </GlassPillButton>
                          <GlassPillButton size="sm" variant={viewModes.pathArEnabled ? 'primary' : 'muted'} onClick={() => viewModes.setPathArEnabled(!viewModes.pathArEnabled)}>
                            <Route className="w-3.5 h-3.5"/>
                            Path
                          </GlassPillButton>
                        </div>
                      </div>

                      
                    </div>
                  </GlassCard>
                </motion.div>)}
            </AnimatePresence>
          </div>
        </motion.div>)}
    </AnimatePresence>);
}
