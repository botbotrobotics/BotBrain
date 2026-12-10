'use client';
import { useRef, useState, useCallback } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import { Crosshair, Locate, Square, Check, X, Layers, LocateFixed } from 'lucide-react';
import MapViewNative, { MapViewNativeHandle, PendingGoalInfo, } from '@/components/map-view-native';
import LocalizationConfidenceIndicator from '@/components/cockpit/LocalizationConfidenceIndicator';
import { useConfirmNavigation } from '@/contexts/LocalizationGateContext';
import { usePersistedState } from '@/hooks/usePersistedState';
import { GlassPillButton, StatusChip } from './MobileGlass';
export default function MobileMapTab() {
    const mapRef = useRef<MapViewNativeHandle>(null);
    const [isGoalMode, setIsGoalMode] = useState(false);
    const [isNavigating, setIsNavigating] = useState(false);
    const [canControl, setCanControl] = useState(true);
    const [pendingGoal, setPendingGoal] = useState<PendingGoalInfo | null>(null);
    const [isRelocalizing, setIsRelocalizing] = useState(false);
    // Same key desktop MapViewNav2 uses so the layer choice follows the user
    const [showCostmap, setShowCostmap] = usePersistedState<boolean>('cockpit-map-show-local-costmap', false);
    const confirmNavigation = useConfirmNavigation();
    const onSetGoalClick = useCallback(() => {
        if (isGoalMode) {
            mapRef.current?.cancelGoalMode();
        }
        else {
            mapRef.current?.enterGoalMode();
        }
    }, [isGoalMode]);
    const onRelocalizeClick = useCallback(() => {
        if (isRelocalizing) {
            mapRef.current?.cancelInitialPoseMode();
        }
        else {
            mapRef.current?.enterInitialPoseMode();
        }
    }, [isRelocalizing]);
    const onRecenter = useCallback(() => mapRef.current?.recenter(), []);
    const onStop = useCallback(() => mapRef.current?.stopNavigation(), []);
    const onConfirm = useCallback(async () => {
        if (!(await confirmNavigation()))
            return;
        mapRef.current?.confirmPendingGoal();
    }, [confirmNavigation]);
    const onCancel = useCallback(() => mapRef.current?.cancelPendingGoal(), []);
    const goalDisabled = !canControl || isNavigating;
    return (<div className="relative w-full h-[60vh] min-h-[380px] rounded-2xl overflow-hidden border border-white/10
        bg-[linear-gradient(135deg,rgba(138,43,226,0.12)_0%,rgba(15,9,25,0.65)_100%)]
        shadow-[inset_0_1px_0_rgba(255,255,255,0.08)]" style={{ touchAction: 'none' }} onPointerDown={(e) => e.stopPropagation()}>
      {/* Map */}
      <MapViewNative ref={mapRef} className="!rounded-none !bg-transparent" hideDefaultChrome defaultShowNavPlan deferGoalPublish showCostmap={showCostmap} onIsGoalModeChange={setIsGoalMode} onIsNavigatingChange={setIsNavigating} onCanControlChange={setCanControl} onPendingGoalChange={setPendingGoal} onIsInitialPoseModeChange={setIsRelocalizing}/>

      {/* Top-left status — navigating / goal-mode / relocalize hints + confidence */}
      <div className="absolute top-3 left-3 z-10 flex flex-col items-start gap-2 pointer-events-none">
        <div className="flex items-center gap-2">
          {isNavigating && (<StatusChip tone="warning" pulse>
              Navigating
            </StatusChip>)}
          {!isNavigating && isGoalMode && !pendingGoal && (<StatusChip tone="info">Tap map to place goal</StatusChip>)}
          {isRelocalizing && (<StatusChip tone="info">
              Tap where the robot is, drag to aim
            </StatusChip>)}
        </div>
        <LocalizationConfidenceIndicator />
      </div>

      {/* Top-right — Recenter / Layers */}
      <div className="absolute top-3 right-3 z-10 flex flex-col gap-2">
        <button onClick={onRecenter} title="Recenter on robot" className="w-10 h-10 rounded-full
            bg-[linear-gradient(135deg,rgba(138,43,226,0.55)_0%,rgba(45,26,69,0.85)_100%)]
            border border-white/25 backdrop-blur-md
            shadow-[0_3px_14px_rgba(186,85,255,0.35),inset_0_1px_0_rgba(255,255,255,0.2)]
            flex items-center justify-center text-white
            active:scale-[0.95] transition-transform">
          <Locate className="w-[18px] h-[18px]" strokeWidth={2.4}/>
        </button>
        <button onClick={() => setShowCostmap((v) => !v)} title={showCostmap ? 'Hide local costmap' : 'Show local costmap'} aria-pressed={showCostmap} className={`w-10 h-10 rounded-full border backdrop-blur-md
            flex items-center justify-center text-white
            active:scale-[0.95] transition-transform ${showCostmap
            ? 'bg-[linear-gradient(135deg,rgba(186,85,255,0.6)_0%,rgba(138,43,226,0.6)_100%)] border-white/30 shadow-[0_0_14px_rgba(186,85,255,0.4)]'
            : 'bg-[linear-gradient(135deg,rgba(138,43,226,0.3)_0%,rgba(45,26,69,0.75)_100%)] border-white/20 shadow-[inset_0_1px_0_rgba(255,255,255,0.15)]'}`}>
          <Layers className="w-[18px] h-[18px]" strokeWidth={2.4}/>
        </button>
      </div>

      {/* Bottom-right — Set Goal / Relocalize / Stop */}
      <div className="absolute bottom-4 right-3 z-10 flex flex-col items-end gap-2">
        <GlassPillButton variant={isRelocalizing ? 'warning' : 'muted'} size="md" onClick={onRelocalizeClick} disabled={!canControl} title={!canControl
            ? 'Control permission required'
            : isRelocalizing
                ? 'Cancel relocalization'
                : 'Correct the robot position on the map'}>
          <LocateFixed className="w-3.5 h-3.5"/>
          {isRelocalizing ? 'Cancel' : 'Relocalize'}
        </GlassPillButton>

        {isNavigating ? (<GlassPillButton variant="danger" size="lg" onClick={onStop} disabled={!canControl} title={!canControl ? 'Control permission required' : 'Stop navigation'}>
            <Square className="w-4 h-4"/>
            Stop
          </GlassPillButton>) : (<GlassPillButton variant={isGoalMode ? 'success' : 'primary'} size="lg" onClick={onSetGoalClick} disabled={goalDisabled} title={!canControl
                ? 'Control permission required'
                : isGoalMode
                    ? 'Cancel goal'
                    : 'Set navigation goal'}>
            <Crosshair className="w-4 h-4"/>
            {isGoalMode ? 'Cancel' : 'Set goal'}
          </GlassPillButton>)}
      </div>

      {/* Bottom-center — confirmation card for pending goal */}
      <AnimatePresence>
        {pendingGoal && (<motion.div initial={{ opacity: 0, y: 18 }} animate={{ opacity: 1, y: 0 }} exit={{ opacity: 0, y: 18 }} transition={{ type: 'spring', damping: 26, stiffness: 320 }} className="absolute left-1/2 -translate-x-1/2 bottom-4 z-20 w-[min(92%,360px)]">
            <div className="rounded-2xl border border-white/20 backdrop-blur-xl px-3.5 py-3
                bg-[linear-gradient(135deg,rgba(59,130,246,0.32)_0%,rgba(15,23,42,0.78)_100%)]
                shadow-[0_8px_28px_rgba(59,130,246,0.35),inset_0_1px_0_rgba(255,255,255,0.18)]">
              <div className="flex items-center justify-between gap-2 mb-2">
                <div className="text-white/90 text-[12px] font-semibold tracking-wide">
                  Send robot here?
                </div>
                <div className="text-white/55 text-[10px] font-mono tabular-nums">
                  {pendingGoal.x.toFixed(2)}, {pendingGoal.y.toFixed(2)}
                </div>
              </div>
              <div className="flex items-center gap-2">
                <GlassPillButton variant="muted" size="md" onClick={onCancel} className="flex-1">
                  <X className="w-3.5 h-3.5"/>
                  Cancel
                </GlassPillButton>
                <GlassPillButton variant="success" size="md" onClick={onConfirm} disabled={!canControl} className="flex-1">
                  <Check className="w-3.5 h-3.5"/>
                  Send
                </GlassPillButton>
              </div>
            </div>
          </motion.div>)}
      </AnimatePresence>
    </div>);
}
