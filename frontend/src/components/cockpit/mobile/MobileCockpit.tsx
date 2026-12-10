'use client';
import { useEffect, useRef, useState } from 'react';
import { usePersistedState } from '@/hooks/usePersistedState';
import useMobileCamSelection, { MobileViewportSource, } from '@/hooks/useMobileCamSelection';
import useCameraViewModes from '@/hooks/cockpit/useCameraViewModes';
import useCockpitRecorder from '@/hooks/cockpit/useCockpitRecorder';
import { CameraType } from '@/types/CameraType';
import MobileTopBar from './MobileTopBar';
import MobileCameraStack, { viewModeForSource } from './MobileCameraStack';
import MobileJoystickOverlay from './MobileJoystickOverlay';
import MobileQuickRail from './MobileQuickRail';
import MobileBottomSheet, { SheetState, getSheetCollapsedHeight, } from './MobileBottomSheet';
import { SheetTabKey } from './MobileSheetTabs';
export default function MobileCockpit({ variant = 'phone', }: {
    variant?: 'phone' | 'tablet';
}) {
    const isTablet = variant === 'tablet';
    const [chromeVisible, setChromeVisible] = useState(true);
    const [sheetState, setSheetState] = usePersistedState<SheetState>('mobile-sheet-state', 'collapsed');
    const [persistedTab, setActiveTab] = usePersistedState<SheetTabKey>('mobile-sheet-tab', 'places');
    // A tab persisted from a build that had flows would otherwise select a tab
    // this build does not render.
    const activeTab: SheetTabKey = persistedTab === 'flows' ? 'places' : persistedTab;
    const [joysticksVisible, setJoysticksVisible] = usePersistedState<boolean>('mobile-joysticks-visible', true);
    // Shared cockpit state — instantiated once here because usePersistedState
    // instances don't sync live; children receive these as props.
    const camSelection = useMobileCamSelection();
    const viewModes = useCameraViewModes();
    const recorder = useCockpitRecorder();
    const containerRef = useRef<HTMLDivElement>(null);
    const [containerHeight, setContainerHeight] = useState(0);
    const [safeBottom, setSafeBottom] = useState(0);
    const [orientation, setOrientation] = useState<'portrait' | 'landscape'>('portrait');
    useEffect(() => {
        if (!isTablet)
            return;
        const mql = window.matchMedia('(orientation: landscape)');
        const update = () => setOrientation(mql.matches ? 'landscape' : 'portrait');
        update();
        mql.addEventListener('change', update);
        return () => mql.removeEventListener('change', update);
    }, [isTablet]);
    useEffect(() => {
        if (!containerRef.current)
            return;
        const el = containerRef.current;
        const update = () => setContainerHeight(el.clientHeight);
        update();
        const observer = new ResizeObserver(update);
        observer.observe(el);
        return () => observer.disconnect();
    }, []);
    useEffect(() => {
        // read the iOS safe-area-inset-bottom at runtime so joystick bottomOffset
        // stays above the home indicator.
        const probe = document.createElement('div');
        probe.style.cssText =
            'position:fixed;bottom:0;left:0;padding-bottom:env(safe-area-inset-bottom);visibility:hidden;pointer-events:none';
        document.body.appendChild(probe);
        const read = () => {
            const inset = parseFloat(getComputedStyle(probe).paddingBottom || '0');
            if (!Number.isNaN(inset))
                setSafeBottom(inset);
        };
        read();
        window.addEventListener('resize', read);
        window.addEventListener('orientationchange', read);
        return () => {
            window.removeEventListener('resize', read);
            window.removeEventListener('orientationchange', read);
            document.body.removeChild(probe);
        };
    }, []);
    const sheetRatio = isTablet ? 0.6 : 0.72;
    const sheetMinPx = isTablet ? 420 : 320;
    const sheetHeightPx = Math.max(Math.round(containerHeight * sheetRatio), sheetMinPx);
    // Joysticks sit above the collapsed sheet + iOS home indicator
    const joystickBottomOffset = getSheetCollapsedHeight(variant) + safeBottom + (isTablet ? 40 : 16);
    const recordingIdFor = (source: MobileViewportSource) => `mobile-${source}`;
    const handleToggleRecord = () => recorder.toggleRecording(() => [camSelection.activeSource, camSelection.secondarySource]
        .filter((s): s is CameraType => s !== 'robot3d' && viewModeForSource(s, viewModes) === '2d')
        .map((s) => {
        const el = document.getElementById(`camera-canvas-${s}`);
        return {
            id: recordingIdFor(s),
            label: s === 'camera' ? 'main' : s,
            canvas: el instanceof HTMLCanvasElement ? el : null,
        };
    }));
    return (<div ref={containerRef} className="relative w-full h-full overflow-hidden bg-botbot-darkest select-none touch-manipulation">
      <MobileCameraStack onBodyTap={() => setChromeVisible((v) => !v)} variant={variant} orientation={orientation} camSelection={camSelection} viewModes={viewModes} isSourceRecording={(source) => recorder.isRecording(recordingIdFor(source))}/>

      <MobileTopBar visible={chromeVisible} joysticksVisible={joysticksVisible} onToggleJoysticks={() => setJoysticksVisible((v) => !v)} variant={variant} indicators={{ rec: recorder.isAnyRecording }}/>

      <MobileQuickRail visible={chromeVisible && sheetState === 'collapsed'} variant={variant} isAnyRecording={recorder.isAnyRecording} isProcessingRecord={recorder.isProcessing} onToggleRecord={handleToggleRecord} viewModes={viewModes}/>

      <MobileJoystickOverlay chromeVisible={chromeVisible && sheetState === 'collapsed'} joysticksVisible={joysticksVisible} onHide={() => setJoysticksVisible(false)} bottomOffset={joystickBottomOffset} variant={variant} onTap={() => setChromeVisible((v) => !v)}/>

      <MobileBottomSheet state={sheetState} onStateChange={setSheetState} activeTab={activeTab} onTabChange={setActiveTab} visible={chromeVisible} sheetHeightPx={sheetHeightPx} variant={variant}/>
    </div>);
}
