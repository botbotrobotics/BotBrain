'use client';
import Container from '@/ui/container';
import dynamic from 'next/dynamic';
import { memo, useCallback, useEffect, useRef, useState } from 'react';
const Robot3DViewer = dynamic(() => import('./robot-3d-viewer').then((mod) => mod.Robot3DViewer), { ssr: false });
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import { useLanguage } from '@/contexts/LanguageContext';
import RosCameraImg from './ros-camera-img';
import ViewerBoundary from './viewer-boundary';
import { Video, Circle, MapPin, Route, Camera, Maximize2, Minimize2 } from 'lucide-react';
import { OverlayType } from '@/types/CameraType';
// Lazy: RgbdPointCloudView pulls in three.js — a static import would drag it
// into the cockpit route's eager bundle (the vendor-three split only captures
// async chains). These only render in the non-default depth/3d view modes.
const DepthCameraView = dynamic(() => import('./cockpit/DepthCameraView'), {
    ssr: false,
    loading: () => (<div className="w-full h-full rounded-lg bg-gray-100 dark:bg-botbot-dark animate-pulse"/>),
});
const RgbdPointCloudView = dynamic(() => import('./cockpit/RgbdPointCloudView'), {
    ssr: false,
    loading: () => (<div className="w-full h-full rounded-lg bg-gray-100 dark:bg-botbot-dark animate-pulse"/>),
});
const MapViewNav2 = dynamic(() => import('./map-view-nav2'), { ssr: false });
import useCameraViewModes, { CameraViewMode } from '@/hooks/cockpit/useCameraViewModes';
import useCockpitRecorder from '@/hooks/cockpit/useCockpitRecorder';
import { DEFAULT_CAMERA_CONFIGS } from '@/utils/waypointProjection';
const MAIN_CAMERA_ID = 'main-camera';
const SIDE_CAMERA_ID = 'side-camera';
export type { CameraViewMode };
function ViewModeButton<T extends string>({ mode, current, label, onClick, }: {
    mode: T;
    current: T;
    label: string;
    onClick: () => void;
}) {
    const active = mode === current;
    return (<button onClick={onClick} className={`px-1.5 py-0.5 text-[10px] font-medium rounded transition-colors ${active
            ? 'bg-primary dark:bg-botbot-purple text-white'
            : 'text-gray-500 dark:text-gray-400 hover:text-gray-800 dark:hover:text-white'}`} aria-label={label} title={label} aria-pressed={active}>
      {label}
    </button>);
}
function CameraLabel({ label, isExpanded, onToggleExpand, viewMode, onViewModeChange, supportsDepth = false, }: {
    label: string;
    isExpanded: boolean;
    onToggleExpand: () => void;
    viewMode?: CameraViewMode;
    onViewModeChange?: (mode: CameraViewMode) => void;
    supportsDepth?: boolean;
}) {
    const showModes = supportsDepth && viewMode && onViewModeChange;
    return (<div className="absolute top-3 left-3 z-10 bg-white dark:bg-gray-800 text-gray-700 dark:text-white text-xs rounded-lg px-3 py-1.5 border border-gray-300 dark:border-gray-700 shadow-sm flex items-center gap-1.5">
      <Camera className="w-3 h-3"/>
      <span>{label}</span>
      {showModes && (<>
          <span className="mx-1 h-3 w-px bg-gray-300 dark:bg-gray-600" aria-hidden="true"/>
          <div className="flex items-center gap-0.5">
            <ViewModeButton mode="2d" current={viewMode} label="2D" onClick={() => onViewModeChange('2d')}/>
            <ViewModeButton mode="depth" current={viewMode} label="Depth" onClick={() => onViewModeChange('depth')}/>
            <ViewModeButton mode="3d" current={viewMode} label="3D" onClick={() => onViewModeChange('3d')}/>
          </div>
        </>)}
      <button onClick={onToggleExpand} className="ml-0.5 hover:text-primary dark:hover:text-botbot-purple transition-colors" aria-label={isExpanded ? 'Restore camera size' : 'Expand camera'}>
        {isExpanded ? <Minimize2 className="w-3 h-3"/> : <Maximize2 className="w-3 h-3"/>}
      </button>
    </div>);
}
function RobotCamsImpl() {
    const containerRef = useRef<HTMLDivElement>(null);
    const [expandedCamera, setExpandedCamera] = useState<'main' | 'side' | null>(null);
    const [expandedPanel, setExpandedPanel] = useState<'viz' | 'map' | null>(null);
    const toggleVizExpand = useCallback(() => setExpandedPanel((p) => (p === 'viz' ? null : 'viz')), []);
    const toggleMapExpand = useCallback(() => setExpandedPanel((p) => (p === 'map' ? null : 'map')), []);
    const [containerHeight, setContainerHeight] = useState(0);
    const camDivRef = useRef<HTMLDivElement>(null);
    const { connection } = useRobotConnection();
    const { t } = useLanguage();
    const { videoOverlay, setVideoOverlay, waypointArEnabled, setWaypointArEnabled, pathArEnabled, setPathArEnabled, mainViewMode, setMainViewMode, sideViewMode, setSideViewMode, mainSide, sideSide, navigationTargets, navPlan, smoothedPose, } = useCameraViewModes();
    const { isAnyRecording, isProcessing: isProcessingRecord, isRecording, toggleRecording, } = useCockpitRecorder();
    useEffect(() => {
        if (!containerRef.current)
            return;
        const updateHeight = () => {
            if (!containerRef.current)
                return;
            // Calculate dynamic height based on container's current size
            const newHeight = containerRef.current.clientHeight * 0.6; // Use 60% of container height for 3D viewer
            setContainerHeight(newHeight);
        };
        const resizeObserver = new ResizeObserver(() => {
            updateHeight();
        });
        resizeObserver.observe(containerRef.current);
        updateHeight(); // Initial calculation
        return () => {
            resizeObserver.disconnect();
        };
    }, []);
    // Get canvas elements by ID - unique per layout now that BreakpointSwitch
    // unmounts the inactive breakpoint trees.
    const getCanvasElement = (cameraType: string): HTMLCanvasElement | null => {
        const element = document.getElementById(`camera-canvas-${cameraType}`);
        return element instanceof HTMLCanvasElement ? element : null;
    };
    const handleRecordToggle = () => toggleRecording(() => [
        { id: MAIN_CAMERA_ID, label: 'main', canvas: getCanvasElement('camera') },
        { id: SIDE_CAMERA_ID, label: 'back', canvas: getCanvasElement('back') },
    ]);
    // Desktop layout
    return (<div id="container-ref" className="w-full h-full" ref={containerRef}>
      <Container className="w-full h-full" customContentClasses="w-full h-full flex flex-col">
        <div className="flex flex-col gap-3 h-full overflow-hidden">
          {/* Cameras Section - Now on top */}
          <div className="w-full min-h-[220px] md:min-h-[280px] flex-[0.5]">
            <div className="flex justify-between items-center mb-4">
              <h3 className="heading-text flex items-center">
                <Video className="mr-2 w-5 h-5"/>
                {t('robotCams', 'live')}
                {connection.online && (<span className="ml-2 w-2 h-2 rounded-full bg-red-600 animate-pulse"></span>)}
              </h3>

              {connection.online && (<div className="flex items-center gap-2">
                  {/* Waypoint AR toggle button */}
                  <button onClick={() => setWaypointArEnabled(!waypointArEnabled)} className={`rounded-lg p-1 border focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple transition-colors ${waypointArEnabled
                ? "bg-cyan-500 text-white border-cyan-600"
                : "bg-white dark:bg-botbot-dark text-gray-700 dark:text-white border-gray-300 dark:border-gray-700"}`} aria-label={t('robotCams', 'waypointAr')} title={waypointArEnabled ? t('robotCams', 'waypointArEnabled') : t('robotCams', 'waypointArDisabled')}>
                    <MapPin className="w-5 h-5"/>
                  </button>

                  {/* Path AR toggle button */}
                  <button onClick={() => setPathArEnabled(!pathArEnabled)} className={`rounded-lg p-1 border focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple transition-colors ${pathArEnabled
                ? "bg-green-500 text-white border-green-600"
                : "bg-white dark:bg-botbot-dark text-gray-700 dark:text-white border-gray-300 dark:border-gray-700"}`} aria-label={t('robotCams', 'pathAr')} title={pathArEnabled ? t('robotCams', 'pathArEnabled') : t('robotCams', 'pathArDisabled')}>
                    <Route className="w-5 h-5"/>
                  </button>

                  {/* Video overlay dropdown */}
                  <select className="bg-white dark:bg-botbot-dark text-gray-700 dark:text-white text-sm rounded-lg px-2 py-1 border border-gray-300 dark:border-gray-700 focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple" onChange={(e) => setVideoOverlay(e.target.value as OverlayType)} value={videoOverlay} aria-label={t('robotCams', 'overlay')} title={t('robotCams', 'overlay')}>
                    <option value="none">{t('robotCams', 'noOverlay')}</option>
                    <option value="crosshair">{t('robotCams', 'crosshair')}</option>
                    <option value="grid">{t('robotCams', 'grid')}</option>
                    <option value="corners">{t('robotCams', 'corners')}</option>
                  </select>

                  <button className={`rounded-lg p-1 border focus:outline-none focus:ring-2 focus:ring-primary dark:focus:ring-botbot-purple ${isProcessingRecord
                ? "bg-yellow-500 text-white border-yellow-600"
                : isAnyRecording
                    ? "bg-red-600 text-white border-red-700"
                    : "bg-white dark:bg-botbot-dark text-gray-700 dark:text-white border-gray-300 dark:border-gray-700"}`} onClick={handleRecordToggle} disabled={isProcessingRecord} aria-label={isProcessingRecord ? "Processing..." : isAnyRecording ? "Stop recording" : "Start recording"} title={isProcessingRecord ? "Processing..." : isAnyRecording ? "Stop recording" : "Start recording"}>
                    {isProcessingRecord ? (<div className="w-5 h-5 border-2 border-white border-t-transparent rounded-full animate-spin"></div>) : (<Circle className="w-5 h-5"/>)}
                  </button>

                  
                </div>)}
            </div>

            {/* Camera displays */}
            <div className="w-full flex flex-col sm:flex-row gap-3 h-[calc(100%-40px)]" ref={camDivRef}>
              <div className="min-h-[200px] h-full ros-camera-main relative" style={{ width: expandedCamera === 'main' ? '70%' : expandedCamera === 'side' ? '30%' : '50%', transition: 'width 0.3s ease-in-out' }}>
                <CameraLabel label="Front" isExpanded={expandedCamera === 'main'} onToggleExpand={() => setExpandedCamera(prev => prev === 'main' ? null : 'main')} viewMode={mainViewMode} onViewModeChange={setMainViewMode} supportsDepth={!!mainSide}/>
                {mainViewMode === '2d' || !mainSide ? (<RosCameraImg cameraType="camera" overlay={videoOverlay} waypointArEnabled={waypointArEnabled} navigationTargets={navigationTargets} robotPose={smoothedPose} cameraConfig={DEFAULT_CAMERA_CONFIGS['camera']} pathArEnabled={pathArEnabled} navPlan={navPlan}/>) : mainViewMode === 'depth' ? (<DepthCameraView side={mainSide}/>) : (<ViewerBoundary><RgbdPointCloudView side={mainSide}/></ViewerBoundary>)}
                {isRecording(MAIN_CAMERA_ID) && (<div className="absolute top-3 right-3 flex items-center gap-1.5 bg-red-600/70 text-white px-2 py-1 rounded-md">
                    <Circle className="w-3 h-3 fill-current animate-pulse"/>
                    <span className="text-xs font-medium">REC</span>
                  </div>)}
              </div>
              <div className="min-h-[200px] h-full relative" style={{ width: expandedCamera === 'side' ? '70%' : expandedCamera === 'main' ? '30%' : '50%', transition: 'width 0.3s ease-in-out' }}>
                <CameraLabel label="Back" isExpanded={expandedCamera === 'side'} onToggleExpand={() => setExpandedCamera(prev => prev === 'side' ? null : 'side')} viewMode={sideViewMode} onViewModeChange={setSideViewMode} supportsDepth={!!sideSide}/>
                {sideViewMode === '2d' || !sideSide ? (<RosCameraImg cameraType="back" offlineMsg={t('robotOffline', 'noPayload')} overlay={videoOverlay} waypointArEnabled={waypointArEnabled} navigationTargets={navigationTargets} robotPose={smoothedPose} cameraConfig={DEFAULT_CAMERA_CONFIGS['back']} pathArEnabled={pathArEnabled} navPlan={navPlan}/>) : sideViewMode === 'depth' ? (<DepthCameraView side={sideSide}/>) : (<ViewerBoundary><RgbdPointCloudView side={sideSide}/></ViewerBoundary>)}
                {isRecording(SIDE_CAMERA_ID) && (<div className="absolute top-3 right-3 flex items-center gap-1.5 bg-red-600/70 text-white px-2 py-1 rounded-md">
                    <Circle className="w-3 h-3 fill-current animate-pulse"/>
                    <span className="text-xs font-medium">REC</span>
                  </div>)}
              </div>
            </div>
          </div>

          {/* 3D Viewer and Map Section - Now at the bottom */}
          <div className="w-full flex-[0.5] min-h-[300px] flex gap-3">
            {/* 3D Viewer - Left half */}
            <div className="h-full dark:bg-botbot-dark rounded-lg overflow-hidden" style={{
            width: expandedPanel === 'viz' ? '70%' : expandedPanel === 'map' ? '30%' : '50%',
            transition: 'width 0.3s ease-in-out',
        }}>
              <div className="w-full h-full relative">
                <ViewerBoundary>
                  <Robot3DViewer canvasInitialHeight={containerHeight || 300} isExpanded={expandedPanel === 'viz'} onToggleExpand={toggleVizExpand}/>
                </ViewerBoundary>
              </div>
            </div>

            {/* Map View - Right half */}
            <div className="h-full" style={{
            width: expandedPanel === 'map' ? '70%' : expandedPanel === 'viz' ? '30%' : '50%',
            transition: 'width 0.3s ease-in-out',
        }}>
              <div className="w-full h-full relative">
                <MapViewNav2 className="w-full h-full" isExpanded={expandedPanel === 'map'} onToggleExpand={toggleMapExpand}/>
                
              </div>
            </div>
          </div>
        </div>
      </Container>
    </div>);
}
const RobotCams = memo(RobotCamsImpl);
export default RobotCams;
