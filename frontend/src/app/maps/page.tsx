'use client';
import { useEffect, useState, useRef, useMemo, useCallback } from 'react';
import Link from 'next/link';
import SimpleMapView, { type MemoryPin } from '@/components/simple-map-view';
import { MapPin, Play, Square, Clock, Edit, RefreshCw, Trash2, Download, CheckCircle, ChevronRight, ChevronLeft, Gamepad2, AlertTriangle, CirclePlay, Star, Loader2 } from 'lucide-react';
import { useRosMappingServices, type MapAnalysis } from '@/hooks/ros/useRosMappingServices';
import { useNotifications } from '@/contexts/NotificationsContext';
import RosCameraImg from '@/components/ros-camera-img';
import { JoysticksWrapper } from '@/components/ui/JoysticksWrapper';
import { useHeader } from '@/contexts/HeaderContext';
import { useWakeLock } from '@/hooks/useWakeLock';
import { usePersistedState } from '@/hooks/usePersistedState';
import { useLanguage } from '@/contexts/LanguageContext';
import MapTabSlider, { type MapTab } from '@/components/maps/MapTabSlider';
import MemoryPanel from '@/components/maps/MemoryPanel';
import MemoryDetailPanel from '@/components/maps/MemoryDetailPanel';
import MemoryPinPreview from '@/components/maps/MemoryPinPreview';
import { MapQualityPanel } from '@/components/maps/MapQualityPanel';
import { MapSavePopup } from '@/components/maps/MapSavePopup';
import { useMapSave } from '@/hooks/useMapSave';
import useSpatialMemories from '@/hooks/useSpatialMemories';
import { getConfig } from '@/utils/config';
import { AnimatePresence } from 'framer-motion';
interface MapLocation {
    id: string;
    name: string;
    path: string;
    lastUpdated: string;
    size: string;
}
interface MappingSession {
    mapName: string;
    dbFile: string;
    startedAt: number;
}
export default function MapsPage() {
    const [selectedLocation, setSelectedLocation] = useState<string | null>(null);
    const [session, setSession] = usePersistedState<MappingSession | null>('mapsPage.mappingSession', null);
    const [currentDb, setCurrentDb] = useState<string | null>(null);
    const [showMapNameInput, setShowMapNameInput] = useState(false);
    const [mapName, setMapName] = useState('');
    const [mappingTime, setMappingTime] = useState(0);
    const [locations, setLocations] = useState<MapLocation[]>([]);
    const [isLoading, setIsLoading] = useState(false);
    const [loadingMapId, setLoadingMapId] = useState<string | null>(null);
    const [leftPanelCollapsed, setLeftPanelCollapsed] = useState(false);
    const [showJoysticks, setShowJoysticks] = useState(false);
    const [deletingMapId, setDeletingMapId] = useState<string | null>(null);
    const [showDeleteConfirm, setShowDeleteConfirm] = useState<string | null>(null);
    const [showResumeConfirm, setShowResumeConfirm] = useState<string | null>(null);
    const [resumingMapId, setResumingMapId] = useState<string | null>(null);
    // robot_config.yaml default_map, i.e. the map loaded on boot (e.g. "office.db").
    const [defaultMapFile, setDefaultMapFile] = useState<string | null>(null);
    const [settingDefaultId, setSettingDefaultId] = useState<string | null>(null);
    const isMapping = session !== null;
    const mapSave = useMapSave();
    const [isSettingHome, setIsSettingHome] = useState(false);
    const [activeTab, setActiveTab] = useState<MapTab>('maps');
    const [pinPreview, setPinPreview] = useState<{
        id: string;
        screenX: number;
        screenY: number;
    } | null>(null);
    const intervalRef = useRef<NodeJS.Timeout | null>(null);
    /**
     * When this page mounted. A session with an earlier timestamp was restored
     * from a previous visit and may be stale; one started after is live by
     * definition, so the reconciliation below must not discard it.
     */
    const mountedAtRef = useRef(Date.now());
    /** Quality analysis of the currently loaded map; null when unavailable. */
    const [mapAnalysis, setMapAnalysis] = useState<MapAnalysis | null>(null);
    const [isAnalyzing, setIsAnalyzing] = useState(false);
    const { dispatch } = useNotifications();
    const { joystickEnabled, setJoystickEnabled } = useHeader();
    const { t } = useLanguage();
    const { isConnected, listDatabaseFiles, loadDatabase, setMappingMode, setLocalizationMode, saveDatabase, deleteDatabase, getCurrentDatabase, getDefaultMap, setDefaultMap, analyzeMap, formatDatabaseInfo, } = useRosMappingServices();
    // Spatial memories
    const openaiApiKey = getConfig('openaiApiKey');
    const { memories, selectedMemoryId, setSelectedMemoryId, isLoading: memoriesLoading, isSearching, searchQuery, summary, searchMemories, clearSearch, updateMemory, deleteMemory, deleteAllMemories, refreshMemories, getImageUrl, } = useSpatialMemories({ openaiApiKey });
    const memoryPins: MemoryPin[] = useMemo(() => memories
        .filter(m => m.pose_x != null && m.pose_y != null)
        .map(m => ({
        id: m.id,
        pose_x: m.pose_x!,
        pose_y: m.pose_y!,
        zone_label: m.zone_label,
        description: m.description,
        objectCount: (m.objects || []).length,
    })), [memories]);
    // Pin preview image URL
    const [previewImageUrl, setPreviewImageUrl] = useState<string | null>(null);
    const previewMemory = useMemo(() => pinPreview ? memories.find(m => m.id === pinPreview.id) : null, [pinPreview, memories]);
    useEffect(() => {
        if (previewMemory?.image_path) {
            getImageUrl(previewMemory.image_path).then(setPreviewImageUrl);
        }
        else {
            setPreviewImageUrl(null);
        }
    }, [previewMemory, getImageUrl]);
    const handleMemoryPinClick = useCallback((id: string) => {
        return;
        setSelectedMemoryId(id);
        setActiveTab('memories');
        setPinPreview(null);
    }, [setSelectedMemoryId]);
    const handlePinHover = useCallback((pin: {
        id: string;
        screenX: number;
        screenY: number;
    } | null) => {
        setPinPreview(pin);
    }, []);
    // Manual capture placeholder - will use vision memory hook if available
    const handleManualCapture = useCallback(async () => {
        dispatch({
            type: 'ADD_NOTIFICATION',
            payload: {
                type: 'info',
                title: 'Memory Capture',
                message: 'Manual capture triggered. Enable vision memory in the AI chat for automatic capturing.',
            },
        });
    }, [dispatch]);
    // Keep the screen awake while on this page
    useWakeLock();
    useEffect(() => {
        document.title = t('pageTitles', 'maps');
    }, [t]);
    useEffect(() => {
        if (isConnected) {
            fetchMaps();
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [isConnected]);
    useEffect(() => {
        if (!session) {
            setMappingTime(0);
            return;
        }
        const tick = () => setMappingTime(Math.max(0, Math.floor((Date.now() - session.startedAt) / 1000)));
        tick();
        intervalRef.current = setInterval(tick, 1000);
        return () => {
            if (intervalRef.current) {
                clearInterval(intervalRef.current);
            }
        };
    }, [session]);
    // Reconcile the persisted mapping session with the robot. There is no service that
    // reports mapping-vs-localization mode, only the current DB name: if the robot reports
    // a different DB than the session, the session is stale — clear it. If it matches or
    // the robot is unreachable, trust the persisted state (Stop then re-saves harmlessly).
    //
    // Only sessions restored from a previous visit are checked. A session started in
    // this tab is known to be live -- we just told the robot to open that database --
    // and clearing it would strand the user with mapping running and no Stop button,
    // which is worse than briefly trusting a session the robot has since moved on from.
    useEffect(() => {
        if (!session || currentDb === null)
            return;
        // Compare on the bare filename: the robot may report either a name or a path.
        const baseName = (value: string) => value.split('/').pop() ?? value;
        const robotDb = baseName(currentDb);
        const sessionDb = baseName(session.dbFile);
        const matches = robotDb === sessionDb ||
            robotDb.endsWith(sessionDb) ||
            sessionDb.endsWith(robotDb);
        if (!matches && session.startedAt < mountedAtRef.current)
            setSession(null);
    }, [session, currentDb, setSession]);
    // Analyse whichever map is loaded. Skipped while mapping: the .db is being
    // written to, so any reading would be both misleading and immediately stale.
    useEffect(() => {
        if (!isConnected || !currentDb || isMapping) {
            setMapAnalysis(null);
            setIsAnalyzing(false);
            return;
        }
        let cancelled = false;
        setIsAnalyzing(true);
        // The service takes a filename, not a path.
        const dbFile = currentDb.split('/').pop() ?? currentDb;
        void analyzeMap(dbFile).then((result) => {
            if (cancelled)
                return;
            setMapAnalysis(result);
            setIsAnalyzing(false);
        });
        return () => { cancelled = true; };
    }, [isConnected, currentDb, isMapping, analyzeMap]);
    const formatTime = (seconds: number) => {
        const mins = Math.floor(seconds / 60);
        const secs = seconds % 60;
        return `${mins.toString().padStart(2, '0')}:${secs.toString().padStart(2, '0')}`;
    };
    const fetchMaps = async () => {
        if (!isConnected)
            return;
        setIsLoading(true);
        try {
            // Fetch both map list and current database in parallel
            const [dbFiles, currentDb] = await Promise.all([
                listDatabaseFiles(),
                getCurrentDatabase()
            ]);
            const formattedMaps = formatDatabaseInfo(dbFiles);
            const mapsWithIds = formattedMaps.map((map, index) => ({
                id: index.toString(),
                name: map.name,
                path: map.path,
                lastUpdated: map.lastModified || 'Unknown',
                size: map.size || 'Unknown',
            }));
            setLocations(mapsWithIds);
            setCurrentDb(currentDb);
            // Not part of the Promise.all above: older robots lack this service, and
            // the list should not wait on its timeout.
            void getDefaultMap().then(setDefaultMapFile);
            // Match current database to a map in the list
            if (currentDb) {
                const activeMap = mapsWithIds.find(m => m.path === currentDb || m.name === currentDb || m.path.endsWith(currentDb));
                if (activeMap) {
                    setSelectedLocation(activeMap.id);
                }
            }
        }
        catch (error) {
            console.error('Failed to fetch maps:', error);
        }
        finally {
            setIsLoading(false);
        }
    };
    const handleStartMapping = async () => {
        if (!showMapNameInput) {
            setShowMapNameInput(true);
        }
        else if (mapName.trim()) {
            try {
                const dbFileName = `${mapName.trim().replace(/\s+/g, '_')}.db`;
                await setMappingMode(dbFileName, true);
                // Adopt the new database up front. The reconciliation effect below
                // compares the session against currentDb, and the value still held here
                // is the map from before this one -- leaving it would make that effect
                // clear the session it was just given, flipping the button straight
                // back to "Start New Map" with no way to stop the mapping now running.
                setCurrentDb(dbFileName);
                setSession({ mapName: mapName.trim(), dbFile: dbFileName, startedAt: Date.now() });
                setShowMapNameInput(false);
                // Pick up the robot's own view of the database in the background, so
                // the list and the active-map highlight catch up too.
                fetchMaps();
            }
            catch (error) {
                console.error('Failed to start mapping:', error);
            }
        }
    };
    const handleStopMapping = async () => {
        const saved = await mapSave.run(session?.mapName ?? mapName, async () => {
            await saveDatabase();
            await setLocalizationMode();
        }, () => {
            setSession(null);
            setMapName('');
        });
        if (!saved)
            return;
        setTimeout(() => {
            fetchMaps();
        }, 1000);
    };
    const handleLoadMap = async (mapId: string, mapPath: string, mapName: string) => {
        try {
            setLoadingMapId(mapId);
            // First load the database
            await loadDatabase(mapPath, false);
            // Then switch to localization mode
            await setLocalizationMode();
            // Mark as selected
            setSelectedLocation(mapId);
            // Point currentDb at the map just loaded. Everything keyed off it —
            // notably the quality analysis — would otherwise keep describing the
            // previous map, since nothing else refreshes it on this path.
            setCurrentDb(mapPath);
            // Show success notification
            dispatch({
                type: 'ADD_NOTIFICATION',
                payload: {
                    type: 'success',
                    title: t('mapsPage', 'mapLoaded'),
                    message: t('mapsPage', 'mapLoadedMessage').replace('{name}', mapName),
                },
            });
        }
        catch (error) {
            console.error('Failed to load map:', error);
            dispatch({
                type: 'ADD_NOTIFICATION',
                payload: {
                    type: 'error',
                    title: t('mapsPage', 'failedToLoadMap'),
                    message: t('mapsPage', 'couldNotLoadMap').replace('{name}', mapName),
                },
            });
        }
        finally {
            setLoadingMapId(null);
        }
    };
    const handleResumeMapping = async (mapId: string, mapPath: string, name: string) => {
        try {
            setResumingMapId(mapId);
            await setMappingMode(mapPath, false, {
                successTitle: t('mapsPage', 'mappingResumed'),
                successMessage: t('mapsPage', 'mappingResumedMessage').replace('{name}', name),
            });
            // Adopt the resumed database before setting the session, so the
            // reconciliation effect does not see a session that disagrees with a
            // currentDb still pointing at the previously loaded map.
            setCurrentDb(mapPath);
            setSession({ mapName: name, dbFile: mapPath, startedAt: Date.now() });
            setSelectedLocation(mapId);
            setShowMapNameInput(false);
            setMapName('');
        }
        catch (error) {
            console.error('Failed to resume mapping:', error);
        }
        finally {
            setResumingMapId(null);
            setShowResumeConfirm(null);
        }
    };
    const handleSetDefaultMap = async (mapId: string, mapPath: string, mapName: string) => {
        setSettingDefaultId(mapId);
        try {
            await setDefaultMap(mapPath);
            setDefaultMapFile(mapPath);
            dispatch({
                type: 'ADD_NOTIFICATION',
                payload: {
                    type: 'success',
                    title: t('mapsPage', 'defaultMapSet'),
                    message: t('mapsPage', 'defaultMapSetMessage').replace('{name}', mapName),
                },
            });
        }
        catch (error) {
            dispatch({
                type: 'ADD_NOTIFICATION',
                payload: {
                    type: 'error',
                    title: t('mapsPage', 'failedToSetDefaultMap'),
                    message: error instanceof Error ? error.message : String(error),
                },
            });
        }
        finally {
            setSettingDefaultId(null);
        }
    };
    const renderDefaultMapButton = (location: MapLocation) => {
        const isDefault = defaultMapFile === location.path;
        return (<button className={`p-1.5 rounded transition-colors duration-200 disabled:cursor-not-allowed ${isDefault
                ? 'text-amber-500 dark:text-amber-400'
                : 'text-gray-500 dark:text-gray-400 hover:text-amber-500 dark:hover:text-amber-400 hover:bg-amber-50 dark:hover:bg-amber-900/20 disabled:opacity-50'}`} disabled={isDefault || !isConnected || settingDefaultId !== null} onClick={(e) => {
                e.stopPropagation();
                handleSetDefaultMap(location.id, location.path, location.name);
            }} title={isDefault ? t('mapsPage', 'defaultMap') : t('mapsPage', 'setDefaultMap')}>
        {settingDefaultId === location.id ? (<RefreshCw className="w-3.5 h-3.5 animate-spin"/>) : (<Star className={`w-3.5 h-3.5 ${isDefault ? 'fill-current' : ''}`}/>)}
      </button>);
    };
    const handleDeleteMap = async (mapId: string, mapPath: string, mapName: string) => {
        try {
            setDeletingMapId(mapId);
            await deleteDatabase(mapPath);
            // If the deleted map was selected, clear selection
            if (selectedLocation === mapId) {
                setSelectedLocation(null);
            }
            // Refresh the maps list
            setTimeout(() => {
                fetchMaps();
            }, 500);
        }
        catch (error) {
            console.error('Failed to delete map:', error);
            dispatch({
                type: 'ADD_NOTIFICATION',
                payload: {
                    type: 'error',
                    title: t('mapsPage', 'failedToDeleteMap'),
                    message: t('mapsPage', 'couldNotDeleteMap').replace('{name}', mapName),
                },
            });
        }
        finally {
            setDeletingMapId(null);
            setShowDeleteConfirm(null);
        }
    };
    return (<div className="w-full h-full flex flex-col">
      {/* Header */}
      <div className="px-4 pt-4 pb-2 flex-shrink-0">
        <h1 className="text-2xl font-bold text-gray-800 dark:text-white">
          {t('mapsPage', 'pageTitle')}
        </h1>
        <p className="text-sm text-gray-600 dark:text-gray-400">
          {t('mapsPage', 'pageSubtitle')}
        </p>
      </div>

      {/* Main Content Area - Dynamic Layout */}
      <div className="flex-1 px-4 pb-4 min-h-0">
        <div className="h-full bg-white/5 dark:bg-botbot-darker/50 backdrop-blur-sm rounded-lg p-4">
          {/* Fractions rather than percentages, so the gaps come out of the
              columns instead of pushing the grid past its container */}
          <div className={`h-full grid grid-cols-1 gap-4 transition-all duration-300 ${
            leftPanelCollapsed
              ? 'lg:grid-cols-[minmax(0,7fr)_minmax(0,3fr)]'
              : 'lg:grid-cols-[minmax(0,2fr)_minmax(0,5fr)_minmax(0,3fr)]'
          }`}>
            
            {/* New Left Column - Camera & Controls (20%) */}
            <div className={`relative flex-col min-h-0 h-full transition-all duration-300 ${leftPanelCollapsed ? 'hidden' : 'flex'}`}>
              {/* Collapse button */}
              <button onClick={() => setLeftPanelCollapsed(true)} className="absolute -right-4 top-1/2 transform -translate-y-1/2 z-10 bg-gray-100 dark:bg-botbot-darkest hover:bg-gray-200 dark:hover:bg-botbot-darker rounded-full p-2 shadow-lg transition-all duration-200" title={t('mapsPage', 'hidePanel')}>
                <ChevronLeft className="w-6 h-6 text-gray-600 dark:text-gray-400"/>
              </button>

              {/* Panel Content */}
              <div className="flex flex-col h-full space-y-4">
                {/* Camera Feed */}
                <div className="flex-shrink-0">
                  <h3 className="text-sm font-medium text-gray-700 dark:text-gray-300 mb-2">{t('mapsPage', 'liveCamera')}</h3>
                  <div className="bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg overflow-hidden aspect-video">
                    <RosCameraImg cameraType="camera" width={320} height={180}/>
                  </div>
                </div>

                {/* Joystick Toggle */}
                <div className="flex-shrink-0">
                  <button onClick={() => setShowJoysticks(!showJoysticks)} className={`w-full flex items-center justify-center gap-2 px-3 py-2 rounded-lg transition-all duration-200 ${showJoysticks
            ? 'bg-blue-500 text-white hover:bg-blue-600'
            : 'bg-gray-100 dark:bg-botbot-darkest text-gray-700 dark:text-gray-300 hover:bg-gray-200 dark:hover:bg-botbot-darker'}`}>
                    <Gamepad2 className="w-4 h-4"/>
                    <span className="text-sm font-medium">
                      {showJoysticks ? t('mapsPage', 'hide') : t('mapsPage', 'show')} Joysticks
                    </span>
                  </button>
                </div>
              </div>
            </div>

            {/* Center Column - Map Visualizer (50%) */}
            <div className="relative flex flex-col min-h-0 h-full">
              {/* Expand button - only shows when panel is collapsed */}
              {leftPanelCollapsed && (<button onClick={() => setLeftPanelCollapsed(false)} className="absolute -left-4 top-1/2 transform -translate-y-1/2 z-10 bg-gray-100 dark:bg-botbot-darkest hover:bg-gray-200 dark:hover:bg-botbot-darker rounded-full p-2 shadow-lg transition-all duration-200" title={t('mapsPage', 'showControlPanel')}>
                  <ChevronRight className="w-6 h-6 text-gray-600 dark:text-gray-400"/>
                </button>)}
              <div className="flex items-center justify-between mb-3 flex-shrink-0">
                <h2 className="text-lg font-semibold text-gray-800 dark:text-white flex items-center gap-2">
                  <MapPin className="w-5 h-5"/>
                  {t('mapsPage', 'mapViewer')}
                </h2>
                <div className="flex items-center gap-3">
                  <div className="text-sm text-gray-600 dark:text-gray-400">
                    {selectedLocation
            ? locations.find(l => l.id === selectedLocation)?.name
            : t('mapsPage', 'currentMap')}
                  </div>
                  <Link href="/map-edit" className="flex items-center gap-1.5 px-3 py-1.5 text-xs font-medium bg-blue-500 hover:bg-blue-600 text-white rounded-md transition-colors duration-200" title={t('mapsPage', 'editMap')}>
                    <Edit className="w-3.5 h-3.5"/>
                    {t('mapsPage', 'editMap')}
                  </Link>
                </div>
              </div>
              <div className="flex-1 min-h-0 bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg overflow-hidden relative">
                <SimpleMapView className="w-full h-full" isMapping={isMapping} isSettingHome={isSettingHome} onHomeSet={(position) => {
            // Toggle home setting mode when button is clicked
            if (position.x === 0 && position.y === 0 && position.theta === 0) {
                // Button clicked or cancelled
                if (!isSettingHome) {
                    setIsSettingHome(true);
                    dispatch({
                        type: 'ADD_NOTIFICATION',
                        payload: {
                            type: 'info',
                            title: t('mapsPage', 'setHomePosition'),
                            message: t('mapsPage', 'setHomePositionHint'),
                        },
                    });
                }
                else {
                    setIsSettingHome(false);
                }
            }
            else {
                // Home position was set
                setIsSettingHome(false);
            }
        }} memoryPins={undefined} selectedMemoryId={selectedMemoryId} onMemoryPinClick={handleMemoryPinClick} onPinHover={handlePinHover}/>
                {/* Pin Preview Popup */}
                {pinPreview && previewMemory && (<MemoryPinPreview description={previewMemory.description} zone_label={previewMemory.zone_label} objectCount={(previewMemory.objects || []).length} imageUrl={previewImageUrl} position={{ x: pinPreview.screenX, y: pinPreview.screenY }} onClose={() => setPinPreview(null)}/>)}
              </div>
            </div>

            {/* Right Column - Controls and Location List (30%) */}
            <div className="flex flex-col min-h-0 h-full">

              {/* Tab Slider — only when there is more than one tab to pick */}
              {(false || false) && (<MapTabSlider activeTab={activeTab} onTabChange={setActiveTab}/>)}

              {activeTab === 'maps' ? (<>
              {/* Mapping Control */}
              <div className="mb-4 flex-shrink-0">
                <h3 className="text-sm font-medium text-gray-700 dark:text-gray-300 mb-3">
                  {t('mapsPage', 'mappingControl')}
                </h3>
                <div className="space-y-3">
                  {/* Map Name Input - Shows when Start Mapping is clicked */}
                  {showMapNameInput && !isMapping && (<div className="animate-in fade-in slide-in-from-top-2 duration-300">
                      <input type="text" value={mapName} onChange={(e) => setMapName(e.target.value)} onKeyDown={(e) => {
                    if (e.key === 'Enter' && mapName.trim()) {
                        handleStartMapping();
                    }
                }} placeholder={t('mapsPage', 'enterMapName')} className="w-full px-3 py-2 text-sm bg-white dark:bg-botbot-darker border border-gray-300 dark:border-gray-600 rounded-lg focus:outline-none focus:ring-2 focus:ring-blue-500 dark:focus:ring-blue-400 text-gray-900 dark:text-white placeholder-gray-500 dark:placeholder-gray-400" autoFocus/>
                    </div>)}

                  {/* Mapping Timer - Shows when mapping is active */}
                  {isMapping && mapSave.isSaving && (<div className="bg-amber-50 dark:bg-amber-900/20 border border-amber-200 dark:border-amber-800 rounded-lg px-3 py-2">
                      <div className="flex items-center gap-2 min-w-0">
                        <Loader2 className="w-4 h-4 text-amber-600 dark:text-amber-400 animate-spin flex-shrink-0"/>
                        <span className="text-sm font-medium text-amber-900 dark:text-amber-100 truncate">
                          {t('mapsPage', 'savingLabel')}{session?.mapName ?? mapName}
                        </span>
                      </div>
                    </div>)}
                  {isMapping && !mapSave.isSaving && (<div className="animate-in fade-in slide-in-from-top-2 duration-300 bg-blue-50 dark:bg-blue-900/20 border border-blue-200 dark:border-blue-800 rounded-lg px-3 py-2">
                      <div className="flex items-center justify-between">
                        <div className="flex items-center gap-2">
                          <Clock className="w-4 h-4 text-blue-600 dark:text-blue-400"/>
                          <span className="text-sm font-medium text-blue-900 dark:text-blue-100">
                            {t('mapsPage', 'mapping')}{session?.mapName ?? mapName}
                          </span>
                        </div>
                        <span className="text-sm font-mono text-blue-700 dark:text-blue-300">
                          {formatTime(mappingTime)}
                        </span>
                      </div>
                    </div>)}

                  {/* Main Mapping Button */}
                  <button onClick={isMapping ? handleStopMapping : handleStartMapping} disabled={mapSave.isSaving} aria-busy={mapSave.isSaving} className={`w-full flex items-center justify-center gap-2 px-4 py-2.5 rounded-lg transition-all duration-300 font-medium text-sm ${mapSave.isSaving
                ? 'bg-amber-500 text-white shadow-md cursor-wait'
                : isMapping
                ? 'bg-red-500 hover:bg-red-600 text-white shadow-lg hover:shadow-xl transform hover:scale-[1.02]'
                : showMapNameInput && mapName.trim()
                    ? 'bg-green-500 hover:bg-green-600 text-white shadow-lg hover:shadow-xl transform hover:scale-[1.02]'
                    : 'bg-blue-500 hover:bg-blue-600 text-white shadow-md hover:shadow-lg'}`}>
                    {mapSave.isSaving ? (<>
                        <Loader2 className="w-4 h-4 animate-spin"/>
                        <span>{t('mapsPage', 'savingMap')}</span>
                      </>) : isMapping ? (<>
                        <Square className="w-4 h-4"/>
                        <span>{t('mapsPage', 'stopMapping')}</span>
                      </>) : showMapNameInput && mapName.trim() ? (<>
                        <Play className="w-4 h-4"/>
                        <span>{t('mapsPage', 'startMapping')}</span>
                      </>) : (<>
                        <Play className="w-4 h-4"/>
                        <span>{t('mapsPage', 'startNewMap')}</span>
                      </>)}
                  </button>

                  {/* Cancel button - Shows when name input is visible */}
                  {showMapNameInput && !isMapping && (<button onClick={() => {
                    setShowMapNameInput(false);
                    setMapName('');
                }} className="w-full px-3 py-1.5 text-xs font-medium text-gray-600 dark:text-gray-400 hover:text-gray-800 dark:hover:text-gray-200 transition-colors duration-200">
                      {t('mapsPage', 'cancel')}
                    </button>)}
                </div>
              </div>

              {/* Quality of the loaded map. Hidden while mapping, when the
                database is still being written and any reading would be
                stale on arrival. */}
              {isConnected && currentDb && !isMapping && (<div className="mb-4 flex-shrink-0">
                  <MapQualityPanel analysis={mapAnalysis} isLoading={isAnalyzing}/>
                </div>)}

              {/* Locations Table */}
              <div className="flex-1 min-h-0 flex flex-col">
                <div className="flex items-center justify-between mb-3">
                  <h3 className="text-sm font-medium text-gray-700 dark:text-gray-300">
                    {t('mapsPage', 'availableMaps')}
                  </h3>
                  <button onClick={fetchMaps} disabled={!isConnected || isLoading} className="p-1.5 text-gray-600 dark:text-gray-400 hover:text-gray-800 dark:hover:text-gray-200 hover:bg-gray-100 dark:hover:bg-botbot-darkest/80 rounded transition-all duration-200 disabled:opacity-50 disabled:cursor-not-allowed" title={t('mapsPage', 'refreshMapsList')}>
                    <RefreshCw className={`w-4 h-4 ${isLoading ? 'animate-spin' : ''}`}/>
                  </button>
                </div>
                <div className="flex-1 bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg p-3 overflow-hidden">
                  {!isConnected ? (<div className="h-full flex items-center justify-center">
                      <p className="text-sm text-gray-500 dark:text-gray-400">
                        {t('mapsPage', 'connectToView')}
                      </p>
                    </div>) : isLoading && locations.length === 0 ? (<div className="h-full flex items-center justify-center">
                      <RefreshCw className="w-5 h-5 animate-spin text-gray-500 dark:text-gray-400"/>
                    </div>) : locations.length === 0 ? (<div className="h-full flex items-center justify-center">
                      <p className="text-sm text-gray-500 dark:text-gray-400">
                        {t('mapsPage', 'noMapsAvailable')}
                      </p>
                    </div>) : (<div className="h-full overflow-y-auto custom-scrollbar">
                      <div className="space-y-2">
                        {locations.map((location) => (<div key={location.id} className={`p-3 rounded-lg border transition-all duration-200 ${loadingMapId === location.id
                        ? 'border-yellow-500 bg-yellow-50 dark:bg-yellow-900/20 cursor-wait'
                        : selectedLocation === location.id
                            ? 'border-blue-500 bg-blue-50 dark:bg-blue-900/20 cursor-pointer'
                            : 'border-gray-200 dark:border-gray-700 bg-white dark:bg-botbot-darker/50 hover:border-gray-300 dark:hover:border-gray-600 cursor-pointer'}`} onClick={() => {
                        if (isMapping || loadingMapId || selectedLocation === location.id)
                            return;
                        handleLoadMap(location.id, location.path, location.name);
                    }}>
                            <div className="flex items-center justify-between gap-2">
                              <div className="flex-1 min-w-0">
                                <div className="flex items-center gap-2 min-w-0">
                                  <h4 className="text-sm font-medium text-gray-900 dark:text-white truncate">
                                    {location.name}
                                  </h4>
                                  {defaultMapFile === location.path && (<span className="flex-shrink-0 px-1.5 py-0.5 text-[10px] font-medium rounded bg-amber-100 dark:bg-amber-900/30 text-amber-700 dark:text-amber-300">
                                      {t('mapsPage', 'defaultBadge')}
                                    </span>)}
                                </div>
                                <p className="text-xs text-gray-500 dark:text-gray-400 mt-1">
                                  {location.path}
                                </p>
                              </div>
                              <div className="flex items-center gap-1 flex-shrink-0">
                                {deletingMapId === location.id ? (<div className="flex items-center gap-2 px-3 py-1.5">
                                    <RefreshCw className="w-3 h-3 animate-spin text-red-600 dark:text-red-400"/>
                                    <span className="text-xs font-medium text-red-700 dark:text-red-300">
                                      {t('mapsPage', 'deleting')}
                                    </span>
                                  </div>) : loadingMapId === location.id ? (<div className="flex items-center gap-2 px-3 py-1.5">
                                    <RefreshCw className="w-3 h-3 animate-spin text-yellow-600 dark:text-yellow-400"/>
                                    <span className="text-xs font-medium text-yellow-700 dark:text-yellow-300">
                                      {t('mapsPage', 'loading')}
                                    </span>
                                  </div>) : resumingMapId === location.id ? (<div className="flex items-center gap-2 px-3 py-1.5">
                                    <RefreshCw className="w-3 h-3 animate-spin text-green-600 dark:text-green-400"/>
                                    <span className="text-xs font-medium text-green-700 dark:text-green-300">
                                      {t('mapsPage', 'resuming')}
                                    </span>
                                  </div>) : selectedLocation === location.id ? (<>
                                    <div className="flex items-center gap-1 px-3 py-1.5 bg-blue-500 text-white rounded-md">
                                      <CheckCircle className="w-3 h-3"/>
                                      <span className="text-xs font-medium">{t('mapsPage', 'active')}</span>
                                    </div>
                                    {!isMapping && (<button className="p-1.5 text-gray-500 dark:text-gray-400 hover:text-green-600 dark:hover:text-green-400 hover:bg-green-50 dark:hover:bg-green-900/20 rounded transition-colors duration-200 disabled:opacity-50 disabled:cursor-not-allowed" disabled={!isConnected} onClick={(e) => {
                                e.stopPropagation();
                                handleResumeMapping(location.id, location.path, location.name);
                            }} title={t('mapsPage', 'resumeMapping')}>
                                        <CirclePlay className="w-3.5 h-3.5"/>
                                      </button>)}
                                    {renderDefaultMapButton(location)}
                                    <button className="p-1.5 text-gray-500 dark:text-gray-400 hover:text-red-600 dark:hover:text-red-400 hover:bg-red-50 dark:hover:bg-red-900/20 rounded transition-colors duration-200" onClick={(e) => {
                            e.stopPropagation();
                            setShowDeleteConfirm(location.id);
                        }} title={t('mapsPage', 'deleteMap')}>
                                      <Trash2 className="w-3.5 h-3.5"/>
                                    </button>
                                  </>) : (<>
                                    {!isMapping && (<button className="p-1.5 text-gray-500 dark:text-gray-400 hover:text-green-600 dark:hover:text-green-400 hover:bg-green-50 dark:hover:bg-green-900/20 rounded transition-colors duration-200 disabled:opacity-50 disabled:cursor-not-allowed" disabled={!isConnected} onClick={(e) => {
                                e.stopPropagation();
                                setShowResumeConfirm(location.id);
                            }} title={t('mapsPage', 'resumeMapping')}>
                                        <CirclePlay className="w-3.5 h-3.5"/>
                                      </button>)}
                                    <button className="px-3 py-1.5 text-xs font-medium rounded-md bg-gray-100 dark:bg-botbot-darkest text-gray-700 dark:text-gray-300 hover:bg-gray-200 dark:hover:bg-botbot-darkest/80 transition-colors duration-200 disabled:opacity-50 disabled:cursor-not-allowed" disabled={isMapping} onClick={(e) => {
                            e.stopPropagation();
                            handleLoadMap(location.id, location.path, location.name);
                        }}>
                                      {t('mapsPage', 'loadMap')}
                                    </button>
                                    {renderDefaultMapButton(location)}
                                    <button className="p-1.5 text-gray-500 dark:text-gray-400 hover:text-red-600 dark:hover:text-red-400 hover:bg-red-50 dark:hover:bg-red-900/20 rounded transition-colors duration-200" onClick={(e) => {
                            e.stopPropagation();
                            setShowDeleteConfirm(location.id);
                        }} title={t('mapsPage', 'deleteMap')}>
                                      <Trash2 className="w-3.5 h-3.5"/>
                                    </button>
                                  </>)}
                              </div>
                            </div>

                            {/* Delete Confirmation Dialog */}
                            {showDeleteConfirm === location.id && (<div className="mt-3 p-3 bg-red-50 dark:bg-red-900/20 border border-red-200 dark:border-red-800 rounded-lg">
                                <div className="flex items-start gap-2 mb-3">
                                  <AlertTriangle className="w-4 h-4 text-red-600 dark:text-red-400 mt-0.5"/>
                                  <div className="flex-1">
                                    <p className="text-sm font-medium text-red-900 dark:text-red-100">
                                      {t('mapsPage', 'deleteConfirm').replace('{name}', location.name)}
                                    </p>
                                    <p className="text-xs text-red-700 dark:text-red-300 mt-1">
                                      {t('mapsPage', 'cannotBeUndone')}
                                    </p>
                                  </div>
                                </div>
                                <div className="flex gap-2">
                                  <button onClick={(e) => {
                            e.stopPropagation();
                            handleDeleteMap(location.id, location.path, location.name);
                        }} className="flex-1 px-3 py-1.5 text-xs font-medium bg-red-600 hover:bg-red-700 text-white rounded-md transition-colors duration-200">
                                    {t('mapsPage', 'delete')}
                                  </button>
                                  <button onClick={(e) => {
                            e.stopPropagation();
                            setShowDeleteConfirm(null);
                        }} className="flex-1 px-3 py-1.5 text-xs font-medium bg-gray-200 dark:bg-botbot-darkest hover:bg-gray-300 dark:hover:bg-botbot-darker text-gray-700 dark:text-gray-300 rounded-md transition-colors duration-200">
                                    {t('mapsPage', 'cancel')}
                                  </button>
                                </div>
                              </div>)}

                            {/* Resume Mapping Confirmation Dialog */}
                            {showResumeConfirm === location.id && (<div className="mt-3 p-3 bg-amber-50 dark:bg-amber-900/20 border border-amber-200 dark:border-amber-800 rounded-lg">
                                <div className="flex items-start gap-2 mb-3">
                                  <AlertTriangle className="w-4 h-4 text-amber-600 dark:text-amber-400 mt-0.5"/>
                                  <div className="flex-1">
                                    <p className="text-sm font-medium text-amber-900 dark:text-amber-100">
                                      {t('mapsPage', 'resumeConfirm').replace('{name}', location.name)}
                                    </p>
                                    <p className="text-xs text-amber-700 dark:text-amber-300 mt-1">
                                      {t('mapsPage', 'resumePoseJumpNotice')}
                                    </p>
                                  </div>
                                </div>
                                <div className="flex gap-2">
                                  <button onClick={(e) => {
                            e.stopPropagation();
                            handleResumeMapping(location.id, location.path, location.name);
                        }} className="flex-1 px-3 py-1.5 text-xs font-medium bg-green-600 hover:bg-green-700 text-white rounded-md transition-colors duration-200">
                                    {t('mapsPage', 'resume')}
                                  </button>
                                  <button onClick={(e) => {
                            e.stopPropagation();
                            setShowResumeConfirm(null);
                        }} className="flex-1 px-3 py-1.5 text-xs font-medium bg-gray-200 dark:bg-botbot-darkest hover:bg-gray-300 dark:hover:bg-botbot-darker text-gray-700 dark:text-gray-300 rounded-md transition-colors duration-200">
                                    {t('mapsPage', 'cancel')}
                                  </button>
                                </div>
                              </div>)}
                          </div>))}
                      </div>
                    </div>)}
                </div>
              </div>
              </>) :
            null}
            </div>
          </div>
        </div>
      </div>

      {/* Joysticks Overlay */}
      {showJoysticks && (<JoysticksWrapper enabled={showJoysticks}/>)}

      <MapSavePopup status={mapSave.status} mapName={mapSave.mapName} error={mapSave.error} startedAt={mapSave.startedAt} onClose={mapSave.dismiss} onRetry={handleStopMapping}/>
    </div>);
}
