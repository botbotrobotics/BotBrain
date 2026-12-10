'use client';
import React, { useState, useCallback, useEffect, useMemo } from 'react';
import Image from 'next/image';
import { useRouter } from 'next/navigation';
import NavMenu from './nav-menu';
import TabsMenu from './nav/TabsMenu';
import { RobotModeHint } from './robot-command-bar';
import { useHeader } from '../contexts/HeaderContext';
import { useTheme } from '@/contexts/ThemeContext';
import { Bot, Battery, BatteryCharging, Wifi, WifiOff, Loader2, Clock, UploadCloud, DownloadCloud, Smartphone, Radio, Globe, ChevronDown, Plus, Star, Check, AlertTriangle, Signal, Zap } from 'lucide-react';
import { useRobotConnection } from '../contexts/RobotConnectionContext';
import useThrottledBatteryState from '@/hooks/ros/useThrottledBatteryState';
import useNetworkMetrics from '@/hooks/ros/useNetworkMetrics';
import useNetworkModeStatus from '@/hooks/ros/useNetworkModeStatus';
import { formatLatency, formatDataRate } from '@/utils/format-utils';
import RobotConnectionPopup from './robot-connection-popup';
import ConnectedClientsDropdown from './header/ConnectedClientsDropdown';
import { useLanguage } from '@/contexts/LanguageContext';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { Database } from '@/types/database.types';
import { DropdownMenu, DropdownMenuContent, DropdownMenuItem, DropdownMenuLabel, DropdownMenuSeparator, DropdownMenuTrigger, } from '@/components/ui/dropdown-menu';
type UserProfile = Database['public']['Tables']['user_profiles']['Row'];
type Robot = Database['public']['Tables']['robots']['Row'];
// Module-level cache: every section layout mounts its own RobotHeader, so the
// header remounts on each navigation. Without this, each page swap re-fires
// the user_profiles and robots queries. Cache hits paint instantly; entries
// older than the TTL refresh in the background.
const HEADER_CACHE_TTL_MS = 30000;
let profileCache: {
    userId: string;
    data: UserProfile;
    at: number;
} | null = null;
let robotsCache: {
    userId: string;
    data: Robot[];
    at: number;
} | null = null;
export default function RobotHeader() {
    const router = useRouter();
    const { themeColor } = useTheme();
    const { connection, connectionStatus, lastError, connectToRobotWithInfo, disconnectRobot } = useRobotConnection();
    const { extrasBarVisible, setExtrasBarVisible } = useHeader();
    const batteryState = useThrottledBatteryState(); // Using throttled version to reduce CPU cycles
    const networkMetrics = useNetworkMetrics(1000); // Update every second
    const networkModeStatus = useNetworkModeStatus();
    const { t } = useLanguage();
    const { user, supabase } = useSupabase();
    // User profile state
    const [userProfile, setUserProfile] = useState<UserProfile | null>(null);
    // Dark mode detection
    const [isDarkMode, setIsDarkMode] = useState(false);
    // Robot list for dropdown
    const [robots, setRobots] = useState<Robot[]>([]);
    const [loadingRobots, setLoadingRobots] = useState(false);
    // Easter egg states
    const [_clickCount, setClickCount] = useState(0);
    const [clickTimes, setClickTimes] = useState<number[]>([]);
    const [showEasterEgg, setShowEasterEgg] = useState(false);
    // Connection popup state
    const [showConnectionPopup, setShowConnectionPopup] = useState(false);
    // Connection status animation
    const [showConnectionStatus, setShowConnectionStatus] = useState(false);
    const [connectionStatusMessage, setConnectionStatusMessage] = useState('');
    const [isConnectionError, setIsConnectionError] = useState(false);
    // Detect dark mode
    useEffect(() => {
        const checkDarkMode = () => {
            setIsDarkMode(document.documentElement.classList.contains('dark'));
        };
        checkDarkMode();
        // Watch for theme changes
        const observer = new MutationObserver(checkDarkMode);
        observer.observe(document.documentElement, {
            attributes: true,
            attributeFilter: ['class']
        });
        return () => observer.disconnect();
    }, []);
    // Fetch user profile on mount
    useEffect(() => {
        const fetchUserProfile = async () => {
            if (!user || !supabase)
                return;
            try {
                const { data: profile } = await supabase
                    .from('user_profiles')
                    .select('*')
                    .eq('user_id', user.id)
                    .single();
                if (profile) {
                    setUserProfile(profile);
                    profileCache = { userId: user.id, data: profile, at: Date.now() };
                }
            }
            catch (error) {
                console.error('Error fetching user profile:', error);
            }
        };
        if (!user || !supabase)
            return;
        if (profileCache && profileCache.userId === user.id) {
            setUserProfile(profileCache.data);
            if (Date.now() - profileCache.at < HEADER_CACHE_TTL_MS)
                return;
        }
        fetchUserProfile();

        // Settings writes the profile straight to the database, but this
        // header stays mounted across navigation and its effect only depends
        // on [user, supabase] — neither of which ever changes here. Without
        // this listener a preference like "Hide BotBot Logo" only took effect
        // after a full reload. The cache is cleared first so the refetch is
        // not served a stale hit.
        const onProfileUpdated = () => {
            profileCache = null;
            fetchUserProfile();
        };
        window.addEventListener('botbrain:profile-updated', onProfileUpdated);
        return () => window.removeEventListener('botbrain:profile-updated', onProfileUpdated);
    }, [user, supabase]);
    // Fetch robots for dropdown
    useEffect(() => {
        // background = we already painted from cache; refresh without the spinner
        const fetchRobots = async (background: boolean) => {
            if (!user || !supabase)
                return;
            if (!background)
                setLoadingRobots(true);
            try {
                const { data, error } = await supabase
                    .from('robots')
                    .select('*')
                    .order('is_favorite', { ascending: false })
                    .order('name', { ascending: true });
                if (error)
                    throw error;
                setRobots(data || []);
                robotsCache = { userId: user.id, data: data || [], at: Date.now() };
            }
            catch (error) {
                console.error('Error fetching robots:', error);
            }
            finally {
                if (!background)
                    setLoadingRobots(false);
            }
        };
        if (!user || !supabase)
            return;
        const cached = robotsCache && robotsCache.userId === user.id ? robotsCache : null;
        if (cached) {
            setRobots(cached.data);
            if (Date.now() - cached.at < HEADER_CACHE_TTL_MS)
                return;
        }
        fetchRobots(!!cached);
    }, [user, supabase]);
    // Monitor connection status changes
    useEffect(() => {
        // When connection status changes, show a status indicator
        if (connectionStatus === 'connected') {
            const robotName = connection.connectedRobot?.name || 'robot';
            setConnectionStatusMessage(t('robotHeader', 'connectedToRobot').replace('{name}', robotName));
            setIsConnectionError(false);
            setShowConnectionStatus(true);
        }
        else if (connectionStatus === 'error') {
            setConnectionStatusMessage(lastError || t('robotHeader', 'connectionFailed'));
            setIsConnectionError(true);
            setShowConnectionStatus(true);
        }
        else if (connectionStatus === 'connecting') {
            setConnectionStatusMessage(t('robotHeader', 'connectingToRobot'));
            setIsConnectionError(false);
            setShowConnectionStatus(true);
        }
        // Hide after 3 seconds if not connecting
        if (connectionStatus !== 'connecting') {
            const timer = setTimeout(() => {
                setShowConnectionStatus(false);
            }, 3000);
            return () => clearTimeout(timer);
        }
    }, [connectionStatus, lastError, connection.online]);
    // Prevent default behavior on logo
    useEffect(() => {
        const logoElement = document.getElementById('logo-easter-egg');
        if (logoElement) {
            const preventEvent = (e: Event) => {
                e.preventDefault();
            };
            logoElement.addEventListener('mousedown', preventEvent);
            logoElement.addEventListener('focus', preventEvent);
            return () => {
                logoElement.removeEventListener('mousedown', preventEvent);
                logoElement.removeEventListener('focus', preventEvent);
            };
        }
    }, []);
    const imgPath = `/botbot-logo${isDarkMode ? '-white' : ''}.png`;
    // Easter egg click handler
    const handleLogoClick = useCallback(() => {
        const currentTime = Date.now();
        const newClickTimes = [...clickTimes, currentTime].filter(time => currentTime - time < 10000 // Only keep clicks within last 10 seconds
        );
        setClickTimes(newClickTimes);
        setClickCount(newClickTimes.length);
        if (newClickTimes.length >= 5) {
            setShowEasterEgg(true);
            setClickTimes([]);
            setClickCount(0);
            // Hide the easter egg after 4 seconds
            setTimeout(() => {
                setShowEasterEgg(false);
            }, 4000);
        }
    }, [clickTimes]);
    // Navigate to fleet page
    const openFleetPage = () => {
        router.push('/fleet');
    };
    // Handle robot connection from dropdown
    const handleConnectRobot = async (robot: Robot) => {
        try {
            await connectToRobotWithInfo(robot);
        }
        catch (error) {
            console.error('Failed to connect to robot:', error);
        }
    };
    // Handle disconnect
    const handleDisconnectRobot = () => {
        disconnectRobot();
    };
    // Calculate battery percentage with memoization to prevent unnecessary re-renders
    const batteryPercentage = useMemo(() => {
        return connection.online ? Math.round(batteryState.percentage * 100) : 0;
    }, [connection.online, batteryState.percentage]);
    // Charging detection comes from the battery message's own
    // power_supply_status (1 = charging, per sensor_msgs/BatteryState).
    const isCharging = batteryState.power_supply_status === 1;
    // Get connection icon based on network mode and connection status
    const getConnectionIcon = (size: 'sm' | 'md' = 'md') => {
        const cls = size === 'sm' ? 'h-3.5 w-3.5' : 'h-4 w-4';
        if (connectionStatus === 'connecting') {
            return <Loader2 className={`${cls} text-purple-600 dark:text-purple-400 animate-spin`}/>;
        }
        if (connectionStatus !== 'connected') {
            return <WifiOff className={`${cls} text-red-500`}/>;
        }
        switch (networkModeStatus.mode) {
            case 'wifi':
                return <Wifi className={`${cls} text-green-600 dark:text-green-500`}/>;
            case '4g':
                return <Smartphone className={`${cls} text-blue-600 dark:text-blue-500`}/>;
            case 'hotspot':
                return <Radio className={`${cls} text-orange-600 dark:text-orange-500`}/>;
            case 'offline':
            default:
                return <Globe className={`${cls} text-gray-500 dark:text-gray-400`}/>;
        }
    };
    // Get full connection status text with robot name (for larger screens)
    const getConnectionTextFull = () => {
        if (connection.connectedRobot && connection.online) {
            return t('robotHeader', 'connectedTo').replace('{name}', connection.connectedRobot.name);
        }
        switch (connectionStatus) {
            case 'connected':
                return t('robotHeader', 'connected');
            case 'connecting':
                return t('robotHeader', 'connecting');
            case 'error':
            case 'idle':
            default:
                return t('robotHeader', 'disconnected');
        }
    };
    // Get short connection status text - just robot name when connected (for smaller screens)
    const getConnectionTextShort = () => {
        if (connection.connectedRobot && connection.online) {
            return connection.connectedRobot.name;
        }
        switch (connectionStatus) {
            case 'connected':
                return t('robotHeader', 'connected');
            case 'connecting':
                return t('robotHeader', 'connecting');
            case 'error':
            case 'idle':
            default:
                return t('robotHeader', 'disconnected');
        }
    };
    // Get connection text color
    const getConnectionTextClass = () => {
        switch (connectionStatus) {
            case 'connected':
                return '';
            case 'connecting':
                return 'text-purple-600 dark:text-purple-400';
            case 'error':
            case 'idle':
            default:
                return 'text-red-500';
        }
    };
    return (<>
      <header className="px-3 sm:px-4 lg:px-6 py-1 flex flex-row items-center justify-between">
        {/* Left section: Connection info and indicators */}
        <div className="flex flex-row items-center justify-start flex-1">
          {/* ☰ tabs menu (desktop; below xl the mobile control center has the tabs) */}
          <div className="hidden xl:flex items-center flex-shrink-0">
            <TabsMenu />
            <div className="h-6 w-px bg-gray-300 dark:bg-gray-700 mx-2" />
          </div>
          <DropdownMenu>
            <DropdownMenuTrigger className="flex items-center gap-2 focus:outline-none group px-2 py-1 rounded-md hover:bg-gray-100 dark:hover:bg-botbot-dark/50 transition-colors">
              {/* Connection dot; hovering it shows the robot's mode */}
              <span className="group/dot relative w-6 h-6 flex-shrink-0 flex items-center justify-center">
                <span className={`w-3 h-3 rounded-full ${
                  connectionStatus === 'connected' && connection.online ? 'bg-green-500 ring-[3px] ring-green-500/20' :
                  connectionStatus === 'connecting' ? 'bg-purple-500 animate-pulse' :
                  'bg-gray-400'
                }`} />
                <RobotModeHint />
              </span>
              <span className="text-sm font-medium text-gray-800 dark:text-gray-200 whitespace-nowrap max-w-[120px] truncate">
                {connection.connectedRobot && connection.online
            ? connection.connectedRobot.name
            : connectionStatus === 'connecting'
                ? t('robotHeader', 'connecting')
                : t('robotHeader', 'disconnected')}
              </span>
              <ChevronDown className="w-3.5 h-3.5 text-gray-400 dark:text-gray-500 transition-transform duration-200 group-data-[state=open]:rotate-180"/>
            </DropdownMenuTrigger>

            <DropdownMenuContent className="w-64 bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-700 shadow-xl" align="start" sideOffset={8}>
                <DropdownMenuLabel className="text-xs text-gray-500 dark:text-gray-400 uppercase tracking-wide px-3 py-2">
                  {t('robotHeader', 'selectRobot')}
                </DropdownMenuLabel>

                {loadingRobots ? (<div className="flex items-center justify-center py-4">
                    <Loader2 className="w-5 h-5 animate-spin text-purple-600 dark:text-purple-400"/>
                  </div>) : robots.length === 0 ? (<div className="px-3 py-4 text-center">
                    <p className="text-sm text-gray-500 dark:text-gray-400 mb-3">
                      {t('robotHeader', 'noRobotsConfigured')}
                    </p>
                    <button onClick={openFleetPage} className="inline-flex items-center justify-center px-3 py-1.5 text-xs font-medium bg-purple-600 dark:bg-purple-500 text-white rounded-md hover:bg-purple-700 dark:hover:bg-purple-600 transition-colors">
                      <Plus className="w-3 h-3 mr-1"/>
                      {t('robotHeader', 'addRobot')}
                    </button>
                  </div>) : (<>
                    <div className="max-h-80 overflow-y-auto overflow-x-hidden">
                      {robots.map((robot) => {
                const isConnected = connection.connectedRobot?.id === robot.id && connection.online;
                const isConnecting = connection.connectedRobot?.id === robot.id && connectionStatus === 'connecting';
                return (<DropdownMenuItem key={robot.id} className={`px-3 py-2 cursor-pointer transition-all duration-200 ${isConnected
                        ? 'bg-green-50 dark:bg-green-900/20 hover:bg-green-100 dark:hover:bg-green-900/30'
                        : 'hover:bg-gray-50 dark:hover:bg-botbot-dark/50'} focus:bg-gray-50 dark:focus:bg-botbot-dark/50`} onClick={() => {
                        if (!isConnected && !isConnecting) {
                            handleConnectRobot(robot);
                        }
                        else if (isConnected) {
                            handleDisconnectRobot();
                        }
                    }}>
                            <div className="flex items-center justify-between w-full gap-2">
                              <div className="flex items-center gap-3 min-w-0 flex-1">
                                <div className={`w-8 h-8 rounded-full flex items-center justify-center flex-shrink-0 ${isConnected
                        ? 'bg-green-600 dark:bg-green-500'
                        : 'bg-purple-100 dark:bg-purple-900/30'}`}>
                                  {isConnected ? (<Wifi className="w-4 h-4 text-white"/>) : (<span className="text-xs font-semibold text-purple-600 dark:text-purple-400">
                                      {robot.name.slice(0, 2).toUpperCase()}
                                    </span>)}
                                </div>
                                <div className="min-w-0 flex-1">
                                  <div className="flex items-center gap-2">
                                    <p className={`text-sm font-medium truncate ${isConnected
                        ? 'text-green-900 dark:text-green-300'
                        : 'text-gray-900 dark:text-white'}`}>
                                      {robot.name}
                                    </p>
                                    {robot.is_favorite && (<Star className="w-3 h-3 text-yellow-500 fill-yellow-500 flex-shrink-0"/>)}
                                  </div>
                                  <p className="text-xs text-gray-500 dark:text-gray-400 mt-0.5">
                                    {robot.type}
                                  </p>
                                  <p className="text-xs text-gray-400 dark:text-gray-500 truncate mt-0.5 pr-2">
                                    {robot.address}
                                  </p>
                                </div>
                              </div>

                              <div className="flex items-center flex-shrink-0">
                                {isConnected ? (<div className="flex items-center gap-2 bg-green-600 dark:bg-green-500 text-white px-2.5 py-1 rounded-full">
                                    <Check className="w-4 h-4"/>
                                    <span className="text-xs font-medium">{t('robotHeader', 'connected')}</span>
                                  </div>) : isConnecting ? (<div className="flex items-center gap-2 bg-purple-600 dark:bg-purple-500 text-white px-2.5 py-1 rounded-full">
                                    <Loader2 className="w-4 h-4 animate-spin"/>
                                    <span className="text-xs font-medium">{t('robotHeader', 'connecting')}</span>
                                  </div>) : null}
                              </div>
                            </div>
                          </DropdownMenuItem>);
            })}
                    </div>

                    <DropdownMenuSeparator className="bg-gray-200 dark:bg-gray-700"/>

                    <DropdownMenuItem className="px-3 py-2 cursor-pointer hover:bg-gray-50 dark:hover:bg-botbot-dark/50 focus:bg-gray-50 dark:focus:bg-botbot-dark/50" onClick={openFleetPage}>
                      <div className="flex items-center justify-center w-full">
                        <Bot className="w-4 h-4 mr-2 text-purple-600 dark:text-purple-400"/>
                        <span className="text-sm font-medium text-purple-600 dark:text-purple-400">
                          {t('robotHeader', 'manageFleet')}
                        </span>
                      </div>
                    </DropdownMenuItem>
                  </>)}
            </DropdownMenuContent>
          </DropdownMenu>

          {/* All indicators - only show on xl screens */}
          {connection.online && (<div className="hidden xl:flex items-center ml-3 space-x-3">
              {/* Battery indicator with dropdown - fixed width */}
              <DropdownMenu>
                <DropdownMenuTrigger className="flex items-center focus:outline-none group cursor-pointer">
                  {isCharging ? (<BatteryCharging className="h-4 w-4 mr-1 text-green-600 dark:text-green-400"/>) : (<Battery className={`h-4 w-4 mr-1 transition-colors ${batteryPercentage <= 20 ? 'text-red-500 dark:text-red-400' :
                    batteryPercentage <= 50 ? 'text-yellow-600 dark:text-yellow-400' :
                        'text-purple-600 dark:text-purple-400'}`}/>)}
                  <div className="h-2 w-16 bg-gray-200 dark:bg-botbot-dark/50 rounded-full overflow-hidden">
                    <div className={`h-full rounded-full transition-all duration-500 ease-out ${isCharging ? 'bg-green-600 dark:bg-green-400 animate-pulse' :
                batteryPercentage <= 20 ? 'bg-red-500 dark:bg-red-400' :
                    batteryPercentage <= 50 ? 'bg-yellow-600 dark:bg-yellow-400' :
                        'bg-purple-600 dark:bg-purple-400'}`} style={{ width: `${batteryPercentage}%` }}/>
                  </div>
                  <span className={`text-xs ml-1 w-10 text-right inline-block transition-colors ${isCharging ? 'text-green-600 dark:text-green-400' :
                batteryPercentage <= 20 ? 'text-red-500 dark:text-red-400' :
                    batteryPercentage <= 50 ? 'text-yellow-600 dark:text-yellow-400' :
                        'text-gray-600 dark:text-botbot-accent'}`}>{batteryPercentage}%</span>
                  {isCharging && (<Zap className="h-3 w-3 ml-0.5 text-green-600 dark:text-green-400 animate-pulse"/>)}
                  <ChevronDown className="w-4 h-4 text-gray-500 dark:text-gray-400 ml-1 transition-transform duration-200 group-data-[state=open]:rotate-180"/>
                </DropdownMenuTrigger>

                <DropdownMenuContent className="w-80 bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-700 shadow-xl" align="center" sideOffset={8}>
                  {/* Header */}
                  <div className="px-4 py-3 border-b border-gray-200 dark:border-gray-700">
                    <div className="flex items-center justify-between">
                      <div className="flex items-center gap-2">
                        {isCharging ? (<BatteryCharging className="h-5 w-5 text-green-600 dark:text-green-400"/>) : (<Battery className={`h-5 w-5 ${batteryPercentage <= 20 ? 'text-red-500 dark:text-red-400' :
                    batteryPercentage <= 50 ? 'text-yellow-600 dark:text-yellow-400' :
                        'text-purple-600 dark:text-purple-400'}`}/>)}
                        <span className="text-sm font-semibold text-gray-900 dark:text-white">
                          {t('robotHeader', 'batteryStatus')}
                        </span>
                      </div>
                      <span className={`text-2xl font-bold ${isCharging ? 'text-green-600 dark:text-green-400' :
                batteryPercentage <= 20 ? 'text-red-500 dark:text-red-400' :
                    batteryPercentage <= 50 ? 'text-yellow-600 dark:text-yellow-400' :
                        'text-gray-900 dark:text-white'}`}>
                        {batteryPercentage}%
                      </span>
                    </div>
                  </div>

                  {/* Battery Details */}
                  <div className="px-4 py-3 space-y-2.5">
                    {/* Charging indicator */}
                    {isCharging && (<div className="flex items-center gap-2 text-green-600 dark:text-green-400">
                        <Zap className="h-4 w-4"/>
                        <span className="text-sm font-medium">{t('robotHeader', 'charging')}</span>
                      </div>)}

                    {/* Voltage */}
                    {batteryState.voltage > 0 && (<div className="flex items-center justify-between">
                        <span className="text-sm text-gray-600 dark:text-gray-400">{t('robotHeader', 'voltage')}</span>
                        <span className="text-sm font-medium text-gray-900 dark:text-white">
                          {batteryState.voltage.toFixed(2)}V
                        </span>
                      </div>)}

                    {/* Current */}
                    {batteryState.current !== 0 && (<div className="flex items-center justify-between">
                        <span className="text-sm text-gray-600 dark:text-gray-400">{t('robotHeader', 'current')}</span>
                        <span className="text-sm font-medium text-gray-900 dark:text-white">
                          {Math.abs(batteryState.current).toFixed(2)}A
                        </span>
                      </div>)}

                    {/* Power */}
                    {batteryState.voltage > 0 && batteryState.current !== 0 && (<div className="flex items-center justify-between">
                        <span className="text-sm text-gray-600 dark:text-gray-400">{t('robotHeader', 'power')}</span>
                        <span className="text-sm font-medium text-gray-900 dark:text-white">
                          {(batteryState.voltage * Math.abs(batteryState.current)).toFixed(1)}W
                        </span>
                      </div>)}
                  </div>

                  {/* Warning for low battery */}
                  {!isCharging && batteryPercentage <= 20 && (<div className="px-4 py-2 bg-red-50 dark:bg-red-900/20 border-t border-red-200 dark:border-red-800">
                      <div className="flex items-center gap-2">
                        <AlertTriangle className="h-4 w-4 text-red-600 dark:text-red-400"/>
                        <span className="text-xs text-red-600 dark:text-red-400 font-medium">
                          {t('robotHeader', 'lowBattery')}
                        </span>
                      </div>
                    </div>)}
                </DropdownMenuContent>
              </DropdownMenu>

              {/* Connection info dropdown */}
              <DropdownMenu>
                <DropdownMenuTrigger className="flex items-center gap-1.5 focus:outline-none group cursor-pointer px-2 py-1 rounded-md hover:bg-gray-100 dark:hover:bg-botbot-dark/50 transition-colors">
                  {getConnectionIcon('sm')}
                  <LatencyIndicator />
                  <ChevronDown className="w-3 h-3 text-gray-400 dark:text-gray-500 transition-transform duration-200 group-data-[state=open]:rotate-180"/>
                </DropdownMenuTrigger>

                <DropdownMenuContent className="w-64 bg-white dark:bg-botbot-darker border border-gray-200 dark:border-gray-700 shadow-xl" align="center" sideOffset={8}>
                  {/* Header */}
                  <div className="px-3 py-2 border-b border-gray-200 dark:border-gray-700">
                    <div className="flex items-center justify-between">
                      <div className="flex items-center gap-1.5">
                        <Signal className="h-4 w-4 text-purple-600 dark:text-purple-400"/>
                        <span className="text-xs font-semibold text-gray-900 dark:text-white">
                          {t('robotHeader', 'connectionStatus')}
                        </span>
                      </div>
                      {getConnectionIcon()}
                    </div>
                  </div>

                  {/* Connection Details */}
                  <div className="px-3 py-2.5 space-y-2">
                    {/* Latency */}
                    <div className="flex items-center justify-between">
                      <div className="flex items-center gap-1.5">
                        <Clock className="h-3.5 w-3.5 text-gray-500 dark:text-gray-400"/>
                        <span className="text-xs text-gray-600 dark:text-gray-400">{t('robotHeader', 'latency')}</span>
                      </div>
                      <LatencyIndicatorDetailed />
                    </div>

                    {/* Download Rate */}
                    <div className="flex items-center justify-between">
                      <div className="flex items-center gap-1.5">
                        <DownloadCloud className="h-3.5 w-3.5 text-green-500 dark:text-green-400"/>
                        <span className="text-xs text-gray-600 dark:text-gray-400">{t('robotHeader', 'download')}</span>
                      </div>
                      <DataInIndicatorDetailed />
                    </div>

                    {/* Upload Rate */}
                    <div className="flex items-center justify-between">
                      <div className="flex items-center gap-1.5">
                        <UploadCloud className="h-3.5 w-3.5 text-blue-500 dark:text-blue-400"/>
                        <span className="text-xs text-gray-600 dark:text-gray-400">{t('robotHeader', 'upload')}</span>
                      </div>
                      <DataOutIndicatorDetailed />
                    </div>

                    {/* Network Mode Section */}
                    {networkModeStatus.mode !== 'offline' && (<div className="pt-2 border-t border-gray-200 dark:border-gray-700">
                        <div className="flex items-center justify-between">
                          <span className="text-xs text-gray-500 dark:text-gray-400">{t('robotHeader', 'networkMode')}</span>
                          <div className="flex items-center gap-1.5">
                            {networkModeStatus.mode === 'wifi' && (<>
                                <Wifi className="h-3.5 w-3.5 text-green-600 dark:text-green-500"/>
                                <span className="text-xs text-gray-600 dark:text-gray-300">
                                  {t('robotHeader', 'wifi')}{networkModeStatus.ssid ? ` (${networkModeStatus.ssid})` : ''}
                                </span>
                              </>)}
                            {networkModeStatus.mode === '4g' && (<>
                                <Smartphone className="h-3.5 w-3.5 text-blue-600 dark:text-blue-500"/>
                                <span className="text-xs text-gray-600 dark:text-gray-300">{t('robotHeader', 'lte4g')}</span>
                              </>)}
                            {networkModeStatus.mode === 'hotspot' && (<>
                                <Radio className="h-3.5 w-3.5 text-orange-600 dark:text-orange-500"/>
                                <span className="text-xs text-gray-600 dark:text-gray-300">
                                  {t('robotHeader', 'hotspot')}{networkModeStatus.ssid ? ` (${networkModeStatus.ssid})` : ''}
                                </span>
                              </>)}
                          </div>
                        </div>
                      </div>)}
                  </div>

                  {/* Connection quality warning */}
                  <ConnectionQualityWarning />
                </DropdownMenuContent>
              </DropdownMenu>

              {/* Connected operators dropdown */}
              <ConnectedClientsDropdown />
            </div>)}
        </div>

        {/* Center: Navigation menu */}
        <div className="flex justify-center flex-shrink-0">
          <NavMenu />
        </div>

        {/* Right section: avatar and logo */}
        <div className="hidden lg:flex items-center justify-end flex-1 min-w-0">
          {/* User Avatar - positioned to not affect logo width */}
          {userProfile?.avatar_url && (<div className="flex items-center mr-3">
              <img src={userProfile.avatar_url} alt="User Avatar" className="h-[34px] w-auto object-contain" style={{
                maxHeight: '34px'
            }}/>
            </div>)}

          {/* Logo container with fixed width — only shown if not hiding
              branding. Visible from lg up: the nav is short enough that the
              header has room for it there. */}
          {!userProfile?.hide_branding && (<div id="logo-easter-egg" onClick={handleLogoClick} className="outline-none select-none flex-shrink-0 hidden lg:block" style={{
                touchAction: 'manipulation',
                WebkitTapHighlightColor: 'transparent',
                userSelect: 'none',
                width: '125px'
            }}>
              <Image src={imgPath} alt="Avatar" width={125} height={34} style={{
                width: '125px',
                height: '34px',
                outline: 'none',
                WebkitUserSelect: 'none',
                MozUserSelect: 'none',
                msUserSelect: 'none'
            }} priority draggable={false} className="outline-none focus:outline-none focus:ring-0 focus:ring-offset-0 active:outline-none"/>
            </div>)}
        </div>

        {/* Connection Popup */}
        <RobotConnectionPopup isOpen={showConnectionPopup} onClose={() => setShowConnectionPopup(false)}/>
        
        {/* Easter egg animation */}
        {showEasterEgg && (<>
            <div className="fixed inset-0 pointer-events-none z-50">
              {/* Psychedelic background effect */}
              <div className="absolute inset-0 animate-psychedelic opacity-70"/>
              
              {/* Color overlay that changes colors */}
              <div className="absolute inset-0 mix-blend-overlay bg-gradient-radial from-purple-500 to-transparent animate-pulse"/>
              <div className="absolute inset-0 mix-blend-color-dodge bg-gradient-conic from-yellow-500 via-pink-500 to-blue-500 animate-spin" style={{ animationDuration: '3s' }}/>
              
              {/* Center elements */}
              <div className="absolute inset-0 flex items-center justify-center">
                <div className="relative">
                  <div className="absolute animate-emoji1 text-9xl" style={{
                filter: 'drop-shadow(0 0 8px rgba(255,0,255,0.5))',
                WebkitBackfaceVisibility: 'hidden'
            }}>
                    ❤️
                  </div>
                  <div className="absolute animate-emoji2 text-9xl" style={{
                filter: 'drop-shadow(0 0 8px rgba(0,200,255,0.5))',
                WebkitBackfaceVisibility: 'hidden'
            }}>
                    🤖
                  </div>
                  <div className="absolute animate-emoji3 text-9xl" style={{
                filter: 'drop-shadow(0 0 8px rgba(255,255,0,0.5))',
                WebkitBackfaceVisibility: 'hidden'
            }}>
                    🇧🇷
                  </div>
                </div>
              </div>
              
              {/* Signature */}
              <div className="fixed bottom-6 left-0 right-0 text-center text-lg font-bold" style={{
                color: '#FF0000',
                fontFamily: 'cursive, Arial, sans-serif',
                textShadow: '0 0 5px rgba(255,0,0,0.3), 0 0 10px rgba(255,255,255,0.5)',
                opacity: 0,
                animation: 'fadeIn 1s ease-in forwards 0.5s'
            }}>
                Criado no Brasil com Amor
              </div>
            </div>
          </>)}
      </header>

      {/* Animated connection status message */}
      {showConnectionStatus && (<div className={`fixed bottom-24 left-1/2 transform -translate-x-1/2 py-2 px-4 rounded-full z-50 flex items-center ${isConnectionError ? 'bg-red-500 text-white' : 'bg-green-100 dark:bg-botbot-dark text-gray-800 dark:text-white'} shadow-lg transition-all duration-300 ease-in-out`}>
          <div className={`w-2 h-2 rounded-full mr-2 ${isConnectionError ? 'bg-white animate-pulse' : 'bg-green-500'}`}></div>
          <span className="text-sm whitespace-nowrap">{connectionStatusMessage}</span>
        </div>)}
    </>);
}
// Latency indicator component
function LatencyIndicator() {
    const networkMetrics = useNetworkMetrics(1000);
    const latencyText = formatLatency(networkMetrics.latency);
    // Color based on latency levels
    const getLatencyColor = () => {
        if (networkMetrics.latency < 0)
            return 'text-gray-400 dark:text-gray-500'; // Error/NA
        if (networkMetrics.latency <= 150)
            return 'text-green-600 dark:text-green-400'; // Excellent
        if (networkMetrics.latency <= 300)
            return 'text-green-600 dark:text-green-400'; // Good
        if (networkMetrics.latency <= 600)
            return 'text-yellow-600 dark:text-yellow-400'; // Fair
        return 'text-red-600 dark:text-red-400'; // Poor
    };
    return (<span className={`text-xs ${getLatencyColor()}`}>{latencyText}</span>);
}
// Data In indicator component
function DataInIndicator() {
    const networkMetrics = useNetworkMetrics(1000);
    return (<span className="text-xs text-gray-600 dark:text-botbot-accent">
      {formatDataRate(networkMetrics.dataIn)}
    </span>);
}
// Data Out indicator component
function DataOutIndicator() {
    const networkMetrics = useNetworkMetrics(1000);
    return (<span className="text-xs text-gray-600 dark:text-botbot-accent">
      {formatDataRate(networkMetrics.dataOut)}
    </span>);
}
// Detailed latency indicator with color coding
function LatencyIndicatorDetailed() {
    const networkMetrics = useNetworkMetrics(1000);
    const latencyText = formatLatency(networkMetrics.latency);
    const { t } = useLanguage();
    // Color based on latency levels
    const getLatencyColor = () => {
        if (networkMetrics.latency < 0)
            return 'text-gray-400 dark:text-gray-500'; // Error/NA
        if (networkMetrics.latency <= 150)
            return 'text-green-600 dark:text-green-400'; // Excellent
        if (networkMetrics.latency <= 300)
            return 'text-green-600 dark:text-green-400'; // Good
        if (networkMetrics.latency <= 600)
            return 'text-yellow-600 dark:text-yellow-400'; // Fair
        return 'text-red-600 dark:text-red-400'; // Poor
    };
    const getQualityText = () => {
        if (networkMetrics.latency < 0)
            return t('robotHeader', 'measuring');
        if (networkMetrics.latency <= 150)
            return t('robotHeader', 'excellent');
        if (networkMetrics.latency <= 300)
            return t('robotHeader', 'good');
        if (networkMetrics.latency <= 600)
            return t('robotHeader', 'fair');
        return t('robotHeader', 'poor');
    };
    return (<div className="text-right">
      <div className={`text-sm font-medium ${getLatencyColor()}`}>{latencyText}</div>
      <div className="text-xs text-gray-500 dark:text-gray-400">{getQualityText()}</div>
    </div>);
}
// Detailed data in indicator
function DataInIndicatorDetailed() {
    const networkMetrics = useNetworkMetrics(1000);
    const dataRateText = formatDataRate(networkMetrics.dataIn);
    const { t } = useLanguage();
    return (<div className="text-right">
      <div className="text-sm font-medium text-gray-900 dark:text-white">{dataRateText}</div>
      {networkMetrics.dataIn > 0 && (<div className="text-xs text-green-600 dark:text-green-400">{t('robotHeader', 'active')}</div>)}
    </div>);
}
// Detailed data out indicator
function DataOutIndicatorDetailed() {
    const networkMetrics = useNetworkMetrics(1000);
    const dataRateText = formatDataRate(networkMetrics.dataOut);
    const { t } = useLanguage();
    return (<div className="text-right">
      <div className="text-sm font-medium text-gray-900 dark:text-white">{dataRateText}</div>
      {networkMetrics.dataOut > 0 && (<div className="text-xs text-blue-600 dark:text-blue-400">{t('robotHeader', 'active')}</div>)}
    </div>);
}
// Connection quality warning component
function ConnectionQualityWarning() {
    const networkMetrics = useNetworkMetrics(1000);
    const { connectionStatus } = useRobotConnection();
    const { t } = useLanguage();
    const hasHighLatency = networkMetrics.latency > 600;
    const isDisconnected = connectionStatus !== 'connected';
    if (!hasHighLatency && !isDisconnected) {
        return null;
    }
    return (<div className="px-4 py-2 bg-yellow-50 dark:bg-yellow-900/20 border-t border-yellow-200 dark:border-yellow-800">
      <div className="flex items-center gap-2">
        <AlertTriangle className="h-4 w-4 text-yellow-600 dark:text-yellow-400 flex-shrink-0"/>
        <div className="text-xs text-yellow-600 dark:text-yellow-400 font-medium">
          {isDisconnected && t('robotHeader', 'connectionLost')}
          {!isDisconnected && hasHighLatency && t('robotHeader', 'highLatency')}
        </div>
      </div>
    </div>);
}
