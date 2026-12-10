'use client';
import { useState, useEffect, useCallback } from 'react';
import { motion, AnimatePresence } from 'framer-motion';
import { Camera, Gauge, Box, Info, MessageSquare, Battery, Square, Gamepad, Gamepad2, Map, Brain, Sparkles, Circle, X, Search, Plus, Route, MapPin, LayoutGrid, Eye, Music, BarChart3, Bot, History, } from 'lucide-react';
import { WidgetType } from '@/contexts/DashboardContext';
import { useLanguage } from '@/contexts/LanguageContext';
const RECENT_WIDGETS_STORAGE_KEY = 'dashboard-recent-widgets';
const RECENT_WIDGETS_MAX = 6;
function loadRecentWidgets(): WidgetType[] {
    try {
        const saved = localStorage.getItem(RECENT_WIDGETS_STORAGE_KEY);
        if (saved) {
            const parsed = JSON.parse(saved);
            if (Array.isArray(parsed))
                return parsed;
        }
    }
    catch {
        // Corrupt or unavailable storage; start fresh
    }
    return [];
}
function saveRecentWidget(type: WidgetType, current: WidgetType[]): WidgetType[] {
    const updated = [type, ...current.filter((t) => t !== type)].slice(0, RECENT_WIDGETS_MAX);
    try {
        localStorage.setItem(RECENT_WIDGETS_STORAGE_KEY, JSON.stringify(updated));
    }
    catch {
        // localStorage unavailable; keep in-memory list only
    }
    return updated;
}
interface AddWidgetModalProps {
    isOpen: boolean;
    onClose: () => void;
    onAddWidget: (type: WidgetType) => void;
}
interface WidgetOption {
    type: WidgetType;
    label: string;
    description: string;
    icon: React.ReactNode;
    category: 'visualization' | 'control' | 'media' | 'information' | 'ai';
}
export function AddWidgetModal({ isOpen, onClose, onAddWidget }: AddWidgetModalProps) {
    const { t } = useLanguage();
    const [searchQuery, setSearchQuery] = useState('');
    const [selectedCategory, setSelectedCategory] = useState<string>('all');
    const [recentWidgets, setRecentWidgets] = useState<WidgetType[]>([]);
    useEffect(() => {
        if (isOpen) {
            setRecentWidgets(loadRecentWidgets());
        }
    }, [isOpen]);
    // Handle ESC key
    const handleKeyDown = useCallback((event: KeyboardEvent) => {
        if (event.key === 'Escape' && isOpen) {
            onClose();
        }
    }, [isOpen, onClose]);
    useEffect(() => {
        document.addEventListener('keydown', handleKeyDown);
        return () => document.removeEventListener('keydown', handleKeyDown);
    }, [handleKeyDown]);
    // Handle click outside
    const handleOverlayClick = (event: React.MouseEvent) => {
        if (event.target === event.currentTarget) {
            onClose();
        }
    };
    // Prevent body scroll when open
    useEffect(() => {
        if (isOpen) {
            document.body.style.overflow = 'hidden';
        }
        else {
            document.body.style.overflow = 'auto';
        }
        return () => {
            document.body.style.overflow = 'auto';
        };
    }, [isOpen]);
    const widgetOptions: WidgetOption[] = [
        // Visualization widgets
        {
            type: 'camera' as WidgetType,
            label: t('myUI', 'widgetCamera'),
            description: t('myUI', 'widgetCameraDesc'),
            icon: <Camera className="w-6 h-6"/>,
            category: 'visualization',
        },
        {
            type: 'visualization3d' as WidgetType,
            label: t('myUI', 'widget3DVisualization'),
            description: t('myUI', 'widget3DVisualizationDesc'),
            icon: <Box className="w-6 h-6"/>,
            category: 'visualization',
        },
        {
            type: 'map' as WidgetType,
            label: t('myUI', 'widgetMapView'),
            description: t('myUI', 'widgetMapViewDesc'),
            icon: <Map className="w-6 h-6"/>,
            category: 'visualization',
        },
        // Control widgets
        {
            type: 'joystick' as WidgetType,
            label: t('myUI', 'widgetJoystick'),
            description: t('myUI', 'widgetJoystickDesc'),
            icon: <Gamepad className="w-6 h-6"/>,
            category: 'control',
        },
        {
            type: 'button' as WidgetType,
            label: t('myUI', 'widgetButton'),
            description: t('myUI', 'widgetButtonDesc'),
            icon: <Square className="w-6 h-6"/>,
            category: 'control',
        },
        {
            type: 'buttonGroup' as WidgetType,
            label: t('myUI', 'widgetButtonGroup'),
            description: t('myUI', 'widgetButtonGroupDesc'),
            icon: <Square className="w-6 h-6"/>,
            category: 'control',
        },
        {
            type: 'waypoints' as WidgetType,
            label: t('myUI', 'widgetWaypoints'),
            description: t('myUI', 'widgetWaypointsDesc'),
            icon: <Route className="w-6 h-6"/>,
            category: 'control',
        },
        {
            type: 'places' as WidgetType,
            label: t('myUI', 'widgetPlaces'),
            description: t('myUI', 'widgetPlacesDesc'),
            icon: <MapPin className="w-6 h-6"/>,
            category: 'control',
        },
        {
            type: 'recorder' as WidgetType,
            label: t('myUI', 'widgetRecorder'),
            description: t('myUI', 'widgetRecorderDesc'),
            icon: <Circle className="w-6 h-6"/>,
            category: 'media',
        },
        // Information widgets
        {
            type: 'gauge' as WidgetType,
            label: t('myUI', 'widgetGauge'),
            description: t('myUI', 'widgetGaugeDesc'),
            icon: <Gauge className="w-6 h-6"/>,
            category: 'information',
        },
        {
            type: 'sidewaysgauge' as WidgetType,
            label: t('myUI', 'widgetSidewaysGauge'),
            description: t('myUI', 'widgetSidewaysGaugeDesc'),
            icon: <Battery className="w-6 h-6"/>,
            category: 'information',
        },
        {
            type: 'info' as WidgetType,
            label: t('myUI', 'widgetInformation'),
            description: t('myUI', 'widgetInformationDesc'),
            icon: <Info className="w-6 h-6"/>,
            category: 'information',
        },
        {
            type: 'mapsManagement' as WidgetType,
            label: t('myUI', 'widgetMapsManagement'),
            description: t('myUI', 'widgetMapsManagementDesc'),
            icon: <Map className="w-6 h-6"/>,
            category: 'information',
        },
        // AI widgets
        {
            type: 'chat' as WidgetType,
            label: t('myUI', 'widgetChat'),
            description: t('myUI', 'widgetChatDesc'),
            icon: <MessageSquare className="w-6 h-6"/>,
            category: 'ai',
        },
        {
            type: 'aiStream' as WidgetType,
            label: t('myUI', 'widgetAiStream'),
            description: t('myUI', 'widgetAiStreamDesc'),
            icon: <Brain className="w-6 h-6"/>,
            category: 'ai',
        },
        {
            type: 'recentDetections' as WidgetType,
            label: t('myUI', 'widgetRecentDetections'),
            description: t('myUI', 'widgetRecentDetectionsDesc'),
            icon: <Sparkles className="w-6 h-6"/>,
            category: 'ai',
        },
    ];
    const categories = [
        { id: 'all', label: t('myUI', 'categoryAll'), icon: <LayoutGrid className="w-4 h-4"/> },
        { id: 'visualization', label: t('myUI', 'categoryVisualization'), icon: <Eye className="w-4 h-4"/> },
        { id: 'control', label: t('myUI', 'categoryControl'), icon: <Gamepad2 className="w-4 h-4"/> },
        { id: 'media', label: t('myUI', 'categoryMedia'), icon: <Music className="w-4 h-4"/> },
        { id: 'information', label: t('myUI', 'categoryInformation'), icon: <BarChart3 className="w-4 h-4"/> },
        { id: 'ai', label: t('myUI', 'categoryAi'), icon: <Bot className="w-4 h-4"/> },
    ];
    const filteredWidgets = widgetOptions.filter(widget => {
        const matchesSearch = widget.label.toLowerCase().includes(searchQuery.toLowerCase()) ||
            widget.description.toLowerCase().includes(searchQuery.toLowerCase());
        const matchesCategory = selectedCategory === 'all' || widget.category === selectedCategory;
        return matchesSearch && matchesCategory;
    });
    // Recently used widgets, resolved against the current catalog so types
    // removed since they were last used never render
    const recentWidgetOptions = recentWidgets
        .map((type) => widgetOptions.find((w) => w.type === type))
        .filter((w): w is WidgetOption => w !== undefined);
    const showRecentlyUsed = recentWidgetOptions.length > 0 && searchQuery === '' && selectedCategory === 'all';
    const handleAddWidget = (type: WidgetType) => {
        setRecentWidgets((current) => saveRecentWidget(type, current));
        onAddWidget(type);
        setSearchQuery('');
        setSelectedCategory('all');
    };
    return (<AnimatePresence>
      {isOpen && (<motion.div initial={{ opacity: 0 }} animate={{ opacity: 1 }} exit={{ opacity: 0 }} transition={{ duration: 0.2 }} className="fixed inset-0 bg-black/20 dark:bg-black/40 backdrop-blur-sm z-[90] flex items-center justify-center p-4" onClick={handleOverlayClick}>
          <motion.div initial={{ opacity: 0, scale: 0.95 }} animate={{ opacity: 1, scale: 1 }} exit={{ opacity: 0, scale: 0.95 }} transition={{
                type: 'spring',
                damping: 25,
                stiffness: 300,
            }} className="bg-white dark:bg-botbot-dark rounded-lg shadow-xl max-w-4xl w-full max-h-[80vh] flex flex-col" onClick={(e) => e.stopPropagation()}>
        {/* Header */}
        <div className="px-6 py-4 border-b border-gray-200 dark:border-gray-700">
          <div className="flex items-center justify-between">
            <h2 className="text-xl font-semibold text-gray-800 dark:text-white">
              {t('myUI', 'addWidgetTitle')}
            </h2>
            <button onClick={onClose} className="p-1 rounded-lg hover:bg-gray-100 dark:hover:bg-botbot-darker transition-colors">
              <X className="w-5 h-5 text-gray-500 dark:text-gray-400"/>
            </button>
          </div>

          {/* Search Bar */}
          <div className="mt-4 relative">
            <Search className="absolute left-3 top-1/2 transform -translate-y-1/2 w-4 h-4 text-gray-400"/>
            <input type="text" value={searchQuery} onChange={(e) => setSearchQuery(e.target.value)} placeholder={t('myUI', 'searchWidgets')} className="w-full pl-10 pr-4 py-2 border border-gray-300 dark:border-gray-600 rounded-lg
                       bg-white dark:bg-botbot-darker text-gray-800 dark:text-white
                       placeholder-gray-400 dark:placeholder-gray-500
                       focus:outline-none focus:ring-2 focus:ring-violet-500 dark:focus:ring-botbot-purple"/>
          </div>
        </div>

        {/* Category Tabs */}
        <div className="px-6 py-3 border-b border-gray-200 dark:border-gray-700">
          <div className="flex gap-2 overflow-x-auto pb-2">
            {categories.map(category => (<button key={category.id} onClick={() => setSelectedCategory(category.id)} className={`px-4 py-2 rounded-lg text-sm font-medium whitespace-nowrap transition-all
                          ${selectedCategory === category.id
                    ? 'bg-violet-600 dark:bg-botbot-purple text-white'
                    : 'bg-gray-100 dark:bg-botbot-darker text-gray-600 dark:text-gray-400 hover:bg-gray-200 dark:hover:bg-gray-700'}`}>
                <span className="mr-2 inline-flex align-middle">{category.icon}</span>
                {category.label}
              </button>))}
          </div>
        </div>

        {/* Widget Grid */}
        <div className="flex-1 overflow-y-auto p-6">
          {showRecentlyUsed && (<div className="mb-6">
              <div className="flex items-center gap-2 mb-3 text-gray-500 dark:text-gray-400">
                <History className="w-4 h-4"/>
                <h3 className="text-sm font-medium uppercase tracking-wide">
                  {t('myUI', 'recentlyUsed')}
                </h3>
              </div>
              <div className="flex gap-2 overflow-x-auto pb-2">
                {recentWidgetOptions.map((widget) => (<button key={`recent-${widget.type}`} onClick={() => handleAddWidget(widget.type)} className="flex items-center gap-2 px-3 py-2 rounded-lg whitespace-nowrap
                             bg-gray-100 dark:bg-botbot-darker border border-gray-200 dark:border-gray-700
                             text-sm text-gray-700 dark:text-gray-300
                             hover:border-violet-400 dark:hover:border-botbot-purple
                             hover:text-violet-700 dark:hover:text-botbot-purple
                             transition-colors">
                    <span className="[&>svg]:w-4 [&>svg]:h-4">{widget.icon}</span>
                    {widget.label}
                  </button>))}
              </div>
            </div>)}
          {filteredWidgets.length === 0 ? (<div className="text-center py-12">
              <p className="text-gray-500 dark:text-gray-400">
                {t('myUI', 'noWidgetsFound')}
              </p>
            </div>) : (<div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 gap-4">
              {filteredWidgets.map((widget) => (<button key={widget.type} onClick={() => handleAddWidget(widget.type)} className="group relative bg-gradient-to-br from-gray-50 to-gray-100 dark:from-botbot-darker dark:to-botbot-darkest
                           rounded-xl p-4 border border-gray-200 dark:border-gray-700
                           hover:from-white hover:to-gray-50 dark:hover:from-botbot-darkest dark:hover:to-botbot-darker
                           hover:border-violet-400 dark:hover:border-botbot-purple
                           hover:shadow-xl hover:-translate-y-1 transform
                           transition-all duration-300 text-left overflow-hidden">
                  {/* Background gradient overlay on hover */}
                  <div className="absolute inset-0 bg-gradient-to-br from-violet-600/5 to-purple-600/5
                                dark:from-botbot-purple/5 dark:to-violet-600/5
                                opacity-0 group-hover:opacity-100 transition-opacity duration-300"/>

                  <div className="relative flex items-start gap-3">
                    <div className="p-2.5 bg-white dark:bg-botbot-dark rounded-xl shadow-sm
                                  group-hover:bg-violet-50 dark:group-hover:bg-botbot-purple/10
                                  group-hover:shadow-md
                                  text-gray-600 dark:text-gray-400
                                  group-hover:text-violet-600 dark:group-hover:text-botbot-purple
                                  transition-all duration-300">
                      {widget.icon}
                    </div>
                    <div className="flex-1 min-w-0">
                      <h3 className="font-semibold text-gray-800 dark:text-white mb-1
                                   group-hover:text-violet-700 dark:group-hover:text-botbot-purple
                                   transition-colors duration-300">
                        {widget.label}
                      </h3>
                      <p className="text-xs text-gray-500 dark:text-gray-400 line-clamp-2
                                  group-hover:text-gray-600 dark:group-hover:text-gray-300
                                  transition-colors duration-300">
                        {widget.description}
                      </p>
                    </div>
                  </div>

                  {/* Floating add button */}
                  <div className="absolute top-3 right-3 opacity-0 group-hover:opacity-100
                                transform translate-x-2 group-hover:translate-x-0
                                transition-all duration-300">
                    <div className="bg-violet-600 dark:bg-botbot-purple text-white rounded-full p-1.5
                                  shadow-lg">
                      <Plus className="w-3.5 h-3.5"/>
                    </div>
                  </div>
                </button>))}
            </div>)}
        </div>

        {/* Footer */}
        <div className="px-6 py-4 border-t border-gray-200 dark:border-gray-700">
          <div className="flex justify-between items-center">
            <p className="text-sm text-gray-500 dark:text-gray-400">
              {filteredWidgets.length} {t('myUI', 'widgetsAvailable')}
            </p>
            <button onClick={onClose} className="px-4 py-2 text-gray-600 dark:text-gray-400 hover:text-gray-800
                       dark:hover:text-white transition-colors">
              {t('myUI', 'cancel')}
            </button>
          </div>
          </div>
          </motion.div>
        </motion.div>)}
    </AnimatePresence>);
}
