'use client';
import { useRef, useEffect, useState } from 'react';
import { Plus } from 'lucide-react';
import { useDashboard, WidgetType } from '@/contexts/DashboardContext';
import { AddWidgetModal } from './AddWidgetModal';
import { CameraWidget } from '../widgets/CameraWidget';
import { GaugeWidget } from '../widgets/GaugeWidget';
import { SidewaysGaugeWidget } from '../widgets/SidewaysGaugeWidget';
import { Visualizer3DWidget } from '../widgets/Visualizer3DWidget';
import { InfoWidget } from '../widgets/InfoWidget';
import { ChatWidget } from '../widgets/ChatWidget';
import { ButtonWidget } from '../widgets/ButtonWidget';
import { JoystickWidgetWrapper } from '../widgets/JoystickWidgetWrapper';
import { WidgetSelector } from './WidgetSelector';
import { useLanguage } from '@/contexts/LanguageContext';
import { ButtonGroupWidget } from '../widgets/ButtonGroupWidget';
import { MapWidget } from '../widgets/MapWidget';
import { AIStreamWidget } from '../widgets/AIStreamWidget';
import { RecentDetectionsWidget } from '../widgets/RecentDetectionsWidget';
import { MapsManagementWidget } from '../widgets/MapsManagementWidget';
import { RecorderWidget } from '../widgets/RecorderWidget';
import { WaypointsWidget } from '../widgets/WaypointsWidget';
import { PlacesWidget } from '../widgets/PlacesWidget';
export function Dashboard() {
    const { widgets, removeWidget, addWidget, isEditMode } = useDashboard();
    const dashboardRef = useRef<HTMLDivElement>(null);
    const { t } = useLanguage();
    const [showAddWidgetModal, setShowAddWidgetModal] = useState(false);
    const handleAddFirstWidget = (type: WidgetType) => {
        addWidget(type);
        setShowAddWidgetModal(false);
    };
    useEffect(() => {
        // Ensure the dashboard container has correct position for absolute positioning
        if (dashboardRef.current) {
            const computedStyle = window.getComputedStyle(dashboardRef.current);
            if (computedStyle.position === 'static') {
                dashboardRef.current.style.position = 'relative';
            }
        }
        // Set min-height to ensure there's space for widgets
        const updateMinHeight = () => {
            if (dashboardRef.current) {
                dashboardRef.current.style.minHeight = '500px';
            }
        };
        updateMinHeight();
        window.addEventListener('resize', updateMinHeight);
        return () => {
            window.removeEventListener('resize', updateMinHeight);
        };
    }, []);
    const renderWidget = (widget: any) => {
        const { id, type, position, size, props } = widget;
        const widgetProps = {
            id,
            initialPosition: position,
            initialSize: size,
            props,
            onRemove: removeWidget,
        };
        switch (type) {
            case 'camera':
                return <CameraWidget key={id} {...widgetProps}/>;
            case 'gauge':
                return <GaugeWidget key={id} {...widgetProps}/>;
            case 'sidewaysgauge':
                return <SidewaysGaugeWidget key={id} {...widgetProps}/>;
            case 'visualization3d':
                return <Visualizer3DWidget key={id} {...widgetProps}/>;
            case 'info':
                return <InfoWidget key={id} {...widgetProps}/>;
            case 'chat':
                return <ChatWidget key={id} {...widgetProps}/>;
            case 'button':
                return <ButtonWidget key={id} {...widgetProps}/>;
            case 'buttonGroup':
                return <ButtonGroupWidget key={id} {...widgetProps}/>;
            case 'joystick':
                return <JoystickWidgetWrapper key={id} {...widgetProps}/>;
            case 'map':
                return <MapWidget key={id} {...widgetProps}/>;
            case 'aiStream':
                return <AIStreamWidget key={id} {...widgetProps}/>;
            case 'recentDetections':
                return <RecentDetectionsWidget key={id} {...widgetProps}/>;
            case 'mapsManagement':
                return <MapsManagementWidget key={id} {...widgetProps}/>;
            case 'recorder':
                return <RecorderWidget key={id} {...widgetProps}/>;
            case 'waypoints':
                return <WaypointsWidget key={id} {...widgetProps}/>;
            case 'places':
                return <PlacesWidget key={id} {...widgetProps}/>;
            default:
                return null;
        }
    };
    return (<div className="w-full flex flex-col h-full p-2">
      <div className="pb-2 border-gray-200 dark:border-gray-800 flex items-center justify-start flex-wrap gap-2">
        <WidgetSelector />
      </div>

      <div ref={dashboardRef} data-dashboard-container className="flex-1 relative overflow-hidden bg-gray-50 dark:bg-botbot-darkest rounded-xl" style={{ height: '100%' }}>
        {widgets.length === 0 ? (<div className="absolute inset-0 flex flex-col items-center justify-center text-gray-400 dark:text-gray-600">
            <p className="text-2xl mb-4">{t('myUI', 'emptyDashboard')}</p>
            {isEditMode ? (<button onClick={() => setShowAddWidgetModal(true)} className="inline-flex items-center justify-center rounded-md px-4 py-2 text-sm font-medium bg-primary dark:bg-botbot-purple text-white hover:bg-primary/90 dark:hover:bg-botbot-purple/90 focus:outline-none">
                <Plus className="mr-1 h-4 w-4"/>
                {t('myUI', 'addFirstWidget')}
              </button>) : (<p className="text-sm">{t('myUI', 'dashboardLockedHint')}</p>)}
          </div>) : (widgets.map(renderWidget))}
      </div>

      <AddWidgetModal isOpen={showAddWidgetModal} onClose={() => setShowAddWidgetModal(false)} onAddWidget={handleAddFirstWidget}/>
    </div>);
}
