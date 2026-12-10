'use client';
import { memo, type ComponentType, ReactNode, useCallback, useEffect, useMemo, useState } from 'react';
import RobotData from '@/components/robot-data';
import PlacesWaypointsPanel from '@/components/cockpit/places-waypoints-panel';
import ChatContainer from '@/components/chat-container';
import { cn } from '@/utils/cn';
// Required lazily: export-oss.js deletes the flows panel in builds without
// the flow system, and tsc resolves a static specifier even inside a dead
// branch. The panel's whole slot is omitted below rather than rendered empty,
// so this stand-in is never mounted.
const FlowsPanel: ComponentType<{
    isCollapsed: boolean;
    onCollapseChange: (collapsed: boolean) => void;
}> = () => null;
const STORAGE_KEYS = {
    info: 'cockpit-info-collapsed',
    flows: 'cockpit-flows-collapsed',
    places: 'cockpit-places-collapsed',
    chat: 'cockpit-chat-collapsed',
} as const;
const FLEX_BY_EXPANDED_COUNT: Record<number, string> = {
    1: 'flex-[8]',
    2: 'flex-[4]',
    3: 'flex-[2.5]',
    4: 'flex-[2]',
};
const PanelSlot = memo(function PanelSlot({ collapsed, expandedFlex, children, }: {
    collapsed: boolean;
    expandedFlex: string;
    children: ReactNode;
}) {
    return (<div className={cn('min-h-0 transition-[flex] duration-300 ease-in-out', collapsed ? 'flex-none' : expandedFlex, !collapsed && 'overflow-auto')}>
      {children}
    </div>);
});
export default function CockpitLeftColumn() {
    const [infoCollapsed, setInfoCollapsed] = useState(false);
    const [flowsCollapsed, setFlowsCollapsed] = useState(false);
    const [placesCollapsed, setPlacesCollapsed] = useState(false);
    const [chatCollapsed, setChatCollapsed] = useState(true);
    const [mounted, setMounted] = useState(false);
    useEffect(() => {
        const load = (key: string, fallback: boolean) => {
            const stored = localStorage.getItem(key);
            return stored !== null ? stored === 'true' : fallback;
        };
        setInfoCollapsed(load(STORAGE_KEYS.info, false));
        setFlowsCollapsed(load(STORAGE_KEYS.flows, false));
        setPlacesCollapsed(load(STORAGE_KEYS.places, false));
        setChatCollapsed(load(STORAGE_KEYS.chat, true));
        setMounted(true);
    }, []);
    const handleInfoCollapse = useCallback((collapsed: boolean) => {
        setInfoCollapsed(collapsed);
        localStorage.setItem(STORAGE_KEYS.info, String(collapsed));
    }, []);
    const handleFlowsCollapse = useCallback((collapsed: boolean) => {
        setFlowsCollapsed(collapsed);
        localStorage.setItem(STORAGE_KEYS.flows, String(collapsed));
    }, []);
    const handlePlacesCollapse = useCallback((collapsed: boolean) => {
        setPlacesCollapsed(collapsed);
        localStorage.setItem(STORAGE_KEYS.places, String(collapsed));
    }, []);
    const handleChatCollapse = useCallback((collapsed: boolean) => {
        setChatCollapsed(collapsed);
        localStorage.setItem(STORAGE_KEYS.chat, String(collapsed));
    }, []);
    const expandedFlex = useMemo(() => {
        // claim a share of the column's height either.
        const count = [
            !infoCollapsed,
            false,
            !placesCollapsed,
            !chatCollapsed,
        ].filter(Boolean).length;
        return FLEX_BY_EXPANDED_COUNT[count] || 'flex-[2]';
    }, [infoCollapsed, flowsCollapsed, placesCollapsed, chatCollapsed]);
    return (<div className="flex flex-col gap-2 w-[30%] px-1 pt-4 h-full pb-1">
      <PanelSlot collapsed={infoCollapsed} expandedFlex={expandedFlex}>
        <RobotData isCollapsed={mounted ? infoCollapsed : false} onCollapseChange={handleInfoCollapse}/>
      </PanelSlot>
      
      <PanelSlot collapsed={placesCollapsed} expandedFlex={expandedFlex}>
        <PlacesWaypointsPanel isCollapsed={mounted ? placesCollapsed : false} onCollapseChange={handlePlacesCollapse}/>
      </PanelSlot>
      <PanelSlot collapsed={chatCollapsed} expandedFlex={expandedFlex}>
        <ChatContainer isCollapsed={mounted ? chatCollapsed : true} onCollapseChange={handleChatCollapse}/>
      </PanelSlot>
    </div>);
}
