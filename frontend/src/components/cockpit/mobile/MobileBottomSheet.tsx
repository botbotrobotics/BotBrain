'use client';
import { useEffect, useRef, type ComponentType } from 'react';
import { motion, useMotionValue, useDragControls, useTransform, animate, AnimatePresence, } from 'framer-motion';
import { ChevronUp } from 'lucide-react';
import { cn } from '@/utils/cn';
import MobileSheetTabs, { SheetTabKey } from './MobileSheetTabs';
import MobileRobotData from './MobileRobotData';
import MobileActionsGrid from './MobileActionsGrid';
import MobilePlacesTab from './MobilePlacesTab';
import MobileChatTab from './MobileChatTab';
import MobileMapTab from './MobileMapTab';
// Required lazily: export-oss.js deletes the flows tab in builds without the
// flow system, and tsc resolves a static specifier even inside a dead branch.
const MobileFlowsTab: ComponentType = () => null;
export type SheetState = 'collapsed' | 'expanded';
export const MOBILE_SHEET_COLLAPSED_HEIGHT = 84;
export const TABLET_SHEET_COLLAPSED_HEIGHT = 104;
export function getSheetCollapsedHeight(variant: 'phone' | 'tablet') {
    return variant === 'tablet'
        ? TABLET_SHEET_COLLAPSED_HEIGHT
        : MOBILE_SHEET_COLLAPSED_HEIGHT;
}
export default function MobileBottomSheet({ state, onStateChange, activeTab, onTabChange, visible, sheetHeightPx, variant = 'phone', }: {
    state: SheetState;
    onStateChange: (s: SheetState) => void;
    activeTab: SheetTabKey;
    onTabChange: (t: SheetTabKey) => void;
    visible: boolean;
    sheetHeightPx: number;
    variant?: 'phone' | 'tablet';
}) {
    const dragControls = useDragControls();
    const contentRef = useRef<HTMLDivElement>(null);
    const isTablet = variant === 'tablet';
    const collapsedHeight = getSheetCollapsedHeight(variant);
    const collapsedY = Math.max(sheetHeightPx - collapsedHeight, 0);
    const y = useMotionValue(collapsedY);
    const targetY = !visible
        ? sheetHeightPx
        : state === 'expanded'
            ? 0
            : collapsedY;
    const backdropOpacity = useTransform(y, [collapsedY, 0], [0, 0.55]);
    useEffect(() => {
        const controls = animate(y, targetY, {
            type: 'spring',
            damping: 34,
            stiffness: 340,
        });
        return () => controls.stop();
    }, [targetY, y]);
    useEffect(() => {
        if (state === 'collapsed' && contentRef.current) {
            contentRef.current.scrollTop = 0;
        }
    }, [state]);
    const sheetExpanded = state === 'expanded';
    return (<>
      <motion.div style={{ opacity: backdropOpacity }} onClick={() => onStateChange('collapsed')} className={cn('absolute inset-0 z-30 bg-botbot-darkest', sheetExpanded ? 'pointer-events-auto' : 'pointer-events-none')}/>

      <div className="absolute inset-x-0 bottom-0 z-40 flex justify-center pointer-events-none">
      <motion.div drag="y" dragListener={false} dragControls={dragControls} dragMomentum={false} onDrag={() => {
            const v = y.get();
            if (v < 0)
                y.set(0);
            else if (v > collapsedY)
                y.set(collapsedY);
        }} onDragEnd={(_, info) => {
            const vel = info.velocity.y;
            const current = y.get();
            const midpoint = collapsedY / 2;
            let next: SheetState;
            if (vel < -400)
                next = 'expanded';
            else if (vel > 400)
                next = 'collapsed';
            else
                next = current < midpoint ? 'expanded' : 'collapsed';
            onStateChange(next);
        }} style={{ y, height: sheetHeightPx }} className={cn('relative flex flex-col rounded-t-[32px] overflow-hidden isolate pointer-events-auto', 'shadow-[0_-24px_60px_-12px_rgba(130,29,183,0.45),0_-4px_24px_rgba(0,0,0,0.35)]', 'pb-[env(safe-area-inset-bottom)]', isTablet ? 'w-full max-w-[900px]' : 'w-full')}>
        {/* Glass base — frosted purple */}
        <div aria-hidden className="absolute inset-0 -z-20
            bg-[linear-gradient(180deg,rgba(138,43,226,0.28)_0%,rgba(45,26,69,0.82)_35%,rgba(15,9,25,0.94)_100%)]
            backdrop-blur-3xl backdrop-saturate-150"/>
        {/* Glow orb — upper-left */}
        <div aria-hidden className="pointer-events-none absolute -z-10 -top-24 -left-16 w-64 h-64 rounded-full
            bg-[radial-gradient(circle,rgba(186,85,255,0.45)_0%,transparent_70%)]
            blur-2xl"/>
        {/* Glow orb — upper-right */}
        <div aria-hidden className="pointer-events-none absolute -z-10 -top-20 -right-20 w-64 h-64 rounded-full
            bg-[radial-gradient(circle,rgba(232,121,249,0.35)_0%,transparent_70%)]
            blur-2xl"/>
        {/* Top highlight edge */}
        <div aria-hidden className="pointer-events-none absolute inset-x-0 top-0 h-px
            bg-gradient-to-r from-transparent via-white/40 to-transparent"/>
        {/* Inner border */}
        <div aria-hidden className="pointer-events-none absolute inset-0 rounded-t-[32px] border-t border-white/15"/>

        {/* Drag handle + tabs */}
        <div onPointerDown={(e) => {
            dragControls.start(e);
        }} onClick={(e) => {
            if (state === 'collapsed') {
                e.stopPropagation();
                onStateChange('expanded');
            }
        }} className="flex-shrink-0 select-none cursor-grab active:cursor-grabbing" style={{ touchAction: 'none' }}>
          <div className="flex flex-col items-center pt-3 pb-1.5">
            <div className="w-11 h-[5px] rounded-full bg-gradient-to-r from-white/25 via-white/50 to-white/25 shadow-[0_0_8px_rgba(255,255,255,0.2)]"/>
          </div>

          <MobileSheetTabs activeTab={activeTab} onTabChange={onTabChange} variant={variant}/>

          <AnimatePresence>
            {state === 'collapsed' && (<motion.div initial={{ opacity: 0 }} animate={{ opacity: 1 }} exit={{ opacity: 0 }} transition={{ duration: 0.15 }} className="flex items-center justify-center gap-1 text-white/35 text-[10px] font-semibold tracking-[0.14em] uppercase pb-1">
                <ChevronUp className="w-3 h-3"/>
                <span>Pull up</span>
              </motion.div>)}
          </AnimatePresence>
        </div>

        {/* Divider under header */}
        <div aria-hidden className="flex-shrink-0 mx-6 h-px bg-gradient-to-r from-transparent via-white/15 to-transparent"/>

        {/* Content */}
        <div ref={contentRef} className="mobile-glass-scroll flex-1 overflow-y-auto overscroll-contain px-2 pt-2 pb-2
            [&::-webkit-scrollbar]:w-1.5
            [&::-webkit-scrollbar-track]:bg-transparent
            [&::-webkit-scrollbar-thumb]:bg-[rgba(186,85,255,0.35)]
            [&::-webkit-scrollbar-thumb]:rounded-full
            [&::-webkit-scrollbar-thumb]:border-0
            hover:[&::-webkit-scrollbar-thumb]:bg-[rgba(186,85,255,0.6)]" style={{
            touchAction: 'pan-y',
            scrollbarWidth: 'thin',
            scrollbarColor: 'rgba(186,85,255,0.4) transparent',
        }}>
          {activeTab !== 'map' && (<div className="px-1 pb-3">
              <MobileRobotData />
            </div>)}
          {activeTab === 'places' && <MobilePlacesTab />}
          {activeTab === 'controls' && <MobileActionsGrid />}
          
          {activeTab === 'chat' && <MobileChatTab />}
          {activeTab === 'map' && <MobileMapTab />}
        </div>
      </motion.div>
      </div>
    </>);
}
