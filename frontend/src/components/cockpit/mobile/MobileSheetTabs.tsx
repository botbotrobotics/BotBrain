'use client';
import { motion } from 'framer-motion';
import { MapPin, Gamepad, Workflow, MessageCircle, Map } from 'lucide-react';
import { cn } from '@/utils/cn';
export type SheetTabKey = 'places' | 'controls' | 'flows' | 'chat' | 'map';
const TABS: {
    key: SheetTabKey;
    label: string;
    Icon: typeof MapPin;
}[] = [
    { key: 'places', label: 'Places', Icon: MapPin },
    { key: 'controls', label: 'Actions', Icon: Gamepad },
    { key: 'chat', label: 'Chat', Icon: MessageCircle },
    { key: 'map', label: 'Map', Icon: Map },
];
export default function MobileSheetTabs({ activeTab, onTabChange, variant = 'phone', }: {
    activeTab: SheetTabKey;
    onTabChange: (tab: SheetTabKey) => void;
    variant?: 'phone' | 'tablet';
}) {
    const isTablet = variant === 'tablet';
    return (<div className={cn('flex items-center gap-1 w-full select-none', isTablet ? 'px-5 py-2' : 'px-3 py-1.5')}>
      {TABS.map(({ key, label, Icon }) => {
            const active = activeTab === key;
            return (<button key={key} onClick={(e) => {
                    e.stopPropagation();
                    onTabChange(key);
                }} onPointerDown={(e) => e.stopPropagation()} className={cn('relative flex-1 flex items-center justify-center gap-1.5 rounded-full transition-colors touch-manipulation', isTablet ? 'h-12' : 'h-10', active ? 'text-white' : 'text-white/55 hover:text-white/85')}>
            {active && (<motion.div layoutId="sheet-tab-indicator" transition={{ type: 'spring', damping: 28, stiffness: 340 }} className="absolute inset-0 rounded-full
                  bg-[linear-gradient(135deg,rgba(186,85,255,0.55)_0%,rgba(138,43,226,0.45)_100%)]
                  border border-white/30
                  shadow-[0_0_20px_rgba(186,85,255,0.45),inset_0_1px_0_rgba(255,255,255,0.25)]"/>)}
            <span className="relative flex items-center gap-1.5 drop-shadow-[0_1px_2px_rgba(0,0,0,0.35)]">
              <Icon className={isTablet ? 'w-5 h-5' : 'w-4 h-4'}/>
              <span className={cn('font-semibold tracking-wide', isTablet ? 'text-[15px]' : 'text-[13px]')}>
                {label}
              </span>
            </span>
          </button>);
        })}
    </div>);
}
