'use client';
import { motion } from 'framer-motion';
import { Map, Brain } from 'lucide-react';
import { useLanguage } from '@/contexts/LanguageContext';
export type MapTab = 'maps' | 'memories';
interface MapTabSliderProps {
    activeTab: MapTab;
    onTabChange: (tab: MapTab) => void;
}
export default function MapTabSlider({ activeTab, onTabChange }: MapTabSliderProps) {
    const { t } = useLanguage();
    // Only the Maps tab exists. With one tab the slider has nothing to switch
    // between, so the maps page hides it.
    const tabs = [
        { key: 'maps' as const, label: t('mapsPage', 'tabMaps'), icon: Map },
    ];
    const count = tabs.length;
    const activeIndex = Math.max(0, tabs.findIndex((tab) => tab.key === activeTab));
    return (<div className="relative flex bg-gray-100 dark:bg-gray-800/60 rounded-xl p-1 mb-3">
      {tabs.map((tab) => {
            const isActive = activeTab === tab.key;
            return (<button key={tab.key} onClick={() => onTabChange(tab.key)} className={`relative z-10 flex-1 flex items-center justify-center gap-1.5 py-2 text-sm font-medium rounded-lg transition-colors duration-200 ${isActive
                    ? 'text-purple-700 dark:text-purple-300'
                    : 'text-gray-500 dark:text-gray-400 hover:text-gray-700 dark:hover:text-gray-300'}`}>
            <tab.icon size={15}/>
            {tab.label}
          </button>);
        })}
      <motion.div className="absolute top-1 bottom-1 rounded-lg bg-white dark:bg-gray-700/80 shadow-sm" style={{ width: `calc((100% - 8px) / ${count})` }} animate={{ left: `calc(4px + ${activeIndex} * (100% - 8px) / ${count})` }} transition={{ type: 'spring', stiffness: 350, damping: 30 }}/>
    </div>);
}
