'use client';

import Container from '@/ui/container';
import RingGauge from './ring-gauge';
import { MenuActionType } from '../types/RobotActionTypes';
import useMenuActions from '@/hooks/useMenuActions';
import useRobotBatteryState from '@/hooks/ros/useRobotBatteryState';
import useRobotSpeed from '@/hooks/ros/useRobotSpeed';
import { memo, useEffect } from 'react';
import { useLanguage } from '@/contexts/LanguageContext';
import { Info, ChevronUp, ChevronDown } from 'lucide-react';

interface RobotDataProps {
  isCollapsed?: boolean;
  onCollapseChange?: (collapsed: boolean) => void;
}

function RobotDataImpl({ isCollapsed = false, onCollapseChange }: RobotDataProps) {
  const menuActions = useMenuActions();
  const { t } = useLanguage();

  const actions: MenuActionType[] = [
    // Removed fullscreen and menu buttons
  ];

  const battery = useRobotBatteryState();
  const { speed, maxSpeed } = useRobotSpeed();

  const gaugeContainerClasses =
    'flex-1 min-w-[45%] max-w-full p-3 md:p-4 outline outline-1 outline-gray-200 dark:outline-black rounded-default-border flex flex-col items-center justify-center';

  useEffect(() => {
    // console.log('render robot-data.tsx');
  }, [battery, speed]);

  const handleExpand = () => onCollapseChange?.(false);
  const handleCollapse = () => onCollapseChange?.(true);

  if (isCollapsed) {
    return (
      <div className="w-full flex items-center gap-2 bg-white dark:bg-botbot-dark rounded-default-border border border-gray-200 dark:border-black px-3 py-2">
        <Info className="w-4 h-4" />
        <span className="text-sm font-medium">{t('robotData', 'title')}</span>
        <div className="flex-1" />
        <button
          onClick={handleExpand}
          className="flex-shrink-0 p-2 rounded-full hover:bg-gray-100 dark:hover:bg-botbot-darker transition-colors"
          title="Expand"
        >
          <ChevronUp className="w-4 h-4 text-gray-500 dark:text-gray-400" />
        </button>
      </div>
    );
  }

  return (
    <Container
      title={
        <div className="flex items-center">
          <Info className="mr-2 w-5 h-5" />
          <span>{t('robotData', 'title')}</span>
        </div>
      }
      actions={actions}
      className="h-full"
      customActions={
        <button
          onClick={handleCollapse}
          className="p-1.5 rounded-lg hover:bg-gray-100 dark:hover:bg-botbot-dark transition-colors"
          title="Collapse"
        >
          <ChevronDown className="w-4 h-4 text-gray-500 dark:text-gray-400" />
        </button>
      }
      customContentClasses="w-full h-min flex flex-col justify-between overflow-auto hide-scrollbar pt-1"
    >
      <div className="w-full flex flex-col items-center justify-center">
        <div className="w-full flex flex-row flex-wrap justify-between gap-2 mt-2">
          <div className={gaugeContainerClasses}>
            <RingGauge
              value={battery.percentage * 100}
              unit="%"
              label={t('robotData', 'battery')}
              variant="battery"
            />
          </div>

          <div className={gaugeContainerClasses}>
            <RingGauge
              value={speed}
              maxValue={maxSpeed}
              unit="m/s"
              label={t('robotData', 'speed')}
              variant="speed"
              decimalPlaces={1}
              gradientColors={['#22c55e', '#facc15', '#f97316', '#ef4444']}
            />
          </div>
        </div>
      </div>
    </Container>
  );
}

export default memo(RobotDataImpl);
