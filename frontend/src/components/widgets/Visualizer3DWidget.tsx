'use client';

import { useState, useRef, useEffect } from 'react';
import dynamic from 'next/dynamic';
import { Widget } from './Widget';
import ViewerBoundary from '../viewer-boundary';
import { useLanguage } from '@/contexts/LanguageContext';

const Robot3DViewer = dynamic(
  () => import('../robot-3d-viewer').then((mod) => mod.Robot3DViewer),
  { ssr: false }
);

interface Visualizer3DWidgetProps {
  id: string;
  onRemove: (id: string) => void;
  onStartDrag?: (id: string) => void;
  onEndDrag?: (id: string) => void;
  initialPosition?: { x: number; y: number };
  initialSize?: { width: number; height: number };
}

export function Visualizer3DWidget({
  id,
  onRemove,
  onStartDrag,
  onEndDrag,
  initialPosition,
  initialSize = { width: 500, height: 500 },
}: Visualizer3DWidgetProps) {
  const [containerSize, setContainerSize] = useState({
    width: initialSize.width,
    height: initialSize.height,
  });
  const widgetContainerRef = useRef<HTMLDivElement>(null);
  const { t } = useLanguage();

  // Track widget size so the 3D canvas follows resizes
  useEffect(() => {
    const container = widgetContainerRef.current;
    if (!container) return;

    const resizeObserver = new ResizeObserver((entries) => {
      if (entries.length > 0) {
        const { width, height } = entries[0].contentRect;
        setContainerSize({ width, height });
      }
    });

    resizeObserver.observe(container);

    return () => {
      resizeObserver.disconnect();
    };
  }, []);

  return (
    <Widget
      id={id}
      title={t('myUI', 'widget3DVisualization')}
      onRemove={onRemove}
      onStartDrag={onStartDrag}
      onEndDrag={onEndDrag}
      initialPosition={initialPosition}
      initialSize={initialSize}
      minWidth={400}
      minHeight={400}
    >
      <div ref={widgetContainerRef} className="h-full flex flex-col">
        <div className="flex-1 relative bg-gray-900 dark:bg-black rounded-md overflow-hidden">
          <ViewerBoundary>
            <Robot3DViewer canvasInitialHeight={containerSize.height} />
          </ViewerBoundary>
        </div>
      </div>
    </Widget>
  );
}
