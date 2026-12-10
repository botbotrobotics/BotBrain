'use client';

import { useEffect, useRef } from 'react';
import { MapPin, Box } from 'lucide-react';
import { getZoneColor } from '@/utils/pin-clustering';

interface MemoryPinPreviewProps {
  description: string;
  zone_label: string | null;
  objectCount: number;
  imageUrl: string | null;
  position: { x: number; y: number };
  onClose: () => void;
}

export default function MemoryPinPreview({
  description,
  zone_label,
  objectCount,
  imageUrl,
  position,
  onClose,
}: MemoryPinPreviewProps) {
  const ref = useRef<HTMLDivElement>(null);

  useEffect(() => {
    const handler = (e: MouseEvent) => {
      if (ref.current && !ref.current.contains(e.target as Node)) {
        onClose();
      }
    };
    document.addEventListener('mousedown', handler);
    return () => document.removeEventListener('mousedown', handler);
  }, [onClose]);

  const zoneColor = getZoneColor(zone_label);

  return (
    <div
      ref={ref}
      className="absolute z-20 pointer-events-auto"
      style={{
        left: position.x,
        top: position.y,
        transform: 'translate(-50%, -100%) translateY(-12px)',
      }}
    >
      <div className="w-56 bg-white dark:bg-gray-800 rounded-xl shadow-xl border border-gray-200 dark:border-gray-700 overflow-hidden">
        {imageUrl && (
          <div className="h-28 w-full overflow-hidden">
            <img
              src={imageUrl}
              alt="Memory"
              className="w-full h-full object-cover"
            />
          </div>
        )}
        <div className="p-2.5">
          <p className="text-xs text-gray-700 dark:text-gray-300 line-clamp-2 leading-relaxed">
            {description}
          </p>
          <div className="flex items-center gap-1.5 mt-2">
            {zone_label && (
              <span
                className="text-[10px] font-medium px-1.5 py-0.5 rounded-full text-white"
                style={{ backgroundColor: zoneColor }}
              >
                {zone_label}
              </span>
            )}
            <span className="text-[10px] text-gray-500 dark:text-gray-400 flex items-center gap-0.5">
              <Box size={10} />
              {objectCount}
            </span>
          </div>
        </div>
      </div>
      {/* Arrow pointing down */}
      <div className="absolute left-1/2 -translate-x-1/2 bottom-0 translate-y-full">
        <div className="w-0 h-0 border-l-[6px] border-l-transparent border-r-[6px] border-r-transparent border-t-[6px] border-t-white dark:border-t-gray-800" />
      </div>
    </div>
  );
}
