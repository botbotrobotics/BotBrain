'use client';

import { useState, useCallback, useRef } from 'react';
import UnifiedDetections, { UnifiedDetectionsRef } from '@/components/unified-detections';
import UnifiedFilterBar from '@/components/unified-filter-bar';
import type {
  TimeFilter,
  ImageFilter,
  ConfidenceFilter,
} from '@/types/detection.types';

export default function RecentDetectionsTab() {
  // Filters
  const [timeFilter, setTimeFilter] = useState<TimeFilter>('all');
  const [imageFilter, setImageFilter] = useState<ImageFilter>('all');
  const [confidenceFilter, setConfidenceFilter] = useState<ConfidenceFilter>('all');

  // Counts
  const [totalCount, setTotalCount] = useState(0);
  const [filteredCount, setFilteredCount] = useState(0);

  // Refs
  const scrollContainerRef = useRef<HTMLDivElement>(null);
  const unifiedDetectionsRef = useRef<UnifiedDetectionsRef>(null);

  const handleClearFilters = useCallback(() => {
    setTimeFilter('all');
    setImageFilter('all');
    setConfidenceFilter('all');
  }, []);

  return (
    <div className="h-full flex flex-col">
      {/* Filter Bar */}
      <div className="mb-3 flex-shrink-0">
        <UnifiedFilterBar
          timeFilter={timeFilter}
          setTimeFilter={setTimeFilter}
          imageFilter={imageFilter}
          setImageFilter={setImageFilter}
          confidenceFilter={confidenceFilter}
          setConfidenceFilter={setConfidenceFilter}
          totalCount={totalCount}
          filteredCount={filteredCount}
          onClearFilters={handleClearFilters}
          onDeleteAll={() => unifiedDetectionsRef.current?.triggerDeleteAll()}
        />
      </div>

      {/* Detection Gallery - Full Width */}
      <div className="flex-1 min-h-0 bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg p-4 overflow-hidden">
        <div ref={scrollContainerRef} className="h-full overflow-y-auto custom-scrollbar">
          <UnifiedDetections
            ref={unifiedDetectionsRef}
            timeFilter={timeFilter}
            imageFilter={imageFilter}
            confidenceFilter={confidenceFilter}
            onTotalCountChange={setTotalCount}
            onFilteredCountChange={setFilteredCount}
            scrollContainerRef={scrollContainerRef}
            expandedView={true}
          />
        </div>
      </div>
    </div>
  );
}
