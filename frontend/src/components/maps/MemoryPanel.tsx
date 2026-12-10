'use client';

import { useState, useEffect, useCallback } from 'react';
import { Search, Camera, X, Brain, Box, MapPin, Clock, Loader2, Trash2 } from 'lucide-react';
import { motion, AnimatePresence } from 'framer-motion';
import type { SpatialMemoryRow, MemorySummary } from '@/services/spatial-memory';
import { getZoneColor } from '@/utils/pin-clustering';
import Popup from '@/components/ui/popup';

interface MemoryPanelProps {
  memories: SpatialMemoryRow[];
  selectedMemoryId: string | null;
  onSelectMemory: (id: string | null) => void;
  onSearch: (query: string) => Promise<void>;
  onClearSearch: () => void;
  onManualCapture: () => Promise<void>;
  getImageUrl: (imagePath: string) => Promise<string | null>;
  summary: MemorySummary | null;
  isLoading: boolean;
  isSearching: boolean;
  searchQuery: string;
  onRefresh: () => Promise<void>;
  onDeleteAll: () => Promise<{ success: boolean; count: number }>;
  totalMemories: number;
}

function timeAgo(dateStr: string): string {
  const now = Date.now();
  const then = new Date(dateStr).getTime();
  const diffMs = now - then;
  const mins = Math.floor(diffMs / 60000);
  if (mins < 1) return 'just now';
  if (mins < 60) return `${mins}m ago`;
  const hrs = Math.floor(mins / 60);
  if (hrs < 24) return `${hrs}h ago`;
  const days = Math.floor(hrs / 24);
  if (days < 7) return `${days}d ago`;
  return new Date(dateStr).toLocaleDateString();
}

function MemoryCard({
  memory,
  isSelected,
  onSelect,
  getImageUrl,
}: {
  memory: SpatialMemoryRow;
  isSelected: boolean;
  onSelect: () => void;
  getImageUrl: (path: string) => Promise<string | null>;
}) {
  const [imageUrl, setImageUrl] = useState<string | null>(null);

  useEffect(() => {
    let cancelled = false;
    if (memory.image_path) {
      getImageUrl(memory.image_path).then(url => {
        if (!cancelled) setImageUrl(url);
      });
    }
    return () => { cancelled = true; };
  }, [memory.image_path, getImageUrl]);

  const zoneColor = getZoneColor(memory.zone_label);
  const objectCount = (memory.objects || []).length;

  return (
    <motion.button
      layout
      onClick={onSelect}
      className={`w-full text-left flex gap-2.5 p-2.5 rounded-lg transition-all duration-150 border ${
        isSelected
          ? 'bg-purple-50 dark:bg-purple-900/20 border-purple-300 dark:border-purple-600 shadow-sm'
          : 'bg-white dark:bg-gray-800/50 border-gray-100 dark:border-gray-700/50 hover:bg-gray-50 dark:hover:bg-gray-800'
      }`}
    >
      {/* Thumbnail */}
      <div className="w-16 h-16 rounded-lg overflow-hidden bg-gray-100 dark:bg-gray-700 flex-shrink-0">
        {imageUrl ? (
          <img src={imageUrl} alt="" className="w-full h-full object-cover" />
        ) : (
          <div className="w-full h-full flex items-center justify-center">
            <Brain size={20} className="text-gray-400" />
          </div>
        )}
      </div>

      {/* Content */}
      <div className="flex-1 min-w-0">
        <p className="text-xs text-gray-700 dark:text-gray-300 line-clamp-2 leading-relaxed">
          {memory.description}
        </p>
        <div className="flex items-center gap-1.5 mt-1.5 flex-wrap">
          {memory.zone_label && (
            <span
              className="text-[10px] font-medium px-1.5 py-0.5 rounded-full text-white"
              style={{ backgroundColor: zoneColor }}
            >
              {memory.zone_label}
            </span>
          )}
          {objectCount > 0 && (
            <span className="text-[10px] text-gray-500 dark:text-gray-400 flex items-center gap-0.5">
              <Box size={9} />
              {objectCount}
            </span>
          )}
          <span className="text-[10px] text-gray-400 dark:text-gray-500 flex items-center gap-0.5 ml-auto">
            <Clock size={9} />
            {timeAgo(memory.created_at)}
          </span>
        </div>
      </div>
    </motion.button>
  );
}

export default function MemoryPanel({
  memories,
  selectedMemoryId,
  onSelectMemory,
  onSearch,
  onClearSearch,
  onManualCapture,
  getImageUrl,
  summary,
  isLoading,
  isSearching,
  searchQuery,
  onRefresh,
  onDeleteAll,
  totalMemories,
}: MemoryPanelProps) {
  const [inputValue, setInputValue] = useState(searchQuery);
  const [isCapturing, setIsCapturing] = useState(false);
  const [showClearConfirm, setShowClearConfirm] = useState(false);
  const [isClearing, setIsClearing] = useState(false);

  const handleClearAll = useCallback(async () => {
    setIsClearing(true);
    try {
      const result = await onDeleteAll();
      if (result.success) {
        setShowClearConfirm(false);
      }
    } finally {
      setIsClearing(false);
    }
  }, [onDeleteAll]);

  const handleSearch = useCallback(async () => {
    if (inputValue.trim()) {
      await onSearch(inputValue.trim());
    }
  }, [inputValue, onSearch]);

  const handleClear = useCallback(() => {
    setInputValue('');
    onClearSearch();
  }, [onClearSearch]);

  const handleCapture = useCallback(async () => {
    setIsCapturing(true);
    try {
      await onManualCapture();
      await onRefresh();
    } finally {
      setIsCapturing(false);
    }
  }, [onManualCapture, onRefresh]);

  return (
    <>
    <div className="flex flex-col h-full">
      {/* Search Bar */}
      <div className="relative mb-3">
        <Search size={14} className="absolute left-3 top-1/2 -translate-y-1/2 text-gray-400" />
        <input
          type="text"
          value={inputValue}
          onChange={(e) => setInputValue(e.target.value)}
          onKeyDown={(e) => e.key === 'Enter' && handleSearch()}
          placeholder="Search memories semantically..."
          className="w-full pl-8 pr-8 py-2 text-sm bg-white dark:bg-gray-800/60 border border-gray-200 dark:border-gray-700 rounded-lg text-gray-700 dark:text-gray-300 placeholder-gray-400 focus:outline-none focus:ring-2 focus:ring-purple-500/30 focus:border-purple-400 transition-all"
        />
        {(inputValue || searchQuery) && (
          <button
            onClick={handleClear}
            className="absolute right-2 top-1/2 -translate-y-1/2 p-0.5 text-gray-400 hover:text-gray-600 dark:hover:text-gray-300"
          >
            <X size={14} />
          </button>
        )}
      </div>

      {/* Stats Row */}
      {summary && (
        <div className="flex flex-wrap gap-1.5 mb-3">
          <span className="text-[10px] font-medium px-2 py-0.5 rounded-full bg-purple-100 dark:bg-purple-900/30 text-purple-600 dark:text-purple-400">
            {summary.count} memories
          </span>
          <span className="text-[10px] font-medium px-2 py-0.5 rounded-full bg-blue-100 dark:bg-blue-900/30 text-blue-600 dark:text-blue-400">
            {summary.zones.length} zones
          </span>
          {summary.topObjects.slice(0, 2).map((obj) => (
            <span
              key={obj}
              className="text-[10px] font-medium px-2 py-0.5 rounded-full bg-gray-100 dark:bg-gray-700 text-gray-600 dark:text-gray-400"
            >
              {obj}
            </span>
          ))}
        </div>
      )}

      {/* Manual Capture + Clear All */}
      <div className="flex items-stretch gap-2 mb-3">
        <button
          onClick={handleCapture}
          disabled={isCapturing}
          className="flex-1 flex items-center justify-center gap-2 py-2 text-sm font-medium rounded-lg bg-purple-600 hover:bg-purple-700 text-white transition-colors disabled:opacity-50 disabled:cursor-not-allowed"
        >
          {isCapturing ? (
            <Loader2 size={14} className="animate-spin" />
          ) : (
            <Camera size={14} />
          )}
          {isCapturing ? 'Capturing...' : 'Capture Memory'}
        </button>
        {totalMemories > 0 && (
          <button
            onClick={() => setShowClearConfirm(true)}
            aria-label="Delete all memories"
            title="Delete all memories"
            className="flex items-center justify-center px-2.5 rounded-lg border border-gray-200 dark:border-gray-700 bg-white dark:bg-gray-800/60 text-gray-500 hover:text-red-600 hover:border-red-300 dark:hover:border-red-700 hover:bg-red-50 dark:hover:bg-red-900/20 transition-colors"
          >
            <Trash2 size={14} />
          </button>
        )}
      </div>

      {/* Search indicator */}
      {searchQuery && (
        <div className="flex items-center gap-2 mb-2 text-xs text-purple-600 dark:text-purple-400">
          <Search size={12} />
          <span>Results for &ldquo;{searchQuery}&rdquo;</span>
          <button onClick={handleClear} className="ml-auto underline text-gray-400 hover:text-gray-600">
            Clear
          </button>
        </div>
      )}

      {/* Loading State */}
      {(isLoading || isSearching) && (
        <div className="flex items-center justify-center py-8">
          <Loader2 size={20} className="animate-spin text-purple-500" />
        </div>
      )}

      {/* Memory List */}
      {!isLoading && !isSearching && (
        <div className="flex-1 overflow-y-auto space-y-1.5 min-h-0 pr-0.5 custom-scrollbar">
          <AnimatePresence mode="popLayout">
            {memories.length > 0 ? (
              memories.map((memory) => (
                <MemoryCard
                  key={memory.id}
                  memory={memory}
                  isSelected={selectedMemoryId === memory.id}
                  onSelect={() => onSelectMemory(memory.id)}
                  getImageUrl={getImageUrl}
                />
              ))
            ) : (
              <motion.div
                initial={{ opacity: 0 }}
                animate={{ opacity: 1 }}
                className="flex flex-col items-center justify-center py-12 text-center"
              >
                <Brain size={32} className="text-gray-300 dark:text-gray-600 mb-3" />
                <p className="text-sm text-gray-500 dark:text-gray-400 font-medium">
                  No memories yet
                </p>
                <p className="text-xs text-gray-400 dark:text-gray-500 mt-1">
                  Capture memories while exploring to build your spatial map
                </p>
              </motion.div>
            )}
          </AnimatePresence>
        </div>
      )}
    </div>

    <Popup
      isOpen={showClearConfirm}
      onClose={() => { if (!isClearing) setShowClearConfirm(false); }}
      title=""
      className="w-full max-w-md"
    >
      <div className="flex flex-col items-center text-center space-y-6 py-4">
        <div className="w-20 h-20 rounded-full bg-red-100 dark:bg-red-900/20 flex items-center justify-center">
          <Trash2 className="w-10 h-10 text-red-600 dark:text-red-400" />
        </div>

        <div className="space-y-2">
          <h3 className="text-xl font-semibold text-gray-800 dark:text-white">
            Clear all memories?
          </h3>
          <p className="text-gray-600 dark:text-gray-400 max-w-sm">
            This will permanently delete{' '}
            <span className="font-semibold text-gray-800 dark:text-white">
              {totalMemories} memor{totalMemories === 1 ? 'y' : 'ies'}
            </span>{' '}
            and their captured images.
          </p>
          <p className="text-sm text-gray-500 dark:text-gray-500">
            This action cannot be undone.
          </p>
        </div>

        <div className="flex gap-3 w-full pt-2">
          <button
            onClick={() => { if (!isClearing) setShowClearConfirm(false); }}
            disabled={isClearing}
            className={`flex-1 py-2 text-sm font-medium rounded-lg border border-gray-200 dark:border-gray-700 bg-white dark:bg-gray-800/60 text-gray-700 dark:text-gray-300 hover:bg-gray-50 dark:hover:bg-gray-800 transition-colors ${isClearing ? 'opacity-50 cursor-not-allowed' : ''}`}
          >
            Cancel
          </button>
          <button
            onClick={handleClearAll}
            disabled={isClearing}
            className={`flex-1 flex items-center justify-center gap-2 py-2 text-sm font-medium rounded-lg bg-red-600 hover:bg-red-700 text-white transition-colors ${isClearing ? 'opacity-50 cursor-not-allowed' : ''}`}
          >
            {isClearing && <Loader2 size={14} className="animate-spin" />}
            {isClearing ? 'Deleting...' : 'Delete'}
          </button>
        </div>
      </div>
    </Popup>
    </>
  );
}
