import { useState, useEffect, useCallback, useRef } from 'react';
import {
  spatialMemoryService,
  type SpatialMemoryRow,
  type SpatialMemoryMatch,
  type MemorySummary,
} from '@/services/spatial-memory';

interface UseSpatialMemoriesParams {
  openaiApiKey: string;
}

interface UseSpatialMemoriesReturn {
  memories: SpatialMemoryRow[];
  selectedMemoryId: string | null;
  setSelectedMemoryId: (id: string | null) => void;
  isLoading: boolean;
  isSearching: boolean;
  searchQuery: string;
  summary: MemorySummary | null;
  searchMemories: (query: string) => Promise<void>;
  clearSearch: () => void;
  updateMemory: (id: string, fields: { description?: string; tags?: string[]; zone_label?: string | null }) => Promise<boolean>;
  deleteMemory: (id: string) => Promise<boolean>;
  deleteAllMemories: () => Promise<{ success: boolean; count: number }>;
  refreshMemories: () => Promise<void>;
  getImageUrl: (imagePath: string) => Promise<string | null>;
}

export default function useSpatialMemories({ openaiApiKey }: UseSpatialMemoriesParams): UseSpatialMemoriesReturn {
  const [memories, setMemories] = useState<SpatialMemoryRow[]>([]);
  const [allMemories, setAllMemories] = useState<SpatialMemoryRow[]>([]);
  const [selectedMemoryId, setSelectedMemoryId] = useState<string | null>(null);
  const [isLoading, setIsLoading] = useState(true);
  const [isSearching, setIsSearching] = useState(false);
  const [searchQuery, setSearchQuery] = useState('');
  const [summary, setSummary] = useState<MemorySummary | null>(null);
  const imageUrlCache = useRef(new Map<string, string>());

  const loadMemories = useCallback(async () => {
    setIsLoading(true);
    try {
      const [data, summaryData] = await Promise.all([
        spatialMemoryService.listMemories({ limit: 200 }),
        spatialMemoryService.getMemorySummary(),
      ]);
      setAllMemories(data);
      setMemories(data);
      setSummary(summaryData);
    } catch (err) {
      console.error('[useSpatialMemories] Load failed:', err);
    } finally {
      setIsLoading(false);
    }
  }, []);

  useEffect(() => {
    loadMemories();
  }, [loadMemories]);

  const searchMemoriesFn = useCallback(async (query: string) => {
    if (!query.trim()) {
      setMemories(allMemories);
      setSearchQuery('');
      return;
    }
    setIsSearching(true);
    setSearchQuery(query);
    try {
      const results = await spatialMemoryService.searchMemories(query, openaiApiKey, { limit: 50 });
      setMemories(results as SpatialMemoryRow[]);
    } catch (err) {
      console.error('[useSpatialMemories] Search failed:', err);
    } finally {
      setIsSearching(false);
    }
  }, [openaiApiKey, allMemories]);

  const clearSearch = useCallback(() => {
    setSearchQuery('');
    setMemories(allMemories);
  }, [allMemories]);

  const updateMemoryFn = useCallback(async (
    id: string,
    fields: { description?: string; tags?: string[]; zone_label?: string | null }
  ): Promise<boolean> => {
    const success = await spatialMemoryService.updateMemory(id, fields, openaiApiKey);
    if (success) {
      const updateRow = (rows: SpatialMemoryRow[]) =>
        rows.map(m => m.id === id ? { ...m, ...fields } : m);
      setMemories(updateRow);
      setAllMemories(updateRow);
    }
    return success;
  }, [openaiApiKey]);

  const deleteMemoryFn = useCallback(async (id: string): Promise<boolean> => {
    const success = await spatialMemoryService.deleteMemory(id);
    if (success) {
      const filterRow = (rows: SpatialMemoryRow[]) => rows.filter(m => m.id !== id);
      setMemories(filterRow);
      setAllMemories(filterRow);
      if (selectedMemoryId === id) setSelectedMemoryId(null);
      // Update summary
      setSummary(prev => prev ? { ...prev, count: prev.count - 1 } : prev);
    }
    return success;
  }, [selectedMemoryId]);

  const deleteAllMemoriesFn = useCallback(async () => {
    const result = await spatialMemoryService.deleteAllMemories();
    if (result.success) {
      setMemories([]);
      setAllMemories([]);
      setSelectedMemoryId(null);
      setSummary(null);
      imageUrlCache.current.clear();
    }
    return result;
  }, []);

  const getImageUrl = useCallback(async (imagePath: string): Promise<string | null> => {
    const cached = imageUrlCache.current.get(imagePath);
    if (cached) return cached;
    const url = await spatialMemoryService.getSignedUrl(imagePath);
    if (url) imageUrlCache.current.set(imagePath, url);
    return url;
  }, []);

  return {
    memories,
    selectedMemoryId,
    setSelectedMemoryId,
    isLoading,
    isSearching,
    searchQuery,
    summary,
    searchMemories: searchMemoriesFn,
    clearSearch,
    updateMemory: updateMemoryFn,
    deleteMemory: deleteMemoryFn,
    deleteAllMemories: deleteAllMemoriesFn,
    refreshMemories: loadMemories,
    getImageUrl,
  };
}
