'use client';
import { useEffect, useState, useRef, useCallback, useMemo, forwardRef, useImperativeHandle, } from 'react';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { subHours, subDays } from 'date-fns';
import { AlertCircle, Sparkles, Loader2, Trash2 } from 'lucide-react';
import DetectionCard from './detection-card';
import { getSignedImageUrl, deleteStorageImage } from '@/utils/supabase-storage';
import type { TimeFilter, ImageFilter, ConfidenceFilter, UnifiedDetection, YoloDetectionRaw, } from '@/types/detection.types';
import { toUnifiedDetection, matchesDetectionFilters } from '@/types/detection.types';
const ITEMS_PER_PAGE = 20;
const INITIAL_LOAD = 20;
export interface UnifiedDetectionsRef {
    triggerDeleteAll: () => void;
}
interface UnifiedDetectionsProps {
    timeFilter: TimeFilter;
    imageFilter: ImageFilter;
    confidenceFilter: ConfidenceFilter;
    onTotalCountChange?: (count: number) => void;
    onFilteredCountChange?: (count: number) => void;
    scrollContainerRef?: React.RefObject<HTMLDivElement | null>;
    expandedView?: boolean;
}
const UnifiedDetections = forwardRef<UnifiedDetectionsRef, UnifiedDetectionsProps>(({ timeFilter, imageFilter, confidenceFilter, onTotalCountChange, onFilteredCountChange, scrollContainerRef, expandedView = false, }, ref) => {
    const { supabase, user } = useSupabase();
    const [detections, setDetections] = useState<UnifiedDetection[]>([]);
    const [loading, setLoading] = useState(true);
    const [loadingMore, setLoadingMore] = useState(false);
    const [error, setError] = useState<string | null>(null);
    const [imageLoadingStates, setImageLoadingStates] = useState<Record<number, boolean>>({});
    const [hasMore, setHasMore] = useState(true);
    const [totalCount, setTotalCount] = useState<number | null>(null);
    const [deletingIds, setDeletingIds] = useState<Set<number>>(new Set());
    const [showDeleteConfirm, setShowDeleteConfirm] = useState<number | null>(null);
    const [showDeleteAllConfirm, setShowDeleteAllConfirm] = useState(false);
    const [isDeletingAll, setIsDeletingAll] = useState(false);
    const [currentPage, setCurrentPage] = useState(0);
    const observerRef = useRef<IntersectionObserver | null>(null);
    const loadMoreRef = useRef<HTMLDivElement>(null);
    const isLoadingRef = useRef(false);
    const hasMoreRef = useRef(true);
    const isMountedRef = useRef(true);
    // Get time cutoff based on filter
    const getTimeCutoff = useCallback((filter: TimeFilter): Date | null => {
        if (filter === 'all')
            return null;
        const now = new Date();
        switch (filter) {
            case '1h':
                return subHours(now, 1);
            case '6h':
                return subHours(now, 6);
            case '24h':
                return subHours(now, 24);
            case '7d':
                return subDays(now, 7);
            default:
                return null;
        }
    }, []);
    // Fetch detections
    const fetchDetections = useCallback(async () => {
        if (!supabase || !user || !isMountedRef.current)
            return;
        if (isLoadingRef.current)
            return;
        isLoadingRef.current = true;
        setLoading(true);
        setError(null);
        setCurrentPage(0);
        try {
            const timeCutoff = getTimeCutoff(timeFilter);
            let allDetections: UnifiedDetection[] = [];
            let yoloQuery = supabase
                .from('yolo_data')
                .select('*', { count: 'exact' })
                .eq('user_id', user.id);
            if (timeCutoff) {
                yoloQuery = yoloQuery.gte('created_at', timeCutoff.toISOString());
            }
            if (confidenceFilter !== 'all') {
                switch (confidenceFilter) {
                    case 'high':
                        yoloQuery = yoloQuery.gte('confidence_score', 0.9);
                        break;
                    case 'medium':
                        yoloQuery = yoloQuery.gte('confidence_score', 0.7).lt('confidence_score', 0.9);
                        break;
                    case 'low':
                        yoloQuery = yoloQuery.lt('confidence_score', 0.7);
                        break;
                }
            }
            const { data: yoloData, error: yoloError, count: yoloCount } = await yoloQuery
                .order('created_at', { ascending: false })
                .limit(INITIAL_LOAD) as {
                data: YoloDetectionRaw[] | null;
                error: Error | null;
                count: number | null;
            };
            if (yoloError)
                throw yoloError;
            const yoloTotal = yoloCount || 0;
            if (yoloData) {
                allDetections = yoloData.map((d) => toUnifiedDetection(d));
            }
            // Sort by created_at descending
            allDetections.sort((a, b) => new Date(b.created_at).getTime() - new Date(a.created_at).getTime());
            // Apply image filter client-side
            if (imageFilter === 'with-images') {
                allDetections = allDetections.filter((d) => d.image_link && d.image_link !== 'n/a');
            }
            else if (imageFilter === 'without-images') {
                allDetections = allDetections.filter((d) => !d.image_link || d.image_link === 'n/a');
            }
            // Take only first INITIAL_LOAD after sorting and filtering
            allDetections = allDetections.slice(0, INITIAL_LOAD);
            // Generate signed URLs
            const detectionsWithUrls = await Promise.all(allDetections.map(async (detection) => {
                const signed_url = await getSignedImageUrl(supabase, detection.image_link);
                return { ...detection, signed_url };
            }));
            if (isMountedRef.current) {
                setDetections(detectionsWithUrls);
                setTotalCount(yoloTotal);
                setHasMore(detectionsWithUrls.length === INITIAL_LOAD);
                hasMoreRef.current = detectionsWithUrls.length === INITIAL_LOAD;
                setCurrentPage(1);
            }
        }
        catch (err) {
            console.error('Error fetching detections:', err);
            if (isMountedRef.current) {
                setError('Failed to load detections');
            }
        }
        finally {
            if (isMountedRef.current) {
                setLoading(false);
                isLoadingRef.current = false;
            }
        }
    }, [
        supabase,
        user,
        timeFilter,
        confidenceFilter,
        imageFilter,
        getTimeCutoff,
    ]);
    // Fetch new detections for realtime updates
    const fetchNewDetections = useCallback(async () => {
        if (!supabase || !user || !isMountedRef.current || detections.length === 0)
            return;
        const mostRecentTimestamp = detections[0]?.created_at;
        if (!mostRecentTimestamp)
            return;
        try {
            const newDetections: UnifiedDetection[] = [];
            const { data: yoloData } = (await supabase
                .from('yolo_data')
                .select('*')
                .eq('user_id', user.id)
                .gt('created_at', mostRecentTimestamp)
                .order('created_at', { ascending: false })
                .limit(50)) as {
                data: YoloDetectionRaw[] | null;
            };
            if (yoloData) {
                newDetections.push(...yoloData.map((d) => toUnifiedDetection(d)));
            }
            if (newDetections.length > 0) {
                // Sort and add signed URLs
                newDetections.sort((a, b) => new Date(b.created_at).getTime() - new Date(a.created_at).getTime());
                const withUrls = await Promise.all(newDetections.map(async (d) => ({
                    ...d,
                    signed_url: await getSignedImageUrl(supabase, d.image_link),
                })));
                setDetections((prev) => {
                    const existingIds = new Set(prev.map((d) => d.id));
                    const unique = withUrls.filter((d) => !existingIds.has(d.id));
                    return [...unique, ...prev];
                });
            }
        }
        catch (err) {
            console.error('Error fetching new detections:', err);
        }
    }, [supabase, user, detections]);
    // Load more on scroll
    const loadMoreOnScroll = useCallback(async () => {
        if (!supabase || !user || !hasMoreRef.current || isLoadingRef.current || !isMountedRef.current)
            return;
        isLoadingRef.current = true;
        setLoadingMore(true);
        try {
            const timeCutoff = getTimeCutoff(timeFilter);
            const offset = detections.length;
            let newDetections: UnifiedDetection[] = [];
            let yoloQuery = supabase
                .from('yolo_data')
                .select('*')
                .eq('user_id', user.id);
            if (timeCutoff) {
                yoloQuery = yoloQuery.gte('created_at', timeCutoff.toISOString());
            }
            if (confidenceFilter !== 'all') {
                switch (confidenceFilter) {
                    case 'high':
                        yoloQuery = yoloQuery.gte('confidence_score', 0.9);
                        break;
                    case 'medium':
                        yoloQuery = yoloQuery.gte('confidence_score', 0.7).lt('confidence_score', 0.9);
                        break;
                    case 'low':
                        yoloQuery = yoloQuery.lt('confidence_score', 0.7);
                        break;
                }
            }
            const { data: yoloData } = await yoloQuery
                .order('created_at', { ascending: false })
                .range(offset, offset + ITEMS_PER_PAGE - 1) as {
                data: YoloDetectionRaw[] | null;
            };
            if (yoloData) {
                newDetections.push(...yoloData.map((d) => toUnifiedDetection(d)));
            }
            // Sort and filter
            newDetections.sort((a, b) => new Date(b.created_at).getTime() - new Date(a.created_at).getTime());
            if (imageFilter === 'with-images') {
                newDetections = newDetections.filter((d) => d.image_link && d.image_link !== 'n/a');
            }
            else if (imageFilter === 'without-images') {
                newDetections = newDetections.filter((d) => !d.image_link || d.image_link === 'n/a');
            }
            newDetections = newDetections.slice(0, ITEMS_PER_PAGE);
            // Generate signed URLs
            const withUrls = await Promise.all(newDetections.map(async (d) => ({
                ...d,
                signed_url: await getSignedImageUrl(supabase, d.image_link),
            })));
            if (isMountedRef.current) {
                setDetections((prev) => [...prev, ...withUrls]);
                setCurrentPage((prev) => prev + 1);
                if (withUrls.length < ITEMS_PER_PAGE) {
                    setHasMore(false);
                    hasMoreRef.current = false;
                }
            }
        }
        catch (err) {
            console.error('Error loading more detections:', err);
        }
        finally {
            if (isMountedRef.current) {
                setLoadingMore(false);
                isLoadingRef.current = false;
            }
        }
    }, [
        supabase,
        user,
        detections.length,
        timeFilter,
        confidenceFilter,
        imageFilter,
        getTimeCutoff,
    ]);
    // Delete a single detection
    const deleteDetection = useCallback(async (detection: UnifiedDetection) => {
        if (!supabase || !user)
            return;
        setDeletingIds((prev) => new Set(prev).add(detection.id));
        try {
            // Delete image from storage
            if (detection.image_link && detection.image_link !== 'n/a') {
                await deleteStorageImage(supabase, detection.image_link);
            }
            const { error } = await supabase
                .from('yolo_data')
                .delete()
                .eq('id', detection.id)
                .eq('user_id', user.id);
            if (error)
                throw error;
            setDetections((prev) => prev.filter((d) => d.id !== detection.id));
            setShowDeleteConfirm(null);
        }
        catch (err) {
            console.error('Failed to delete detection:', err);
        }
        finally {
            setDeletingIds((prev) => {
                const newSet = new Set(prev);
                newSet.delete(detection.id);
                return newSet;
            });
        }
    }, [supabase, user]);
    // Delete ALL detections, regardless of filters
    const deleteAllDetections = useCallback(async () => {
        if (!supabase || !user)
            return;
        setIsDeletingAll(true);
        try {
            const { data: yoloData } = (await supabase
                .from('yolo_data')
                .select('id, image_link, HD_image_link')
                .eq('user_id', user.id)) as {
                data: {
                    id: number;
                    image_link: string | null;
                    HD_image_link: string | null;
                }[] | null;
            };
            if (yoloData && yoloData.length > 0) {
                // Delete images (both regular and HD)
                const imageUrls = yoloData
                    .flatMap((d) => [d.image_link, d.HD_image_link])
                    .filter((url): url is string => !!url && url !== 'n/a');
                for (let i = 0; i < imageUrls.length; i += 50) {
                    await Promise.all(imageUrls.slice(i, i + 50).map((url) => deleteStorageImage(supabase, url)));
                }
                // Delete records
                const ids = yoloData.map((d) => d.id);
                for (let i = 0; i < ids.length; i += 100) {
                    await supabase
                        .from('yolo_data')
                        .delete()
                        .in('id', ids.slice(i, i + 100))
                        .eq('user_id', user.id);
                }
            }
            // Reset state and refetch
            setDetections([]);
            setShowDeleteAllConfirm(false);
            setHasMore(false);
            hasMoreRef.current = false;
            setCurrentPage(0);
            fetchDetections();
        }
        catch (err) {
            console.error('Failed to delete all detections:', err);
        }
        finally {
            setIsDeletingAll(false);
        }
    }, [supabase, user, fetchDetections]);
    // Component lifecycle
    useEffect(() => {
        isMountedRef.current = true;
        return () => {
            isMountedRef.current = false;
        };
    }, []);
    // Initial load and filter changes
    useEffect(() => {
        if (!supabase || !user)
            return;
        setHasMore(true);
        hasMoreRef.current = true;
        setDetections([]);
        setCurrentPage(0);
        isLoadingRef.current = false;
        fetchDetections();
    }, [
        supabase,
        user,
        timeFilter,
        imageFilter,
        confidenceFilter,
        fetchDetections,
    ]);
    // Store current filter values in refs to avoid stale closures
    const filtersRef = useRef({
        confidenceFilter,
        timeFilter,
        imageFilter,
    });
    // Update refs when filters change
    useEffect(() => {
        filtersRef.current = {
            confidenceFilter,
            timeFilter,
            imageFilter,
        };
    }, [confidenceFilter, timeFilter, imageFilter]);
    // Real-time subscriptions (always active)
    useEffect(() => {
        if (!supabase || !user) {
            return;
        }
        const channels: ReturnType<typeof supabase.channel>[] = [];
        // Helper to handle INSERT events
        const handleYoloInsert = async (raw: YoloDetectionRaw) => {
            const detection = toUnifiedDetection(raw);
            // Use ref for current filter values to avoid stale closures
            const currentFilters = filtersRef.current;
            if (!matchesDetectionFilters(detection, currentFilters, getTimeCutoff)) {
                return;
            }
            const signed_url = await getSignedImageUrl(supabase, detection.image_link);
            setDetections((prev) => {
                const exists = prev.some((d) => d.id === detection.id);
                if (exists)
                    return prev;
                return [{ ...detection, signed_url }, ...prev];
            });
            setTotalCount((prev) => (prev || 0) + 1);
        };
        // Helper to handle DELETE events
        const handleDelete = (id: number) => {
            setDetections((prev) => {
                const exists = prev.some((d) => d.id === id);
                if (exists) {
                    // Update count only if item was in our list
                    setTotalCount((c) => Math.max(0, (c || 0) - 1));
                }
                return prev.filter((d) => d.id !== id);
            });
        };
        // Helper to handle UPDATE events
        const handleYoloUpdate = async (raw: YoloDetectionRaw) => {
            const detection = toUnifiedDetection(raw);
            const currentFilters = filtersRef.current;
            const matchesCurrentFilters = matchesDetectionFilters(detection, currentFilters, getTimeCutoff);
            setDetections((prev) => {
                const index = prev.findIndex((d) => d.id === detection.id);
                if (index !== -1 && !matchesCurrentFilters) {
                    return prev.filter((_, i) => i !== index);
                }
                if (index !== -1 && matchesCurrentFilters) {
                    const updated = [...prev];
                    updated[index] = { ...updated[index], ...detection };
                    return updated;
                }
                return prev;
            });
        };
        const yoloChannel = supabase
            .channel(`yolo_realtime_${user.id}_${Date.now()}`)
            .on('postgres_changes', {
            event: '*',
            schema: 'public',
            table: 'yolo_data',
            filter: `user_id=eq.${user.id}`,
        }, async (payload) => {
            if (payload.eventType === 'INSERT') {
                await handleYoloInsert(payload.new as unknown as YoloDetectionRaw);
            }
            else if (payload.eventType === 'DELETE') {
                const old = payload.old as unknown as {
                    id: number;
                };
                handleDelete(old.id);
            }
            else if (payload.eventType === 'UPDATE') {
                await handleYoloUpdate(payload.new as unknown as YoloDetectionRaw);
            }
        })
            .subscribe();
        channels.push(yoloChannel);
        // Proper cleanup using removeChannel (Supabase best practice)
        return () => {
            channels.forEach((channel) => {
                supabase.removeChannel(channel);
            });
        };
    }, [supabase, user, getTimeCutoff]);
    // Notify parent of count changes
    useEffect(() => {
        onTotalCountChange?.(totalCount || detections.length);
    }, [totalCount, detections.length, onTotalCountChange]);
    useEffect(() => {
        onFilteredCountChange?.(detections.length);
    }, [detections.length, onFilteredCountChange]);
    // Expose delete all trigger
    useImperativeHandle(ref, () => ({
        triggerDeleteAll: () => setShowDeleteAllConfirm(true),
    }), []);
    // Intersection observer for infinite scroll
    useEffect(() => {
        if (observerRef.current) {
            observerRef.current.disconnect();
            observerRef.current = null;
        }
        if (!hasMore || detections.length === 0)
            return;
        const scrollRoot = scrollContainerRef?.current || null;
        const observer = new IntersectionObserver((entries) => {
            entries.forEach((entry) => {
                if (entry.isIntersecting && hasMoreRef.current && !isLoadingRef.current) {
                    loadMoreOnScroll();
                }
            });
        }, {
            root: scrollRoot,
            threshold: 0.1,
            rootMargin: '200px',
        });
        if (loadMoreRef.current) {
            observer.observe(loadMoreRef.current);
            observerRef.current = observer;
        }
        return () => {
            if (observerRef.current) {
                observerRef.current.disconnect();
                observerRef.current = null;
            }
        };
    }, [hasMore, scrollContainerRef, loadMoreOnScroll, detections.length]);
    if (loading) {
        return (<div className="h-full flex items-center justify-center">
          <div className="text-center">
            <div className="w-8 h-8 border-2 border-purple-500 border-t-transparent rounded-full animate-spin mx-auto mb-2"></div>
            <p className="text-sm text-gray-600 dark:text-gray-400">Loading detections...</p>
          </div>
        </div>);
    }
    if (error) {
        return (<div className="h-full flex items-center justify-center">
          <div className="text-center">
            <AlertCircle className="w-8 h-8 text-red-500 mx-auto mb-2"/>
            <p className="text-sm text-red-600 dark:text-red-400">{error}</p>
          </div>
        </div>);
    }
    if (detections.length === 0 && !hasMore) {
        return (<div className="h-full flex items-center justify-center">
          <div className="text-center">
            <div className="w-16 h-16 rounded-2xl bg-gradient-to-br from-purple-100 to-pink-100 dark:from-purple-900/20 dark:to-pink-900/20 flex items-center justify-center mb-4 mx-auto">
              <Sparkles className="w-8 h-8 text-purple-600 dark:text-purple-400"/>
            </div>
            <p className="text-gray-700 dark:text-gray-300 font-medium">No detections yet</p>
            <p className="text-sm text-gray-500 dark:text-gray-400 mt-2">
              Objects detected by YOLO will appear here
            </p>
          </div>
        </div>);
    }
    return (<>
        {/* Delete All Confirmation Dialog */}
        {showDeleteAllConfirm && (<div className="fixed inset-0 bg-black/50 z-50 flex items-center justify-center p-4">
            <div className="bg-white dark:bg-botbot-darker rounded-lg p-6 max-w-md w-full">
              <h3 className="text-lg font-semibold text-gray-900 dark:text-white mb-2">
                Delete {totalCount || detections.length} Detection
                {(totalCount || detections.length) !== 1 ? 's' : ''}?
              </h3>
              <p className="text-gray-600 dark:text-gray-400 mb-6">
                This will permanently delete{' '}
                {totalCount || detections.length} detection
                {(totalCount || detections.length) !== 1 ? 's' : ''} and their associated images
                from storage. This action cannot be undone.
              </p>
              <div className="flex gap-3 justify-end">
                <button onClick={() => setShowDeleteAllConfirm(false)} className="px-4 py-2 text-gray-700 dark:text-gray-300 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors" disabled={isDeletingAll}>
                  Cancel
                </button>
                <button onClick={deleteAllDetections} className="px-4 py-2 bg-red-500 text-white hover:bg-red-600 rounded-lg transition-colors flex items-center gap-2" disabled={isDeletingAll}>
                  {isDeletingAll ? (<>
                      <Loader2 className="w-4 h-4 animate-spin"/>
                      Deleting...
                    </>) : (<>
                      <Trash2 className="w-4 h-4"/>
                      Delete All
                    </>)}
                </button>
              </div>
            </div>
          </div>)}

        <div className={`grid gap-4 ${expandedView
            ? 'grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 xl:grid-cols-4 2xl:grid-cols-5 3xl:grid-cols-6'
            : 'grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 2xl:grid-cols-4'}`}>
          {detections.map((detection) => (<DetectionCard key={detection.id} detection={detection} onDelete={deleteDetection} isDeleting={deletingIds.has(detection.id)} showDeleteConfirm={showDeleteConfirm === detection.id} onShowDeleteConfirm={setShowDeleteConfirm} imageLoading={imageLoadingStates[detection.id] !== false} onImageLoad={(id) => setImageLoadingStates((prev) => ({ ...prev, [id]: false }))}/>))}
        </div>

        {/* Load More Trigger */}
        {hasMore && (<div ref={loadMoreRef} className="flex justify-center items-center py-8 relative" style={{ minHeight: '100px' }}>
            {loadingMore ? (<div className="flex flex-col items-center gap-3">
                <div className="relative">
                  <div className="w-12 h-12 rounded-full border-4 border-gray-200 dark:border-gray-700"></div>
                  <div className="absolute top-0 left-0 w-12 h-12 rounded-full border-4 border-purple-500 border-t-transparent animate-spin"></div>
                </div>
                <div className="text-center">
                  <p className="text-sm font-medium text-gray-700 dark:text-gray-300">
                    Loading more detections...
                  </p>
                  <p className="text-xs text-gray-500 dark:text-gray-400 mt-1">
                    {detections.length} of {totalCount || '...'} loaded
                  </p>
                </div>
              </div>) : (<div className="flex flex-col items-center gap-2">
                <div className="flex items-center gap-2 px-4 py-2 rounded-full bg-gray-100 dark:bg-gray-800">
                  <div className="w-2 h-2 rounded-full bg-gray-400 dark:bg-gray-500 animate-pulse"></div>
                  <span className="text-sm text-gray-600 dark:text-gray-400">Scroll for more</span>
                </div>
                <p className="text-xs text-gray-500 dark:text-gray-400">
                  {detections.length} of {totalCount || '...'} loaded
                </p>
              </div>)}
          </div>)}

        {!hasMore && detections.length > 0 && (<div className="text-center py-8">
            <div className="inline-flex items-center gap-2 px-4 py-2 rounded-full bg-green-50 dark:bg-green-900/20 border border-green-200 dark:border-green-800">
              <svg className="w-4 h-4 text-green-600 dark:text-green-400" fill="none" viewBox="0 0 24 24" stroke="currentColor">
                <path strokeLinecap="round" strokeLinejoin="round" strokeWidth={2} d="M5 13l4 4L19 7"/>
              </svg>
              <p className="text-sm font-medium text-green-700 dark:text-green-300">
                All {totalCount || detections.length} detections loaded
              </p>
            </div>
          </div>)}
      </>);
});
UnifiedDetections.displayName = 'UnifiedDetections';
export default UnifiedDetections;
