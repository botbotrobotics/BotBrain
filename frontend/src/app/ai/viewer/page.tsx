'use client';

import { useEffect, useState, Suspense } from 'react';
import { useSearchParams, useRouter } from 'next/navigation';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { formatDistanceToNow } from 'date-fns';
import {
  ArrowLeft,
  Download,
  Maximize2,
  X,
  Clock,
  Hash,
  Activity,
  Tag,
  Layers,
  Calendar,
  ChevronLeft,
  ChevronRight,
  Loader2,
  ImageOff,
  Info,
  Trash2,
} from 'lucide-react';
import { getSignedImageUrl, deleteStorageImage } from '@/utils/supabase-storage';
import type {
  UnifiedDetection,
  YoloDetectionRaw,
} from '@/types/detection.types';
import { toUnifiedDetection, YOLO_BADGE } from '@/types/detection.types';

function AIViewerContent() {
  const searchParams = useSearchParams();
  const router = useRouter();
  const { supabase, user } = useSupabase();

  const [currentImage, setCurrentImage] = useState<UnifiedDetection | null>(null);
  const [adjacentImages, setAdjacentImages] = useState<{
    prev: UnifiedDetection | null;
    next: UnifiedDetection | null;
  }>({ prev: null, next: null });
  const [loading, setLoading] = useState(true);
  const [imageLoading, setImageLoading] = useState(true);
  const [fullscreen, setFullscreen] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [showDeleteConfirm, setShowDeleteConfirm] = useState(false);
  const [isDeleting, setIsDeleting] = useState(false);
  const [showHD, setShowHD] = useState(false);

  const imageId = searchParams.get('id');

  const getConfidenceColor = (confidence?: number) => {
    if (confidence === undefined) return 'text-gray-500';
    if (confidence >= 0.9) return 'text-green-500';
    if (confidence >= 0.7) return 'text-yellow-500';
    return 'text-orange-500';
  };

  const getConfidenceBadge = (confidence?: number) => {
    if (confidence === undefined)
      return {
        bg: 'bg-gray-500/10',
        text: 'text-gray-600 dark:text-gray-400',
        border: 'border-gray-500/20',
      };
    if (confidence >= 0.9)
      return {
        bg: 'bg-green-500/10',
        text: 'text-green-600 dark:text-green-400',
        border: 'border-green-500/20',
      };
    if (confidence >= 0.7)
      return {
        bg: 'bg-yellow-500/10',
        text: 'text-yellow-600 dark:text-yellow-400',
        border: 'border-yellow-500/20',
      };
    return {
      bg: 'bg-orange-500/10',
      text: 'text-orange-600 dark:text-orange-400',
      border: 'border-orange-500/20',
    };
  };

  useEffect(() => {
    if (!imageId || !supabase || !user) {
      setLoading(false);
      return;
    }

    const fetchImageData = async () => {
      try {
        setLoading(true);

        // Fetch current image
        const { data: currentData, error: currentError } = await supabase
          .from('yolo_data')
          .select('*')
          .eq('id', parseInt(imageId, 10))
          .eq('user_id', user.id)
          .single();

        if (currentError) throw currentError;

        if (currentData) {
          const unified = toUnifiedDetection(currentData as YoloDetectionRaw);

          // Generate signed URLs
          const signedUrl = await getSignedImageUrl(supabase, unified.image_link);
          let hdSignedUrl: string | null = null;
          const hdImageLink = (currentData as YoloDetectionRaw).HD_image_link;
          if (hdImageLink) {
            hdSignedUrl = await getSignedImageUrl(supabase, hdImageLink);
          }

          setCurrentImage({
            ...unified,
            signed_url: signedUrl,
            hd_signed_url: hdSignedUrl,
          });

          // Get created_at from the unified detection
          const createdAt = unified.created_at;

          const { data: prevData } = await supabase
            .from('yolo_data')
            .select('*')
            .eq('user_id', user.id)
            .lt('created_at', createdAt)
            .order('created_at', { ascending: false })
            .limit(1)
            .maybeSingle();

          const { data: nextData } = await supabase
            .from('yolo_data')
            .select('*')
            .eq('user_id', user.id)
            .gt('created_at', createdAt)
            .order('created_at', { ascending: true })
            .limit(1)
            .maybeSingle();

          let prevWithUrl: UnifiedDetection | null = null;
          let nextWithUrl: UnifiedDetection | null = null;

          if (prevData) {
            const prevUnified = toUnifiedDetection(prevData as YoloDetectionRaw);
            const prevSignedUrl = await getSignedImageUrl(supabase, prevUnified.image_link);
            prevWithUrl = { ...prevUnified, signed_url: prevSignedUrl };
          }

          if (nextData) {
            const nextUnified = toUnifiedDetection(nextData as YoloDetectionRaw);
            const nextSignedUrl = await getSignedImageUrl(supabase, nextUnified.image_link);
            nextWithUrl = { ...nextUnified, signed_url: nextSignedUrl };
          }

          setAdjacentImages({ prev: prevWithUrl, next: nextWithUrl });
        }
      } catch (err) {
        console.error('Error fetching image data:', err);
        setError('Failed to load image data');
      } finally {
        setLoading(false);
      }
    };

    fetchImageData();
  }, [imageId, supabase, user]);

  const navigateToImage = (id: number) => {
    setShowHD(false);
    setImageLoading(true);
    router.push(`/ai/viewer?id=${id}`);
  };

  const handleHDToggle = () => {
    setImageLoading(true);
    setShowHD(!showHD);
  };

  const handleDownload = () => {
    const imageUrl =
      showHD && currentImage?.hd_signed_url
        ? currentImage.hd_signed_url
        : currentImage?.signed_url || currentImage?.image_link;

    if (imageUrl) {
      const link = document.createElement('a');
      link.href = imageUrl;
      const suffix = showHD ? '_HD' : '';
      link.download = `yolo_${currentImage?.object_identified}_${currentImage?.id}${suffix}.jpg`;
      link.click();
    }
  };

  const handleDelete = async () => {
    if (!currentImage || !supabase || !user) return;

    setIsDeleting(true);

    try {
      // Delete from storage
      if (currentImage.image_link && currentImage.image_link !== 'n/a') {
        await deleteStorageImage(supabase, currentImage.image_link);
      }
      if (currentImage.HD_image_link && currentImage.HD_image_link !== 'n/a') {
        await deleteStorageImage(supabase, currentImage.HD_image_link);
      }

      const { error } = await supabase
        .from('yolo_data')
        .delete()
        .eq('id', currentImage.id)
        .eq('user_id', user.id);

      if (error) throw error;

      // Navigate to next or previous
      if (adjacentImages.next) {
        navigateToImage(adjacentImages.next.id);
      } else if (adjacentImages.prev) {
        navigateToImage(adjacentImages.prev.id);
      } else {
        router.push('/ai');
      }
    } catch (err) {
      console.error('Failed to delete detection:', err);
      setError('Failed to delete detection');
    } finally {
      setIsDeleting(false);
      setShowDeleteConfirm(false);
    }
  };

  const handleKeyDown = (e: KeyboardEvent) => {
    if (e.key === 'ArrowLeft' && adjacentImages.prev) {
      navigateToImage(adjacentImages.prev.id);
    } else if (e.key === 'ArrowRight' && adjacentImages.next) {
      navigateToImage(adjacentImages.next.id);
    } else if (e.key === 'Escape' && fullscreen) {
      setFullscreen(false);
    }
  };

  useEffect(() => {
    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [adjacentImages, fullscreen]);

  if (loading) {
    return (
      <div className="w-full h-[calc(100vh-56px-24px)] flex items-center justify-center">
        <div className="text-center">
          <Loader2 className="w-8 h-8 animate-spin text-purple-500 mx-auto mb-2" />
          <p className="text-sm text-gray-600 dark:text-gray-400">Loading image data...</p>
        </div>
      </div>
    );
  }

  if (error || !currentImage) {
    return (
      <div className="w-full h-[calc(100vh-56px-24px)] flex items-center justify-center">
        <div className="text-center">
          <ImageOff className="w-12 h-12 text-gray-400 mx-auto mb-3" />
          <p className="text-gray-700 dark:text-gray-300 font-medium">
            {error || 'Image not found'}
          </p>
          <button
            onClick={() => router.push('/ai')}
            className="mt-4 px-4 py-2 bg-purple-500 text-white rounded-lg hover:bg-purple-600 transition-colors inline-flex items-center gap-2"
          >
            <ArrowLeft className="w-4 h-4" />
            Back to AI Page
          </button>
        </div>
      </div>
    );
  }

  const title = currentImage.object_identified || 'Unknown Object';

  return (
    <div className="w-full h-[calc(100vh-56px-24px)] flex flex-col">
      {/* Header */}
      <div className="px-4 pt-4 pb-2 flex-shrink-0 flex items-center justify-between">
        <div className="flex items-center gap-3">
          <button
            onClick={() => router.push('/ai')}
            className="p-2 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
            title="Back to AI Page"
          >
            <ArrowLeft className="w-5 h-5" />
          </button>
          <div>
            <div className="flex items-center gap-2">
              <h1 className="text-2xl font-bold text-gray-800 dark:text-white capitalize">
                {title}
              </h1>
              <span
                className={`px-2 py-0.5 rounded-full text-xs font-semibold border ${YOLO_BADGE.bg} ${YOLO_BADGE.text} ${YOLO_BADGE.border}`}
              >
                {YOLO_BADGE.icon} {YOLO_BADGE.label}
              </span>
            </div>
            <p className="text-sm text-gray-600 dark:text-gray-400">
              Detection #{currentImage.id}
            </p>
          </div>
        </div>

        <div className="flex items-center gap-2">
          {adjacentImages.prev && (
            <button
              onClick={() => navigateToImage(adjacentImages.prev!.id)}
              className="p-2 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
              title="Previous Image (\u2190)"
            >
              <ChevronLeft className="w-5 h-5" />
            </button>
          )}
          {adjacentImages.next && (
            <button
              onClick={() => navigateToImage(adjacentImages.next!.id)}
              className="p-2 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
              title="Next Image (\u2192)"
            >
              <ChevronRight className="w-5 h-5" />
            </button>
          )}
          <button
            onClick={handleDownload}
            className="p-2 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
            title="Download Image"
          >
            <Download className="w-5 h-5" />
          </button>
          <button
            onClick={() => setShowDeleteConfirm(true)}
            className="p-2 hover:bg-red-100 dark:hover:bg-red-900/20 text-red-600 dark:text-red-400 rounded-lg transition-colors"
            title="Delete Detection"
          >
            <Trash2 className="w-5 h-5" />
          </button>
          <button
            onClick={() => setFullscreen(!fullscreen)}
            className="p-2 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
            title="Toggle Fullscreen"
          >
            {fullscreen ? <X className="w-5 h-5" /> : <Maximize2 className="w-5 h-5" />}
          </button>
        </div>
      </div>

      {/* Delete Confirmation Dialog */}
      {showDeleteConfirm && (
        <div className="fixed inset-0 bg-black/50 z-50 flex items-center justify-center p-4">
          <div className="bg-white dark:bg-botbot-darker rounded-lg p-6 max-w-md w-full">
            <h3 className="text-lg font-semibold text-gray-900 dark:text-white mb-2">
              Delete this detection?
            </h3>
            <p className="text-gray-600 dark:text-gray-400 mb-6">
              This will permanently delete this detection and its associated image from storage.
              This action cannot be undone.
            </p>
            <div className="flex gap-3 justify-end">
              <button
                onClick={() => setShowDeleteConfirm(false)}
                className="px-4 py-2 text-gray-700 dark:text-gray-300 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
                disabled={isDeleting}
              >
                Cancel
              </button>
              <button
                onClick={handleDelete}
                className="px-4 py-2 bg-red-500 text-white hover:bg-red-600 rounded-lg transition-colors flex items-center gap-2"
                disabled={isDeleting}
              >
                {isDeleting ? (
                  <>
                    <Loader2 className="w-4 h-4 animate-spin" />
                    Deleting...
                  </>
                ) : (
                  <>
                    <Trash2 className="w-4 h-4" />
                    Delete
                  </>
                )}
              </button>
            </div>
          </div>
        </div>
      )}

      {/* Main Content */}
      <div className="flex-1 px-4 pb-4 min-h-0">
        <div className="h-full bg-white/5 dark:bg-botbot-darker/50 backdrop-blur-sm rounded-lg p-4">
          <div className="h-full grid grid-cols-1 lg:grid-cols-[60%_40%] gap-4">
            {/* Left: Image Display */}
            <div className="relative bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg overflow-hidden flex items-center justify-center min-h-0">
              {currentImage.image_link && currentImage.image_link !== 'n/a' ? (
                <>
                  {/* HD Toggle Button */}
                  {currentImage.HD_image_link &&
                    currentImage.HD_image_link !== 'n/a' && (
                      <button
                        onClick={handleHDToggle}
                        className={`absolute top-3 right-3 z-20 px-3 py-1.5 rounded-lg text-sm font-semibold transition-all shadow-lg ${
                          showHD
                            ? 'bg-purple-500 text-white hover:bg-purple-600'
                            : 'bg-white/90 dark:bg-gray-800/90 text-gray-700 dark:text-gray-200 hover:bg-white dark:hover:bg-gray-700 border border-gray-200 dark:border-gray-600'
                        }`}
                        title={showHD ? 'Switch to compressed image' : 'Switch to HD image'}
                      >
                        {showHD ? 'HD' : 'SD'}
                      </button>
                    )}
                  {imageLoading && (
                    <div className="absolute inset-0 flex items-center justify-center z-20">
                      <Loader2 className="w-8 h-8 animate-spin text-purple-500" />
                    </div>
                  )}

                  <img
                    src={
                      showHD && currentImage.hd_signed_url
                        ? currentImage.hd_signed_url
                        : currentImage.signed_url || currentImage.image_link
                    }
                    alt={`${title} detection`}
                    className={`w-full h-full object-contain transition-opacity duration-300 ${
                      fullscreen ? 'fixed inset-0 z-50 w-screen h-screen bg-black p-8' : ''
                    }`}
                    style={{ opacity: imageLoading ? 0 : 1 }}
                    onLoad={() => setImageLoading(false)}
                    onError={() => setImageLoading(false)}
                  />

                  {fullscreen && (
                    <button
                      onClick={() => setFullscreen(false)}
                      className="fixed top-4 right-4 z-[60] p-3 bg-white/10 hover:bg-white/20 backdrop-blur-sm rounded-lg transition-colors"
                    >
                      <X className="w-6 h-6 text-white" />
                    </button>
                  )}
                </>
              ) : (
                <div className="text-center">
                  <ImageOff className="w-16 h-16 text-gray-400 dark:text-gray-600 mx-auto mb-3" />
                  <p className="text-gray-500 dark:text-gray-400">No image available</p>
                </div>
              )}
            </div>

            {/* Right: Metadata Panel */}
            <div className="bg-gray-50 dark:bg-botbot-darkest/50 rounded-lg p-6 overflow-y-auto custom-scrollbar">
              <div className="space-y-6">
                {/* Confidence Score */}
                <div className="bg-white dark:bg-botbot-darker/50 rounded-xl p-4 border border-gray-200 dark:border-gray-700">
                    <div className="flex items-center gap-2 mb-3">
                      <Activity className="w-5 h-5 text-purple-500" />
                      <h3 className="font-semibold text-gray-900 dark:text-white">
                        Confidence Score
                      </h3>
                    </div>
                    <div className="flex items-center gap-3">
                      <div
                        className={`text-3xl font-bold ${getConfidenceColor(currentImage.confidence_score)}`}
                      >
                        {(currentImage.confidence_score * 100).toFixed(1)}%
                      </div>
                      <span
                        className={`px-3 py-1 rounded-full text-sm font-medium border ${getConfidenceBadge(currentImage.confidence_score).bg} ${getConfidenceBadge(currentImage.confidence_score).text} ${getConfidenceBadge(currentImage.confidence_score).border}`}
                      >
                        {currentImage.confidence_score >= 0.9
                          ? 'High'
                          : currentImage.confidence_score >= 0.7
                            ? 'Medium'
                            : 'Low'}
                      </span>
                    </div>
                </div>

                {/* Object Information */}
                <div className="bg-white dark:bg-botbot-darker/50 rounded-xl p-4 border border-gray-200 dark:border-gray-700">
                    <div className="flex items-center gap-2 mb-3">
                      <Info className="w-5 h-5 text-purple-500" />
                      <h3 className="font-semibold text-gray-900 dark:text-white">
                        Object Information
                      </h3>
                    </div>
                    <div className="space-y-3">
                      <div className="flex items-center justify-between">
                        <span className="text-sm text-gray-600 dark:text-gray-400 flex items-center gap-1.5">
                          <Tag className="w-4 h-4" />
                          Object Type
                        </span>
                        <span className="font-medium text-gray-900 dark:text-white capitalize">
                          {currentImage.object_identified}
                        </span>
                      </div>
                      <div className="flex items-center justify-between">
                        <span className="text-sm text-gray-600 dark:text-gray-400 flex items-center gap-1.5">
                          <Hash className="w-4 h-4" />
                          Object ID
                        </span>
                        <span className="font-mono text-gray-900 dark:text-white">
                          {currentImage.object_id}
                        </span>
                      </div>
                      {currentImage.track_id && (
                        <div className="flex items-center justify-between">
                          <span className="text-sm text-gray-600 dark:text-gray-400 flex items-center gap-1.5">
                            <Layers className="w-4 h-4" />
                            Track ID
                          </span>
                          <span className="font-mono text-gray-900 dark:text-white">
                            {currentImage.track_id}
                          </span>
                        </div>
                      )}
                    </div>
                </div>

                {/* Timestamp Information */}
                <div className="bg-white dark:bg-botbot-darker/50 rounded-xl p-4 border border-gray-200 dark:border-gray-700">
                  <div className="flex items-center gap-2 mb-3">
                    <Clock className="w-5 h-5 text-purple-500" />
                    <h3 className="font-semibold text-gray-900 dark:text-white">Timestamp</h3>
                  </div>
                  <div className="space-y-3">
                    <div className="flex items-center justify-between">
                      <span className="text-sm text-gray-600 dark:text-gray-400 flex items-center gap-1.5">
                        <Calendar className="w-4 h-4" />
                        Detected
                      </span>
                      <span className="text-gray-900 dark:text-white">
                        {formatDistanceToNow(new Date(currentImage.created_at), { addSuffix: true })}
                      </span>
                    </div>
                    <div className="flex items-center justify-between">
                      <span className="text-sm text-gray-600 dark:text-gray-400">Exact Time</span>
                      <span className="font-mono text-sm text-gray-700 dark:text-gray-300">
                        {new Date(currentImage.created_at).toLocaleString()}
                      </span>
                    </div>
                  </div>
                </div>

                {/* Session Information */}
                <div className="bg-white dark:bg-botbot-darker/50 rounded-xl p-4 border border-gray-200 dark:border-gray-700">
                  <div className="flex items-center gap-2 mb-3">
                    <Layers className="w-5 h-5 text-purple-500" />
                    <h3 className="font-semibold text-gray-900 dark:text-white">Session</h3>
                  </div>
                  <div className="space-y-3">
                    <div className="flex items-center justify-between">
                      <span className="text-sm text-gray-600 dark:text-gray-400">Session ID</span>
                      <span className="font-mono text-xs text-gray-700 dark:text-gray-300 break-all">
                        {currentImage.session_id || 'N/A'}
                      </span>
                    </div>
                    <div className="flex items-center justify-between">
                      <span className="text-sm text-gray-600 dark:text-gray-400">Detection ID</span>
                      <span className="font-mono text-gray-900 dark:text-white">
                        #{currentImage.id}
                      </span>
                    </div>
                  </div>
                </div>

                {/* Navigation Info */}
                <div className="text-center text-xs text-gray-500 dark:text-gray-400 pt-2">
                  Use arrow keys to navigate between images
                </div>
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}

export default function AIViewerPage() {
  return (
    <Suspense
      fallback={
        <div className="w-full h-[calc(100vh-56px-24px)] flex items-center justify-center">
          <div className="text-center">
            <Loader2 className="w-8 h-8 animate-spin text-purple-500 mx-auto mb-2" />
            <p className="text-sm text-gray-600 dark:text-gray-400">Loading viewer...</p>
          </div>
        </div>
      }
    >
      <AIViewerContent />
    </Suspense>
  );
}
