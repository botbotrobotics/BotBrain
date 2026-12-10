'use client';

import { useState } from 'react';
import { formatDistanceToNow } from 'date-fns';
import { ImageOff, Clock, Trash2, Maximize2, Loader2 } from 'lucide-react';
import { useRouter } from 'next/navigation';
import type { UnifiedDetection } from '@/types/detection.types';
import {
  getDetectionTitle,
  getConfidenceColor,
  YOLO_BADGE,
} from '@/types/detection.types';

interface DetectionCardProps {
  detection: UnifiedDetection;
  onDelete?: (detection: UnifiedDetection) => void;
  isDeleting?: boolean;
  showDeleteConfirm?: boolean;
  onShowDeleteConfirm?: (id: number | null) => void;
  imageLoading?: boolean;
  onImageLoad?: (id: number) => void;
}

export default function DetectionCard({
  detection,
  onDelete,
  isDeleting = false,
  showDeleteConfirm = false,
  onShowDeleteConfirm,
  imageLoading = true,
  onImageLoad,
}: DetectionCardProps) {
  const router = useRouter();
  const [imageError, setImageError] = useState(false);

  const handleCardClick = () => {
    router.push(`/ai/viewer?id=${detection.id}`);
  };

  return (
    <div
      className="bg-white dark:bg-botbot-darker/50 rounded-xl overflow-hidden border border-gray-200 dark:border-gray-700 transition-all duration-300 hover:shadow-xl group relative hover:border-purple-400 dark:hover:border-purple-500"
    >
      {/* Delete Confirmation Overlay */}
      {showDeleteConfirm && (
        <div
          className="absolute inset-0 bg-black/80 z-40 flex items-center justify-center p-4 rounded-xl"
          onClick={(e) => e.stopPropagation()}
        >
          <div className="bg-white dark:bg-botbot-darker rounded-lg p-4 max-w-xs w-full">
            <h4 className="text-sm font-semibold text-gray-900 dark:text-white mb-2">
              Delete this detection?
            </h4>
            <p className="text-xs text-gray-600 dark:text-gray-400 mb-4">
              This will permanently delete the detection and its image.
            </p>
            <div className="flex gap-2">
              <button
                onClick={(e) => {
                  e.stopPropagation();
                  onShowDeleteConfirm?.(null);
                }}
                className="flex-1 px-3 py-1.5 text-xs text-gray-700 dark:text-gray-300 hover:bg-gray-100 dark:hover:bg-gray-800 rounded-lg transition-colors"
              >
                Cancel
              </button>
              <button
                onClick={(e) => {
                  e.stopPropagation();
                  onDelete?.(detection);
                }}
                className="flex-1 px-3 py-1.5 text-xs bg-red-500 text-white hover:bg-red-600 rounded-lg transition-colors flex items-center justify-center gap-1"
                disabled={isDeleting}
              >
                {isDeleting ? (
                  <>
                    <Loader2 className="w-3 h-3 animate-spin" />
                    Deleting
                  </>
                ) : (
                  <>
                    <Trash2 className="w-3 h-3" />
                    Delete
                  </>
                )}
              </button>
            </div>
          </div>
        </div>
      )}

      {/* Image Section */}
      <div
        className="relative aspect-[16/10] bg-gradient-to-br from-gray-100 to-gray-200 dark:from-gray-800 dark:to-gray-900 overflow-hidden cursor-pointer"
        onClick={handleCardClick}
      >
        {detection.image_link && detection.image_link !== 'n/a' && !imageError ? (
          <>
            {/* Loading shimmer effect */}
            {imageLoading && (
              <div className="absolute inset-0 bg-gradient-to-r from-transparent via-white/20 to-transparent animate-shimmer" />
            )}
            <img
              src={detection.signed_url || detection.image_link}
              alt={`${getDetectionTitle(detection)} detection`}
              className="w-full h-full object-cover transition-opacity duration-300"
              style={{ opacity: imageLoading ? 0 : 1 }}
              loading="lazy"
              onLoad={() => onImageLoad?.(detection.id)}
              onError={() => {
                setImageError(true);
                onImageLoad?.(detection.id);
              }}
            />
          </>
        ) : (
          <div className="absolute inset-0 flex items-center justify-center">
            <div className="text-center">
              <ImageOff className="w-12 h-12 text-gray-400 dark:text-gray-600 mx-auto mb-2" />
              <p className="text-xs text-gray-500 dark:text-gray-400">No image</p>
            </div>
          </div>
        )}

        {/* View Icon Overlay on Hover */}
        <div className="absolute inset-0 bg-black/0 group-hover:bg-black/40 transition-all duration-300 flex items-center justify-center pointer-events-none">
          <div className="opacity-0 group-hover:opacity-100 transition-opacity duration-300 bg-white/10 backdrop-blur-sm rounded-full p-3">
            <Maximize2 className="w-6 h-6 text-white" />
          </div>
        </div>

        {/* Source Badge (Top-Left) */}
        <div className="absolute top-3 left-3">
          <div
            className={`px-2 py-1 rounded-full text-xs font-semibold border backdrop-blur-sm flex items-center gap-1 ${YOLO_BADGE.bg} ${YOLO_BADGE.text} ${YOLO_BADGE.border}`}
          >
            <span>{YOLO_BADGE.icon}</span>
            <span>{YOLO_BADGE.label}</span>
          </div>
        </div>

        {/* Badges (Top-Right) */}
        <div className="absolute top-3 right-3 flex items-center gap-2">
          {/* Delete Button */}
          <button
            onClick={(e) => {
              e.stopPropagation();
              onShowDeleteConfirm?.(detection.id);
            }}
            className="p-1.5 bg-red-500/10 hover:bg-red-500/20 text-red-600 dark:text-red-400 rounded-full backdrop-blur-sm transition-all opacity-0 group-hover:opacity-100"
            title="Delete detection"
          >
            <Trash2 className="w-3.5 h-3.5" />
          </button>

          {/* Confidence Badge */}
          <div
            className={`px-2.5 py-1 rounded-full text-xs font-semibold border backdrop-blur-sm ${getConfidenceColor(
              detection.confidence_score
            )}`}
          >
            {`${(detection.confidence_score * 100).toFixed(0)}%`}
          </div>
        </div>
      </div>

      {/* Content Section */}
      <div className="p-4 cursor-pointer" onClick={handleCardClick}>
        <div className="flex items-start justify-between mb-3">
          <div className="flex-1 min-w-0">
            <h3 className="font-semibold text-gray-900 dark:text-white capitalize text-lg truncate">
              {getDetectionTitle(detection)}
            </h3>
            <div className="flex items-center gap-1.5 mt-1">
              <Clock className="w-3 h-3 text-gray-400 flex-shrink-0" />
              <span className="text-xs text-gray-500 dark:text-gray-400">
                {formatDistanceToNow(new Date(detection.created_at), { addSuffix: true })}
              </span>
            </div>
          </div>
        </div>

        {/* Metadata */}
        <div className="flex items-center gap-3 text-xs text-gray-600 dark:text-gray-400 flex-wrap">
          <div className="flex items-center gap-1">
            <span className="font-medium">ID:</span>
            <span className="font-mono">{detection.object_id}</span>
          </div>
          {detection.track_id && (
            <>
              <span className="text-gray-300 dark:text-gray-600">•</span>
              <div className="flex items-center gap-1">
                <span className="font-medium">Track:</span>
                <span className="font-mono">{detection.track_id}</span>
              </div>
            </>
          )}
        </div>
      </div>
    </div>
  );
}
